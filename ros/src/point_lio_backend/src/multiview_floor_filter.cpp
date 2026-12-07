#include "point_lio_backend/multiview_floor_filter.hpp"

#include <pcl/common/io.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

namespace point_lio_backend {
namespace {

constexpr float kGroundCellSize = 0.25f;
constexpr float kSurfaceVoxelSize = 0.15f;
constexpr float kMirrorDistance = 0.14f;
constexpr float kViewSize = 0.40f;
constexpr float kGroundRange = 12.0f;
constexpr float kGroundSeedBand = 0.14f;
constexpr float kRayHeightBand = 0.22f;
constexpr float kSurfaceRange = 18.0f;
constexpr float kCacheRadius = 30.0f;
constexpr double kHistorySec = 180.0;
constexpr size_t kMaxGroundCells = 40000;
constexpr size_t kMaxSurfaceCells = 200000;
constexpr float kEpsilon = 1e-5f;

}  // namespace

size_t MultiviewFloorFilter::CellHash::operator()(const Cell& cell) const {
  return static_cast<uint64_t>(static_cast<uint32_t>(cell.x)) * 73856093u ^
         static_cast<uint64_t>(static_cast<uint32_t>(cell.y)) * 19349663u ^
         static_cast<uint64_t>(static_cast<uint32_t>(cell.z)) * 83492791u;
}

MultiviewFloorFilter::Cell MultiviewFloorFilter::cellOf(const Eigen::Vector3f& point,
                                                       float resolution) {
  return {static_cast<int>(std::floor(point.x() / resolution)),
          static_cast<int>(std::floor(point.y() / resolution)),
          static_cast<int>(std::floor(point.z() / resolution))};
}

void MultiviewFloorFilter::updateGroundHeight(GroundCell& cell, double stamp) {
  std::array<float, 6> heights{};
  size_t views = 0;
  int samples = 0;
  double oldest = stamp;
  int min_x = std::numeric_limits<int>::max();
  int min_y = std::numeric_limits<int>::max();
  int max_x = std::numeric_limits<int>::min();
  int max_y = std::numeric_limits<int>::min();
  for (const auto& observation : cell.observations) {
    if (observation.count < 2 || stamp - observation.stamp > kHistorySec ||
        observation.max - observation.min > 0.10f) {
      continue;
    }
    heights[views++] = observation.mean;
    samples += observation.count;
    oldest = std::min(oldest, observation.stamp);
    min_x = std::min(min_x, observation.view.x);
    min_y = std::min(min_y, observation.view.y);
    max_x = std::max(max_x, observation.view.x);
    max_y = std::max(max_y, observation.view.y);
  }
  cell.height = std::numeric_limits<float>::quiet_NaN();
  if (views < 3 || samples < 8 || std::max(max_x - min_x, max_y - min_y) < 2) return;
  std::sort(heights.begin(), heights.begin() + views);
  // 同一格出现两个不一致的高度时，保留这一处的回波。
  if (heights[views - 1] - heights[0] > 0.08f) return;
  cell.height = 0.5f * (heights[(views - 1) / 2] + heights[views / 2]);
  cell.supported_until = oldest + kHistorySec;
}

void MultiviewFloorFilter::remember(const Eigen::Vector3f& point, const Eigen::Vector3f& offset,
                                   const Cell& view, double stamp,
                                   std::vector<GroundCell*>& touched) {
  const float relative_height = offset.z() + static_cast<float>(params_.sensor_height_m);
  const float xy_distance2 = offset.head<2>().squaredNorm();
  if (std::abs(relative_height) <= kGroundSeedBand &&
      xy_distance2 <= kGroundRange * kGroundRange) {
    Cell key = cellOf(point, kGroundCellSize);
    key.z = 0;
    auto it = ground_.find(key);
    if (it == ground_.end()) {
      if (ground_.size() >= kMaxGroundCells) return;
      it = ground_.try_emplace(key).first;
    }
    auto& cell = it->second;
    if (cell.last_seen != stamp) touched.push_back(&cell);
    cell.last_seen = stamp;
    auto obs = std::find_if(cell.observations.begin(), cell.observations.end(),
                            [&view](const auto& item) { return item.count > 0 && item.view == view; });
    if (obs == cell.observations.end()) {
      obs = std::min_element(cell.observations.begin(), cell.observations.end(),
                             [](const auto& a, const auto& b) { return a.stamp < b.stamp; });
      *obs = {view, stamp, point.z(), point.z(), point.z(), 0};
    } else if (stamp - obs->stamp > kHistorySec) {
      *obs = {view, stamp, point.z(), point.z(), point.z(), 0};
    }
    obs->count = std::min(obs->count + 1, 64);
    obs->mean += (point.z() - obs->mean) / static_cast<float>(obs->count);
    obs->min = std::min(obs->min, point.z());
    obs->max = std::max(obs->max, point.z());
    obs->stamp = stamp;
  }

  if (relative_height < 0.14f || relative_height > 4.0f ||
      xy_distance2 > kSurfaceRange * kSurfaceRange) return;
  const Cell key = cellOf(point, kSurfaceVoxelSize);
  auto it = surfaces_.find(key);
  if (it == surfaces_.end()) {
    if (surfaces_.size() >= kMaxSurfaceCells) return;
    it = surfaces_.try_emplace(key).first;
  }
  auto& cell = it->second;
  auto obs = std::find_if(cell.observations.begin(), cell.observations.end(),
                          [&view](const auto& item) { return item.stamp >= 0.0 && item.view == view; });
  if (obs == cell.observations.end()) {
    obs = std::min_element(cell.observations.begin(), cell.observations.end(),
                           [](const auto& a, const auto& b) { return a.stamp < b.stamp; });
  }
  *obs = {view, point, stamp};
  cell.last_seen = stamp;
}

void MultiviewFloorFilter::prune(const Eigen::Vector3f& origin, double stamp) {
  if (stamp - last_prune_ < 1.0) return;
  const auto prune_map = [&origin, stamp](auto& map, float resolution) {
    for (auto it = map.begin(); it != map.end();) {
      const Eigen::Vector2f center((it->first.x + 0.5f) * resolution,
                                   (it->first.y + 0.5f) * resolution);
      if (stamp - it->second.last_seen > kHistorySec ||
          (center - origin.head<2>()).squaredNorm() > kCacheRadius * kCacheRadius) {
        it = map.erase(it);
      } else {
        ++it;
      }
    }
  };
  prune_map(ground_, kGroundCellSize);
  prune_map(surfaces_, kSurfaceVoxelSize);
  last_prune_ = stamp;
}

bool MultiviewFloorFilter::hasMirrorSupport(const Eigen::Vector3f& point, const Cell& view,
                                           double stamp) const {
  if (!point.allFinite() || point.cwiseAbs().maxCoeff() > 1e6f) return false;
  const Cell key = cellOf(point, kSurfaceVoxelSize);
  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dz = -1; dz <= 1; ++dz) {
        const auto it = surfaces_.find({key.x + dx, key.y + dy, key.z + dz});
        if (it == surfaces_.end()) continue;
        for (const auto& obs : it->second.observations) {
          // 相邻格的边界不能替代真正的视角基线。
          const int dx_view = obs.view.x - view.x;
          const int dy_view = obs.view.y - view.y;
          if (obs.stamp >= 0.0 && stamp - obs.stamp <= kHistorySec &&
              std::max(std::abs(dx_view), std::abs(dy_view)) >= 2 &&
              (obs.point - point).squaredNorm() <= kMirrorDistance * kMirrorDistance) {
            return true;
          }
        }
      }
    }
  }
  return false;
}

Eigen::Vector3f MultiviewFloorFilter::vertex(int x, int y, double stamp) const {
  const auto it = ground_.find({x, y, 0});
  const float level = it != ground_.end() && it->second.supported_until >= stamp
      ? it->second.height : std::numeric_limits<float>::quiet_NaN();
  return {(x + 0.5f) * kGroundCellSize, (y + 0.5f) * kGroundCellSize, level};
}

bool MultiviewFloorFilter::isReflection(const Eigen::Vector3f& origin, const Eigen::Vector3f& ray,
                                       const Cell& view, double stamp) const {
  const float height = static_cast<float>(params_.sensor_height_m);
  const float clearance = static_cast<float>(params_.below_plane_m);
  if (ray.z() >= -height + kRayHeightBand - clearance) return false;
  const float start = (-height + kRayHeightBand) / ray.z();
  const float horizontal_range = ray.head<2>().norm();
  const float end = std::min({1.0f, (-height - kRayHeightBand) / ray.z(),
                              kGroundRange / std::max(horizontal_range, kEpsilon)});
  if (start >= end) return false;

  // 在可能的地面高度区间沿射线遍历网格。每个方格由相邻实测格心构成两个三角形。
  const Eigen::Vector3f start_point = origin + start * ray;
  const float inf = std::numeric_limits<float>::infinity();
  const int step_x = ray.x() < 0.0f ? -1 : 1;
  const int step_y = ray.y() < 0.0f ? -1 : 1;
  int x = static_cast<int>(std::floor(start_point.x() / kGroundCellSize - 0.5f));
  int y = static_cast<int>(std::floor(start_point.y() / kGroundCellSize - 0.5f));
  const float delta_x = std::abs(ray.x()) > kEpsilon ? kGroundCellSize / std::abs(ray.x()) : inf;
  const float delta_y = std::abs(ray.y()) > kEpsilon ? kGroundCellSize / std::abs(ray.y()) : inf;
  float next_x = std::isfinite(delta_x)
      ? ((x + (step_x > 0 ? 1.5f : 0.5f)) * kGroundCellSize - origin.x()) / ray.x() : inf;
  float next_y = std::isfinite(delta_y)
      ? ((y + (step_y > 0 ? 1.5f : 0.5f)) * kGroundCellSize - origin.y()) / ray.y() : inf;
  float enter = start;
  const Eigen::Vector3f endpoint = origin + ray;
  const float min_up = static_cast<float>(std::cos(deg2rad(12.0)));
  while (enter < end) {
    const float exit = std::min({next_x, next_y, end});
    const Eigen::Vector3f lower = vertex(x, y, stamp);
    const Eigen::Vector3f right = vertex(x + 1, y, stamp);
    const Eigen::Vector3f upper = vertex(x, y + 1, stamp);
    const Eigen::Vector3f opposite = vertex(x + 1, y + 1, stamp);
    const auto crosses = [&](const Eigen::Vector3f& a, const Eigen::Vector3f& b,
                             const Eigen::Vector3f& c, bool upper_half) {
      if (!a.allFinite() || !b.allFinite() || !c.allFinite()) return false;
      const Eigen::Vector3f normal = (b - a).cross(c - a).normalized();
      const float distance = normal.dot(endpoint - a);
      if (normal.z() < min_up || distance > -clearance) return false;
      const float denominator = normal.dot(ray);
      if (denominator >= -kEpsilon) return false;
      const float fraction = normal.dot(a - origin) / denominator;
      if (fraction < enter - kEpsilon || fraction > exit + kEpsilon) return false;
      const Eigen::Vector3f hit = origin + fraction * ray;
      const float diagonal = (hit.x() - lower.x()) + (hit.y() - lower.y());
      if (upper_half ? diagonal < kGroundCellSize - kEpsilon
                     : diagonal > kGroundCellSize + kEpsilon) return false;
      return hasMirrorSupport(endpoint - 2.0f * distance * normal, view, stamp);
    };
    if (crosses(lower, right, upper, false) || crosses(opposite, upper, right, true)) return true;
    if (next_x < next_y) {
      enter = next_x;
      next_x += delta_x;
      x += step_x;
    } else {
      enter = next_y;
      next_y += delta_y;
      y += step_y;
    }
  }
  return false;
}

PointCloudPtr MultiviewFloorFilter::filter(const PointCloudPtr& cloud_body,
                                          const Eigen::Isometry3d& pose_raw, double stamp) {
  if (!params_.enabled || !cloud_body || cloud_body->empty() || !std::isfinite(stamp) ||
      !pose_raw.matrix().allFinite() || pose_raw.translation().cwiseAbs().maxCoeff() > 1e6 ||
      !std::isfinite(params_.sensor_height_m) || params_.sensor_height_m <= kRayHeightBand ||
      !std::isfinite(params_.below_plane_m) || params_.below_plane_m <= 0.0) return cloud_body;
  if (stamp < last_stamp_) reset();
  if (stamp == last_stamp_) return cloud_body;
  last_stamp_ = stamp;

  const Eigen::Vector3f origin = pose_raw.translation().cast<float>();
  Cell view = cellOf(origin, kViewSize);
  view.z = 0;
  const Eigen::Matrix3f rotation = pose_raw.linear().cast<float>();
  prune(origin, stamp);

  std::vector<Eigen::Vector3f> offsets;
  pcl::Indices kept;
  offsets.reserve(cloud_body->size());
  kept.reserve(cloud_body->size());
  for (size_t i = 0; i < cloud_body->size(); ++i) {
    offsets.emplace_back(rotation * (*cloud_body)[i].getVector3fMap());
    const Eigen::Vector3f& offset = offsets.back();
    // 尚未积累二维地面支撑时保留完整扫描。
    if (!offset.allFinite() || ground_.size() < 3 || !isReflection(origin, offset, view, stamp)) {
      kept.push_back(static_cast<int>(i));
    }
  }

  // 先判定整帧，再用保留点更新模型。本帧的数据不能给自己的镜像提供证据。
  std::vector<GroundCell*> touched;
  for (const int index : kept) {
    const auto& offset = offsets[index];
    if (offset.allFinite()) remember(origin + offset, offset, view, stamp, touched);
  }
  for (auto* cell : touched) updateGroundHeight(*cell, stamp);
  if (kept.size() == cloud_body->size()) return cloud_body;
  auto filtered = std::make_shared<PointCloudT>();
  pcl::copyPointCloud(*cloud_body, kept, *filtered);
  return filtered;
}

void MultiviewFloorFilter::reset() {
  ground_.clear();
  surfaces_.clear();
  last_stamp_ = -1.0;
  last_prune_ = -1.0;
}

}  // namespace point_lio_backend
