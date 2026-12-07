#include "point_lio_backend/floor_filter.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace point_lio_backend {
namespace {

constexpr int kHalfGrid = 12;
constexpr int kGridWidth = 2 * kHalfGrid;  // 1 m 格子，覆盖 body 周围 ±12 m
constexpr float kSeedBand = 0.18f;
constexpr float kPlaneInlierBand = 0.045f;
constexpr float kSupportRadius = 0.45f;
constexpr size_t kMinSeeds = 8;
constexpr size_t kMaxHistoryFrames = 6;
constexpr double kMaxHistoryAge = 0.65;

struct FloorSample {
  Eigen::Vector3f point;
  bool current;
};

struct FloorCell {
  std::vector<FloorSample> samples;
  Eigen::Vector3f center = Eigen::Vector3f::Zero();
  Eigen::Vector3f normal = Eigen::Vector3f::Zero();
};

using FloorGrid = std::array<FloorCell, kGridWidth * kGridWidth>;

FloorCell* cellAt(FloorGrid& grid, const Eigen::Vector2f& xy) {
  if (!(xy.array() >= -kHalfGrid).all() || !(xy.array() < kHalfGrid).all()) {
    return nullptr;
  }
  const int x = static_cast<int>(std::floor(xy.x())) + kHalfGrid;
  const int y = static_cast<int>(std::floor(xy.y())) + kHalfGrid;
  return &grid[y * kGridWidth + x];
}

void fitFloor(FloorCell& cell) {
  auto& samples = cell.samples;
  if (samples.size() < kMinSeeds) return;

  // 高度中位数筛掉虚点和地面上杂物，再在局部格子里拟合平面。
  const auto middle = samples.begin() + samples.size() / 2;
  std::nth_element(samples.begin(), middle, samples.end(),
                   [](const auto& lhs, const auto& rhs) { return lhs.point.z() < rhs.point.z(); });
  const float median_z = middle->point.z();
  samples.erase(std::remove_if(samples.begin(), samples.end(), [median_z](const auto& sample) {
    return std::abs(sample.point.z() - median_z) > kPlaneInlierBand;
  }), samples.end());
  const auto current_count = std::count_if(samples.begin(), samples.end(),
                                           [](const auto& sample) { return sample.current; });
  // 当前帧也要看见这块地面，避免用过去的平面跨过楼梯或落差。
  if (samples.size() < kMinSeeds || current_count < 2) return;

  for (const auto& sample : samples) cell.center += sample.point;
  cell.center /= static_cast<float>(samples.size());
  Eigen::Matrix3f covariance = Eigen::Matrix3f::Zero();
  for (const auto& sample : samples) {
    const Eigen::Vector3f delta = sample.point - cell.center;
    covariance += delta * delta.transpose();
  }
  covariance /= static_cast<float>(samples.size());
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> fit(covariance);
  if (fit.info() != Eigen::Success || fit.eigenvalues()(1) < 0.008f ||
      fit.eigenvalues()(0) > 0.025f * 0.025f) {
    return;
  }
  const Eigen::Vector3f normal = fit.eigenvectors().col(0);
  if (std::abs(normal.z()) < std::cos(deg2rad(8.0))) return;
  cell.normal = normal.z() > 0.0f ? normal : -normal;
}

bool hasFloorSupport(const FloorCell& cell, const Eigen::Vector2f& hit) {
  unsigned quadrants = 0;
  for (const auto& sample : cell.samples) {
    const Eigen::Vector2f offset = sample.point.head<2>() - hit;
    if (offset.squaredNorm() > kSupportRadius * kSupportRadius) continue;
    const unsigned quadrant = (offset.x() >= 0.0f ? 1u : 0u) |
                              (offset.y() >= 0.0f ? 2u : 0u);
    quadrants |= 1u << quadrant;
    if (quadrants == 0xFu) return true;
  }
  return false;
}

bool isBelowSupportedFloor(FloorGrid& grid, const Eigen::Vector3f& point,
                           float floor_z, float clearance) {
  if (!point.allFinite() || point.z() >= floor_z + kSeedBand - clearance) return false;
  // 先用安装高度找射线穿过的格子，再用该格子实测平面求交。
  const Eigen::Vector2f footprint = point.head<2>() * (floor_z / point.z());
  const FloorCell* cell = cellAt(grid, footprint);
  if (!cell || cell->normal.z() == 0.0f ||
      cell->normal.dot(point - cell->center) >= -clearance) {
    return false;
  }
  const float fraction = cell->normal.dot(cell->center) / cell->normal.dot(point);
  if (!(fraction > 0.0f && fraction < 1.0f)) return false;
  const Eigen::Vector2f hit = fraction * point.head<2>();
  return cellAt(grid, hit) == cell && hasFloorSupport(*cell, hit);
}

}  // namespace

PointCloudPtr FloorFilter::filter(const PointCloudPtr& cloud_body,
                                 const Eigen::Isometry3d& pose_raw, double stamp) {
  if (!params_.enabled || !cloud_body || cloud_body->empty() || !pose_raw.matrix().allFinite() ||
      !std::isfinite(stamp) ||
      !std::isfinite(params_.sensor_height_m) || params_.sensor_height_m <= kSeedBand ||
      !std::isfinite(params_.below_plane_m) || params_.below_plane_m <= 0.0) {
    return cloud_body;
  }

  if (!history_.empty() && stamp <= history_.back().stamp) reset();
  while (!history_.empty() && (stamp - history_.front().stamp > kMaxHistoryAge ||
                               history_.size() >= kMaxHistoryFrames)) {
    history_.pop_front();
  }
  const auto floor_z = static_cast<float>(-params_.sensor_height_m);
  const auto clearance = static_cast<float>(params_.below_plane_m);
  const Eigen::Matrix3f body_to_level = pose_raw.linear().cast<float>();
  auto& current = history_.emplace_back();
  current.stamp = stamp;
  current.origin = pose_raw.translation();
  for (const auto& point : *cloud_body) {
    const Eigen::Vector3f level = body_to_level * point.getVector3fMap();
    if (std::abs(level.z() - floor_z) <= kSeedBand &&
        level.head<2>().cwiseAbs().maxCoeff() < kHalfGrid) {
      current.points.push_back(level);
    }
  }

  FloorGrid grid;
  for (const auto& frame : history_) {
    const Eigen::Vector3f offset = (frame.origin - current.origin).cast<float>();
    for (const auto& point : frame.points) {
      const Eigen::Vector3f relative = point + offset;
      if (std::abs(relative.z() - floor_z) > kSeedBand) continue;
      if (FloorCell* cell = cellAt(grid, relative.head<2>())) {
        cell->samples.push_back({relative, &frame == &current});
      }
    }
  }
  for (auto& cell : grid) fitFloor(cell);

  PointCloudPtr filtered;
  for (auto it = cloud_body->begin(); it != cloud_body->end(); ++it) {
    const Eigen::Vector3f level = body_to_level * it->getVector3fMap();
    if (isBelowSupportedFloor(grid, level, floor_z, clearance)) {
      if (!filtered) {
        filtered.reset(new PointCloudT());
        filtered->header = cloud_body->header;
        filtered->sensor_origin_ = cloud_body->sensor_origin_;
        filtered->sensor_orientation_ = cloud_body->sensor_orientation_;
        filtered->is_dense = cloud_body->is_dense;
        filtered->reserve(cloud_body->size());
        filtered->points.insert(filtered->points.end(), cloud_body->begin(), it);
      }
    } else if (filtered) {
      filtered->points.push_back(*it);
    }
  }
  if (!filtered) return cloud_body;
  filtered->width = static_cast<uint32_t>(filtered->points.size());
  filtered->height = 1;
  return filtered;
}

}  // namespace point_lio_backend
