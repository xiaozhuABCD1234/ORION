#include "costmap_core/costmap.hpp"

#include <opencv2/imgproc.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace costmap_2d {

namespace {

float logOddsOfProbability(double probability) {
  const double clamped = std::min(1.0 - 1e-6, std::max(1e-6, probability));
  return static_cast<float>(std::log(clamped / (1.0 - clamped)));
}

// 拟合 z = a + gx*(x-x0) + gy*(y-y0)。
// 用 PCL 的 RANSAC 垂直平面模型替代手写正规方程:内点判定/系数优化交给成熟实现,
// 退化点云(三点共线、少量离群点)上比闭式最小二乘稳。
bool fitGroundPlane(const std::vector<Eigen::Vector3d>& points, double x0, double y0,
                    double* a, double* gx, double* gy) {
  if (points.size() < 6) return false;

  // RANSAC 对坐标量级敏感:先平移到传感器位置附近再拟合,减小大坐标下的浮点误差。
  pcl::PointCloud<pcl::PointXYZ> cloud;
  cloud.reserve(points.size());
  for (const auto& point : points) {
    pcl::PointXYZ pcl_point;
    pcl_point.x = static_cast<float>(point.x() - x0);
    pcl_point.y = static_cast<float>(point.y() - y0);
    pcl_point.z = static_cast<float>(point.z());
    cloud.push_back(pcl_point);
  }

  pcl::SACSegmentation<pcl::PointXYZ> segmentation;
  segmentation.setOptimizeCoefficients(true);
  segmentation.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
  segmentation.setMethodType(pcl::SAC_RANSAC);
  segmentation.setAxis(Eigen::Vector3f::UnitZ());
  // 地面坡度上限 0.30 对应约 17°;这里放宽到 30°(tan≈0.58),既容纳缓坡,
  // 又拒绝墙面/天花板这类与 z 轴近平行的平面。
  segmentation.setEpsAngle(30.0 * M_PI / 180.0);
  segmentation.setDistanceThreshold(0.05);
  segmentation.setMaxIterations(200);
  pcl::PointCloud<pcl::PointXYZ>::ConstPtr input(
      &cloud, [](const pcl::PointCloud<pcl::PointXYZ>*) {});
  segmentation.setInputCloud(input);

  pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
  pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
  segmentation.segment(*inliers, *coefficients);
  // 与旧实现一致:有效内点不足 6 个视为拟合失败,保留上一帧地面基准。
  if (coefficients->values.size() < 4 || inliers->indices.size() < 6) return false;

  // 平面方程 na*u + nb*v + nc*z + nd = 0(u=x-x0, v=y-y0),
  // 点云已平移,换算后 z = a + gx*u + gy*v,a 即 (x0,y0) 处的截距。
  double na = coefficients->values[0];
  double nb = coefficients->values[1];
  double nc = coefficients->values[2];
  double nd = coefficients->values[3];
  if (!std::isfinite(na) || !std::isfinite(nb) || !std::isfinite(nc) || !std::isfinite(nd)) {
    return false;
  }
  if (std::abs(nc) < 1e-6) return false;
  if (nc < 0.0) {  // 法向统一朝上,避免截距符号翻转
    na = -na;
    nb = -nb;
    nc = -nc;
    nd = -nd;
  }
  *gx = -na / nc;
  *gy = -nb / nc;
  *a = -nd / nc;
  return true;
}

}  // namespace

RollingCostmap::RollingCostmap(const CostmapParams& params) : params_(params) {
  params_.resolution = std::max(0.01, params_.resolution);
  const int width = std::max(4, static_cast<int>(std::lround(params_.width / params_.resolution)));
  const int height = std::max(4, static_cast<int>(std::lround(params_.height / params_.resolution)));
  params_.width = width * params_.resolution;
  params_.height = height * params_.resolution;
  params_.recenter_distance = std::max(0.05, params_.recenter_distance);
  params_.max_range = std::max(0.1, params_.max_range);
  params_.blind_hold_sec = std::max(0.0, params_.blind_hold_sec);
  params_.raycast_dedupe_deg = std::max(0.0, params_.raycast_dedupe_deg);
  params_.min_component_cells = std::max(1, params_.min_component_cells);
  params_.obstacle_near_range = std::max(0.0, params_.obstacle_near_range);
  params_.obstacle_min_points_near = std::max(1, params_.obstacle_min_points_near);

  occupied_threshold_ = logOddsOfProbability(0.65);
  ray_block_odds_ = 0.9f * static_cast<float>(params_.max_log_odds);
  free_ray_occupied_delta_ = static_cast<float>(params_.free_ray_occupied_delta);
  min_log_odds_ = static_cast<float>(params_.min_log_odds);
  max_log_odds_ = static_cast<float>(params_.max_log_odds);
  occupied_delta_ = static_cast<float>(params_.occupied_log_odds);
  free_delta_ = -static_cast<float>(params_.free_log_odds);
  occupied_decay_ = static_cast<float>(params_.occupied_decay);
  free_decay_ = static_cast<float>(params_.free_decay);
  max_range2_ = params_.max_range * params_.max_range;
  obstacle_near_range2_ = params_.obstacle_near_range * params_.obstacle_near_range;
  obstacle_min_points_near_ = params_.obstacle_min_points_near;
  ground_smoothing_ = std::min(1.0, std::max(0.01, params_.ground_smoothing));
  ground_max_slope_ = std::max(0.01, params_.ground_max_slope);
  ground_fit_band_ = std::max(0.10, params_.ground_fit_band);

  allocate(width, height, -0.5 * params_.width, -0.5 * params_.height);
}

double RollingCostmap::groundHeight(double x, double y) const {
  if (!ground_valid_) return 0.0;
  return ground_a_ + ground_gx_ * (x - ground_x_) + ground_gy_ * (y - ground_y_);
}

double RollingCostmap::heightAt(const Eigen::Vector3d& world) const {
  if (!params_.ground_relative || !ground_valid_) return world.z();
  return world.z() - groundHeight(world.x(), world.y());
}

bool RollingCostmap::heightAboveGround(const Eigen::Vector3d& world, double* height) const {
  if (!params_.ground_relative) {
    *height = world.z();
    return true;
  }
  if (!ground_valid_) return false;
  *height = heightAt(world);
  return true;
}

void RollingCostmap::updateGroundLevel(const PointCloudT& ground,
                                       const Eigen::Isometry3d& sensor_to_map) {
  if (!params_.ground_relative) {
    ground_valid_ = false;
    clear_min_z_ = static_cast<float>(params_.clear_min_z);
    clear_max_z_ = static_cast<float>(params_.clear_max_z);
    obstacle_min_z_ = static_cast<float>(params_.obstacle_min_z);
    obstacle_max_z_ = static_cast<float>(params_.obstacle_max_z);
    return;
  }

  const Eigen::Vector3d sensor = sensor_to_map.translation();
  const double radius = std::max(0.5, params_.ground_radius);
  const double above_sensor = std::min(ground_fit_band_, ground_valid_ ? 0.60 : 0.20);
  std::vector<Eigen::Vector3d> heights;
  heights.reserve(ground.points.size());
  for (const auto& point : ground.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
    const Eigen::Vector3d world = sensor_to_map * Eigen::Vector3d(point.x, point.y, point.z);
    const double dx = world.x() - sensor.x();
    const double dy = world.y() - sensor.y();
    if (dx * dx + dy * dy > radius * radius) continue;
    const double dz = world.z() - sensor.z();
    if (dz < -ground_fit_band_ || dz > above_sensor) continue;
    heights.push_back(world);
  }
  if (heights.size() < 6) return;

  double estimate = 0.0;
  double slope_x = 0.0;
  double slope_y = 0.0;
  if (!fitGroundPlane(heights, sensor.x(), sensor.y(), &estimate, &slope_x, &slope_y)) return;
  slope_x = std::min(ground_max_slope_, std::max(-ground_max_slope_, slope_x));
  slope_y = std::min(ground_max_slope_, std::max(-ground_max_slope_, slope_y));

  if (!ground_valid_) {
    ground_x_ = sensor.x();
    ground_y_ = sensor.y();
    ground_a_ = estimate;
    ground_gx_ = slope_x;
    ground_gy_ = slope_y;
    ground_valid_ = true;
    return;
  }

  const double current_height = groundHeight(sensor.x(), sensor.y());
  double delta = ground_smoothing_ * (estimate - current_height);
  const double limit = std::max(0.01, params_.ground_max_step);
  delta = std::min(limit, std::max(-limit, delta));
  ground_gx_ = std::min(ground_max_slope_,
                        std::max(-ground_max_slope_,
                                 ground_gx_ + ground_smoothing_ * (slope_x - ground_gx_)));
  ground_gy_ = std::min(ground_max_slope_,
                        std::max(-ground_max_slope_,
                                 ground_gy_ + ground_smoothing_ * (slope_y - ground_gy_)));
  ground_x_ = sensor.x();
  ground_y_ = sensor.y();
  ground_a_ = current_height + delta;
}

void RollingCostmap::allocate(int width, int height, double origin_x, double origin_y) {
  width_ = width;
  height_ = height;
  origin_x_ = origin_x;
  origin_y_ = origin_y;
  const size_t size = static_cast<size_t>(width_) * static_cast<size_t>(height_);
  log_odds_.assign(size, 0.0f);
  last_seen_.assign(size, -std::numeric_limits<double>::max());
  resetFrameMasks();
  occupied_cells_ = 0;
  ++version_;
}

void RollingCostmap::resetFrameMasks() {
  // 至少保障 addFree 里按下标访问是安全的;真正的“清空 + 重建”在 update() 里做。
  const size_t size = log_odds_.size();
  if (frame_hits_.size() != size) {
    frame_hits_.assign(size, 0);
    frame_hit_height_.assign(size, 0.0f);
  }
  if (frame_blocked_.size() != size) frame_blocked_.assign(size, 0);
  if (frame_cleared_.size() != size) frame_cleared_.assign(size, 0);
  if (frame_ground_z_.size() != size) {
    frame_ground_z_.assign(size, std::numeric_limits<float>::infinity());
  }
}

void RollingCostmap::reset(double robot_x, double robot_y) {
  allocate(width_, height_, robot_x - 0.5 * params_.width, robot_y - 0.5 * params_.height);
}

bool RollingCostmap::index(double x, double y, int* cell_x, int* cell_y) const {
  const int cx = static_cast<int>(std::floor((x - origin_x_) / params_.resolution));
  const int cy = static_cast<int>(std::floor((y - origin_y_) / params_.resolution));
  if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) return false;
  *cell_x = cx;
  *cell_y = cy;
  return true;
}

bool RollingCostmap::needsRecenter(double robot_x, double robot_y) const {
  const double center_x = origin_x_ + 0.5 * params_.width;
  const double center_y = origin_y_ + 0.5 * params_.height;
  const double dx = std::abs(robot_x - center_x);
  const double dy = std::abs(robot_y - center_y);
  return dx > params_.recenter_distance || dy > params_.recenter_distance;
}

void RollingCostmap::recenter(double robot_x, double robot_y) {
  const double target_x = robot_x - 0.5 * params_.width;
  const double target_y = robot_y - 0.5 * params_.height;
  const int shift_x = static_cast<int>(
      std::lround((target_x - origin_x_) / params_.resolution));
  const int shift_y = static_cast<int>(
      std::lround((target_y - origin_y_) / params_.resolution));
  if (shift_x == 0 && shift_y == 0) return;

  std::vector<float> log_odds(static_cast<size_t>(width_) * static_cast<size_t>(height_), 0.0f);
  std::vector<double> last_seen(log_odds.size(), -std::numeric_limits<double>::max());

  for (int y = 0; y < height_; ++y) {
    const int source_y = y + shift_y;
    if (source_y < 0 || source_y >= height_) continue;
    for (int x = 0; x < width_; ++x) {
      const int source_x = x + shift_x;
      if (source_x < 0 || source_x >= width_) continue;
      const size_t target = static_cast<size_t>(y) * static_cast<size_t>(width_) +
                            static_cast<size_t>(x);
      const size_t source = static_cast<size_t>(source_y) * static_cast<size_t>(width_) +
                            static_cast<size_t>(source_x);
      log_odds[target] = log_odds_[source];
      last_seen[target] = last_seen_[source];
    }
  }

  log_odds_ = std::move(log_odds);
  last_seen_ = std::move(last_seen);
  origin_x_ += shift_x * params_.resolution;
  origin_y_ += shift_y * params_.resolution;
  occupied_cells_ = countOccupied();
  ++version_;
}

void RollingCostmap::addFree(int x, int y, double now_sec, bool ground_endpoint) {
  const size_t p = position(x, y);
  // 1 = 本帧命中的障碍格:不允许被“从枝叶缝隙穿透过去”的射线擦掉,
  // 否则半透光的灌木前缘会随着几束穿透光闪烁(本帧刚 +1.05 又被扣回去)。
  // 2 = 命中格 8 邻域里“当前仍占据”的格:0.05 m 格边界上的抖动会让命中在两格之间
  // 跳来跳去,邻格不保护的话灌木/墙的边界依然会闪。只保护已占据的格,
  // 不阻碍正常自由空间(未知格/空闲格)被射线清出来。
  if (frame_blocked_[p] == 1 || frame_cleared_[p]) return;
  if (!ground_endpoint && frame_blocked_[p] == 2 && log_odds_[p] >= occupied_threshold_) return;
  frame_cleared_[p] = 1;
  frame_observed_ = true;
  const float previous = log_odds_[p];
  if (previous >= occupied_threshold_) {
    const float delta = ground_endpoint ? occupied_delta_ : free_ray_occupied_delta_;
    log_odds_[p] = std::max(0.0f, previous - delta);
  } else {
    log_odds_[p] = std::max(min_log_odds_, previous - free_delta_);
  }
  if (previous >= occupied_threshold_ && log_odds_[p] < occupied_threshold_) {
    if (occupied_cells_ > 0) --occupied_cells_;
  }
  last_seen_[p] = now_sec;
}

void RollingCostmap::addOccupied(int x, int y, double now_sec) {
  const size_t p = position(x, y);
  const float previous = log_odds_[p];
  log_odds_[p] = std::min(max_log_odds_, previous + occupied_delta_);
  if (previous < occupied_threshold_ && log_odds_[p] >= occupied_threshold_) {
    ++occupied_cells_;
  }
  last_seen_[p] = now_sec;
  frame_observed_ = true;
}

void RollingCostmap::castRay(int start_x, int start_y, int end_x, int end_y, double h_start,
                             double h_end, double now_sec) {
  const int delta_x = std::abs(end_x - start_x);
  const int delta_y = std::abs(end_y - start_y);
  if (delta_x == 0 && delta_y == 0) return;

  const int step_x = end_x > start_x ? 1 : (end_x < start_x ? -1 : 0);
  const int step_y = end_y > start_y ? 1 : (end_y < start_y ? -1 : 0);
  const double span = std::max(1e-9, std::hypot(static_cast<double>(delta_x),
                                                static_cast<double>(delta_y)));
  const double t_delta_x = step_x != 0 ? span / std::abs(end_x - start_x) : 0.0;
  const double t_delta_y = step_y != 0 ? span / std::abs(end_y - start_y) : 0.0;
  double t_max_x = step_x != 0 ? 0.5 * t_delta_x : std::numeric_limits<double>::max();
  double t_max_y = step_y != 0 ? 0.5 * t_delta_y : std::numeric_limits<double>::max();

  const double h_span = h_end - h_start;
  // 只有反复观测到的真实障碍才阻断射线;一次性鬼影(低级数)会被射线清掉。
  const float block_odds = std::max(ray_block_odds_, occupied_threshold_);
  int x = start_x;
  int y = start_y;
  double t = 0.0;

  while (x != end_x || y != end_y) {
    if (t_max_x < t_max_y) {
      x += step_x;
      t = t_max_x;
      t_max_x += t_delta_x;
    } else {
      y += step_y;
      t = t_max_y;
      t_max_y += t_delta_y;
    }
    if (x < 0 || y < 0 || x >= width_ || y >= height_) return;
    if (x == end_x && y == end_y) return;

    const double height = h_start + (t / span) * h_span;
    if (height < clear_min_z_ || height > clear_max_z_) continue;

    const size_t p = position(x, y);
    if (frame_blocked_[p] == 1 && log_odds_[p] >= block_odds) return;
    addFree(x, y, now_sec);
  }
}

void RollingCostmap::clearGround(const std::vector<Eigen::Vector3d>& ground,
                                 const Eigen::Vector3d& origin, double now_sec) {
  const double origin_height = heightAt(origin);
  const int origin_x = static_cast<int>(std::floor((origin.x() - origin_x_) / params_.resolution));
  const int origin_y = static_cast<int>(std::floor((origin.y() - origin_y_) / params_.resolution));
  const bool origin_valid = origin_x >= 0 && origin_y >= 0 && origin_x < width_ &&
                            origin_y < height_;
  std::vector<uint8_t> seen(static_cast<size_t>(width_) * static_cast<size_t>(height_), 0);

  // Direct returns take priority over rays that only pass through a cell.
  for (const auto& world : ground) {
    int cx = 0;
    int cy = 0;
    if (index(world.x(), world.y(), &cx, &cy)) addFree(cx, cy, now_sec, true);
  }
  if (!origin_valid) return;

  for (const auto& world : ground) {
    const int cx = static_cast<int>(std::floor((world.x() - origin_x_) / params_.resolution));
    const int cy = static_cast<int>(std::floor((world.y() - origin_y_) / params_.resolution));
    if (cx >= 0 && cy >= 0 && cx < width_ && cy < height_) {
      const size_t cell = position(cx, cy);
      if (seen[cell]) continue;
      seen[cell] = 1;
    }
    // The ray can clear the window even when the measured endpoint is outside it.
    castRay(origin_x, origin_y, cx, cy, origin_height, heightAt(world), now_sec);
  }
}

void RollingCostmap::clearFreeSpace(const PointCloudT& nonground,
                                    const Eigen::Isometry3d& sensor_to_map, double now_sec) {
  const Eigen::Vector3d origin = sensor_to_map.translation();
  const double origin_height = heightAt(origin);
  const int origin_x = static_cast<int>(std::floor((origin.x() - origin_x_) / params_.resolution));
  const int origin_y = static_cast<int>(std::floor((origin.y() - origin_y_) / params_.resolution));
  if (origin_x < 0 || origin_y < 0 || origin_x >= width_ || origin_y >= height_) return;

  std::vector<uint8_t> seen(static_cast<size_t>(width_) * static_cast<size_t>(height_), 0);
  const double dedupe_deg = params_.raycast_dedupe_deg;
  const int buckets =
      dedupe_deg > 0.0 ? std::max(1, static_cast<int>(std::lround(360.0 / dedupe_deg))) : 0;
  std::vector<double> bucket_range(buckets > 0 ? static_cast<size_t>(buckets) : 0, -1.0);
  std::vector<Eigen::Vector3d> bucket_point(buckets > 0 ? static_cast<size_t>(buckets) : 0);

  for (const auto& point : nonground.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
    const Eigen::Vector3d world = sensor_to_map * Eigen::Vector3d(point.x, point.y, point.z);
    const double dx = world.x() - origin.x();
    const double dy = world.y() - origin.y();
    const double dz = world.z() - origin.z();
    const double range2 = dx * dx + dy * dy + dz * dz;
    if (range2 > max_range2_) continue;
    double height = 0.0;
    if (!heightAboveGround(world, &height)) continue;
    // 只让“低处”的点参与清障;天花板等高处点会把射线拉高,不能代表地面空闲。
    if (height > clear_max_z_) continue;

    int end_x = 0;
    int end_y = 0;
    if (index(world.x(), world.y(), &end_x, &end_y)) {
      const size_t cell = position(end_x, end_y);
      if (seen[cell] != 0) continue;
      seen[cell] = 1;
      castRay(origin_x, origin_y, end_x, end_y, origin_height, height, now_sec);
      continue;
    }
    if (buckets <= 0) {
      const int end_x = static_cast<int>(std::floor((world.x() - origin_x_) / params_.resolution));
      const int end_y = static_cast<int>(std::floor((world.y() - origin_y_) / params_.resolution));
      castRay(origin_x, origin_y, end_x, end_y, origin_height, height, now_sec);
      continue;
    }
    double azimuth = std::atan2(dy, dx);
    if (azimuth < 0.0) azimuth += 2.0 * M_PI;
    const int bucket = std::min(
        buckets - 1, static_cast<int>(azimuth / (2.0 * M_PI) * static_cast<double>(buckets)));
    // 窗外的点按方位角保留最远的一个,把射线一直清到窗口边界,
    // 否则机器人身边只会留下几条扇形空白,其余永远是未知。
    if (range2 <= bucket_range[static_cast<size_t>(bucket)]) continue;
    bucket_range[static_cast<size_t>(bucket)] = range2;
    bucket_point[static_cast<size_t>(bucket)] = world;
  }

  for (int bucket = 0; bucket < buckets; ++bucket) {
    const size_t slot = static_cast<size_t>(bucket);
    if (bucket_range[slot] < 0.0) continue;
    const Eigen::Vector3d& world = bucket_point[slot];
    const double height = heightAt(world);
    const int end_x = static_cast<int>(std::floor((world.x() - origin_x_) / params_.resolution));
    const int end_y = static_cast<int>(std::floor((world.y() - origin_y_) / params_.resolution));
    castRay(origin_x, origin_y, end_x, end_y, origin_height, height, now_sec);
  }
}

double RollingCostmap::obstacleHeight(const Eigen::Vector3d& world, int x, int y) const {
  if (!params_.ground_relative) return world.z();
  const float cell_ground = frame_ground_z_[position(x, y)];
  if (std::isfinite(cell_ground)) return world.z() - cell_ground;

  // Prefer nearby measured ground to an extrapolated plane on uneven paths.
  constexpr int radius = 2;
  int best_distance = 2 * radius * radius + 1;
  double ground = groundHeight(world.x(), world.y());
  for (int ny = std::max(0, y - radius); ny <= std::min(height_ - 1, y + radius); ++ny) {
    for (int nx = std::max(0, x - radius); nx <= std::min(width_ - 1, x + radius); ++nx) {
      const int dx = nx - x;
      const int dy = ny - y;
      const int distance = dx * dx + dy * dy;
      const double z = frame_ground_z_[position(nx, ny)];
      if (distance > best_distance || !std::isfinite(z)) continue;
      ground = distance == best_distance ? std::min(ground, z) : z;
      best_distance = distance;
    }
  }
  return world.z() - ground;
}

void RollingCostmap::collectObstacleHits(const PointCloudT& nonground,
                                         const Eigen::Isometry3d& sensor_to_map) {
  const Eigen::Vector3d origin = sensor_to_map.translation();
  for (const auto& point : nonground.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
    const Eigen::Vector3d world = sensor_to_map * Eigen::Vector3d(point.x, point.y, point.z);
    const double dx = world.x() - origin.x();
    const double dy = world.y() - origin.y();
    const double dz = world.z() - origin.z();
    if (dx * dx + dy * dy + dz * dz > max_range2_) continue;
    int cell_x = 0;
    int cell_y = 0;
    if (!index(world.x(), world.y(), &cell_x, &cell_y)) continue;
    const double height = obstacleHeight(world, cell_x, cell_y);
    if (height < obstacle_min_z_ || height > obstacle_max_z_) continue;
    const size_t p = position(cell_x, cell_y);
    if (frame_hits_[p] == 0) frame_hit_height_[p] = static_cast<float>(heightAt(world));
    if (frame_hits_[p] < std::numeric_limits<uint16_t>::max()) ++frame_hits_[p];
  }
}

void RollingCostmap::selectObstacleCells(const Eigen::Isometry3d& sensor_to_map) {
  const Eigen::Vector3d origin = sensor_to_map.translation();
  const int min_points = std::max(1, obstacle_min_points_near_);
  if (min_points > 1 && obstacle_near_range2_ > 0.0) {
    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) {
        const size_t p = position(x, y);
        const int hits = static_cast<int>(frame_hits_[p]);
        if (hits == 0 || hits >= min_points) continue;
        const double cell_x = origin_x_ + (static_cast<double>(x) + 0.5) * params_.resolution;
        const double cell_y = origin_y_ + (static_cast<double>(y) + 0.5) * params_.resolution;
        const double dx = cell_x - origin.x();
        const double dy = cell_y - origin.y();
        if (dx * dx + dy * dy > obstacle_near_range2_) continue;
        // 近处单格只有零星 1 个点(草尖/落叶/飞虫/抖动):本帧不当作障碍。
        frame_hits_[p] = 0;
      }
    }
  }

  // frame_blocked_:1 = 命中格,2 = 命中格 8 邻域中当前仍占据的格(见 addFree)。
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      if (frame_hits_[position(x, y)] == 0) continue;
      frame_blocked_[position(x, y)] = 1;
    }
  }
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      if (frame_blocked_[position(x, y)] != 1) continue;
      for (int offset_y = -1; offset_y <= 1; ++offset_y) {
        const int ny = y + offset_y;
        if (ny < 0 || ny >= height_) continue;
        for (int offset_x = -1; offset_x <= 1; ++offset_x) {
          const int nx = x + offset_x;
          if (nx < 0 || nx >= width_) continue;
          const size_t neighbour = position(nx, ny);
          if (frame_blocked_[neighbour] != 0) continue;
          if (log_odds_[neighbour] < occupied_threshold_) continue;
          frame_blocked_[neighbour] = 2;
        }
      }
    }
  }
}

void RollingCostmap::markObstacles(const Eigen::Isometry3d& sensor_to_map, double now_sec) {
  const Eigen::Vector3d origin = sensor_to_map.translation();
  const double origin_height = heightAt(origin);
  const int sensor_cell_x =
      static_cast<int>(std::floor((origin.x() - origin_x_) / params_.resolution));
  const int sensor_cell_y =
      static_cast<int>(std::floor((origin.y() - origin_y_) / params_.resolution));
  const bool sensor_cell_valid =
      sensor_cell_x >= 0 && sensor_cell_y >= 0 && sensor_cell_x < width_ &&
      sensor_cell_y < height_;

  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      const size_t p = position(x, y);
      if (frame_blocked_[p] != 1) continue;
      if (sensor_cell_valid) {
        castRay(sensor_cell_x, sensor_cell_y, x, y, origin_height,
                static_cast<double>(frame_hit_height_[p]), now_sec);
      }
      addOccupied(x, y, now_sec);
    }
  }
}

void RollingCostmap::update(const PointCloudT& ground, const PointCloudT& nonground,
                            const Eigen::Isometry3d& sensor_to_map, double now_sec) {
  updateGroundLevel(ground, sensor_to_map);
  if (params_.ground_relative && !ground_valid_) {
    // 地面基准还没建立时不做任何标记,避免用错误高度带制造一次性鬼影。
    return;
  }
  resetFrameMasks();
  std::fill(frame_hits_.begin(), frame_hits_.end(), 0);
  std::fill(frame_hit_height_.begin(), frame_hit_height_.end(), 0.0f);
  std::fill(frame_blocked_.begin(), frame_blocked_.end(), 0);
  std::fill(frame_cleared_.begin(), frame_cleared_.end(), 0);
  std::fill(frame_ground_z_.begin(), frame_ground_z_.end(), std::numeric_limits<float>::infinity());
  frame_observed_ = false;

  const Eigen::Vector3d origin = sensor_to_map.translation();
  const double ground_upper = params_.ground_relative ? std::min(0.30f, clear_max_z_) : clear_max_z_;
  std::vector<Eigen::Vector3d> ground_samples;
  ground_samples.reserve(ground.size());
  for (const auto& point : ground) {
    const Eigen::Vector3d raw(point.x, point.y, point.z);
    if (!raw.allFinite() || raw.squaredNorm() > max_range2_) continue;
    const Eigen::Vector3d world = sensor_to_map * raw;
    const double height = heightAt(world);
    if (height < clear_min_z_ || height > ground_upper) continue;
    ground_samples.push_back(world);
    int x = 0;
    int y = 0;
    if (params_.ground_relative && index(world.x(), world.y(), &x, &y)) {
      float& z = frame_ground_z_[position(x, y)];
      z = std::min(z, static_cast<float>(world.z()));
    }
  }

  // 先定“本帧确认了哪些障碍格”,再做清障:被命中的格本帧不参与清障扣减。
  collectObstacleHits(nonground, sensor_to_map);
  selectObstacleCells(sensor_to_map);
  clearGround(ground_samples, origin, now_sec);
  clearFreeSpace(nonground, sensor_to_map, now_sec);
  markObstacles(sensor_to_map, now_sec);
  if (frame_observed_) ++version_;
}

void RollingCostmap::decay(double now_sec) {
  const double hold = params_.blind_hold_sec;
  const int min_component = params_.min_component_cells;
  std::vector<uint8_t> stale(log_odds_.size(), 0);
  bool any = false;
  for (size_t p = 0; p < log_odds_.size(); ++p) {
    if (log_odds_[p] <= 0.0f) continue;
    if (now_sec - last_seen_[p] <= hold) continue;
    stale[p] = 255;
    any = true;
  }
  if (any && min_component > 1) {
    // 8 邻接连通域一次标完:面积小于 min_component_cells 的稀疏鬼影整块清掉
    // (旧实现是手写 DFS 逐格找连通域,这里用 OpenCV 的连通域统计,语义等价)。
    const cv::Mat stale_image(height_, width_, CV_8UC1, stale.data());
    cv::Mat labels;
    cv::Mat stats;
    cv::Mat centroids;
    const int components =
        cv::connectedComponentsWithStats(stale_image, labels, stats, centroids, 8, CV_32S);
    if (components > 1) {
      for (size_t p = 0; p < stale.size(); ++p) {
        if (stale[p] == 0) continue;
        const int label = labels.ptr<int>(static_cast<int>(p / static_cast<size_t>(width_)))
                              [p % static_cast<size_t>(width_)];
        if (label <= 0) continue;
        if (stats.at<int>(label, cv::CC_STAT_AREA) < min_component) log_odds_[p] = 0.0f;
      }
    }
  }
  for (size_t p = 0; p < log_odds_.size(); ++p) {
    if (now_sec - last_seen_[p] <= hold) continue;
    if (log_odds_[p] > 0.0f) {
      log_odds_[p] = std::max(0.0f, log_odds_[p] - occupied_decay_);
    } else if (log_odds_[p] < 0.0f) {
      log_odds_[p] = std::min(0.0f, log_odds_[p] + free_decay_);
    }
    if (log_odds_[p] == 0.0f) {
      last_seen_[p] = -std::numeric_limits<double>::max();
    }
  }
  occupied_cells_ = countOccupied();
  ++version_;
}

size_t RollingCostmap::countOccupied() const {
  size_t count = 0;
  for (size_t p = 0; p < log_odds_.size(); ++p) {
    if (log_odds_[p] >= occupied_threshold_) ++count;
  }
  return count;
}

void RollingCostmap::takeSnapshot(CostmapSnapshot* snapshot) const {
  snapshot->resolution = params_.resolution;
  snapshot->origin_x = origin_x_;
  snapshot->origin_y = origin_y_;
  snapshot->width = width_;
  snapshot->height = height_;
  snapshot->inflation_radius = params_.inflation_radius;
  snapshot->cells.resize(log_odds_.size());
  for (size_t p = 0; p < log_odds_.size(); ++p) {
    if (last_seen_[p] < -1e30) {
      snapshot->cells[p] = -1;
      continue;
    }
    const double probability = 1.0 / (1.0 + std::exp(-static_cast<double>(log_odds_[p])));
    const int value = static_cast<int>(std::lround(probability * 100.0));
    // The published binary grid uses 65 as well. Keep rounding from promoting a free cell.
    snapshot->cells[p] = static_cast<int8_t>(
        log_odds_[p] >= occupied_threshold_ ? std::max(65, value) : std::min(64, value));
  }
}

nav_msgs::msg::OccupancyGrid RollingCostmap::toMessage(const CostmapSnapshot& snapshot,
                                                      const std::string& frame_id,
                                                      const rclcpp::Time& stamp) {
  nav_msgs::msg::OccupancyGrid message;
  message.header.stamp = stamp;
  message.header.frame_id = frame_id;
  message.info.resolution = static_cast<float>(snapshot.resolution);
  message.info.width = static_cast<uint32_t>(snapshot.width);
  message.info.height = static_cast<uint32_t>(snapshot.height);
  message.info.origin.position.x = snapshot.origin_x;
  message.info.origin.position.y = snapshot.origin_y;
  message.info.origin.position.z = 0.0;
  message.info.origin.orientation.w = 1.0;
  message.data = snapshot.cells;
  // RViz LocalCostmap 用 "costmap" 配色显示:0 空闲 / 1..99 膨胀代价 / 100 致命。
  for (int8_t& value : message.data) {
    if (value < 0) continue;
    value = value >= 65 ? 100 : 0;
  }
  if (snapshot.inflation_radius > 0.0 && snapshot.resolution > 0.0 &&
      snapshot.width > 0 && snapshot.height > 0) {
    // 一次欧氏距离变换拿到“每格到最近致命格的距离”,替代对每个致命格做
    // (2r+1)^2 圆盘扫描;单次发布从 O(致命格数·r²) 降到 O(宽·高)。
    cv::Mat fatal_mask(snapshot.height, snapshot.width, CV_8UC1, cv::Scalar(255));
    for (int y = 0; y < snapshot.height; ++y) {
      uint8_t* mask_row = fatal_mask.ptr<uint8_t>(y);
      const size_t base = static_cast<size_t>(y) * static_cast<size_t>(snapshot.width);
      for (int x = 0; x < snapshot.width; ++x) {
        if (snapshot.cells[base + static_cast<size_t>(x)] >= 65) mask_row[x] = 0;
      }
    }
    cv::Mat distance;
    cv::distanceTransform(fatal_mask, distance, cv::DIST_L2, cv::DIST_MASK_PRECISE);
    const double radius_m = snapshot.inflation_radius;
    const size_t stride = static_cast<size_t>(snapshot.width);
    for (int y = 0; y < snapshot.height; ++y) {
      const float* distance_row = distance.ptr<float>(y);
      int8_t* data_row = message.data.data() + static_cast<size_t>(y) * stride;
      for (int x = 0; x < snapshot.width; ++x) {
        if (data_row[x] < 0 || data_row[x] >= 100) continue;  // 未知格/致命格保持原值
        const double distance_m = static_cast<double>(distance_row[x]) * snapshot.resolution;
        if (distance_m > radius_m) continue;
        // 保留原 1..99 线性衰减语义:紧贴致命格 99,半径边缘 1。
        const double ratio = 1.0 - distance_m / radius_m;
        const int cost = static_cast<int>(std::lround(1.0 + 98.0 * ratio));
        data_row[x] = static_cast<int8_t>(std::max(1, std::min(99, cost)));
      }
    }
  }
  return message;
}

nav_msgs::msg::OccupancyGrid RollingCostmap::toObstacleMessage(const CostmapSnapshot& snapshot,
                                                              const std::string& frame_id,
                                                              const rclcpp::Time& stamp) {
  nav_msgs::msg::OccupancyGrid message;
  message.header.stamp = stamp;
  message.header.frame_id = frame_id;
  message.info.resolution = static_cast<float>(snapshot.resolution);
  message.info.width = static_cast<uint32_t>(snapshot.width);
  message.info.height = static_cast<uint32_t>(snapshot.height);
  message.info.origin.position.x = snapshot.origin_x;
  message.info.origin.position.y = snapshot.origin_y;
  message.info.origin.position.z = 0.0;
  message.info.origin.orientation.w = 1.0;
  message.data = snapshot.cells;
  // 给 ESDF / 碰撞查询用:只保留致命格,不做膨胀,避免规划器把膨胀层当实心障碍。
  for (int8_t& value : message.data) {
    if (value < 0) continue;
    value = value >= 65 ? 100 : 0;
  }
  return message;
}

}
