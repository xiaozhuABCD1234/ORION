#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>

#include <cstdint>
#include <vector>

namespace costmap_2d {

using PointT = pcl::PointXYZI;
using PointCloudT = pcl::PointCloud<PointT>;

struct CostmapParams {
  double resolution = 0.05;
  double width = 10.0;
  double height = 10.0;
  double recenter_distance = 0.6;
  double max_range = 8.0;
  double clear_min_z = -0.30;
  double clear_max_z = 1.30;
  double obstacle_min_z = 0.05;
  double obstacle_max_z = 1.50;
  // 近距离单格点数门槛:室外草尖/落叶/飞虫在单个 0.05 m 格里往往只落 1 个点,
  // 不该和真障碍(墙面/灌木)一样触发占据。只对 obstacle_near_range 以内的格生效;
  // 远处点云本身稀疏,保持门槛 1。1 = 关闭该门槛(旧行为)。
  double obstacle_near_range = 3.5;
  int obstacle_min_points_near = 1;
  double occupied_log_odds = 0.85;
  double free_log_odds = -0.12;
  double min_log_odds = -3.0;
  double max_log_odds = 3.5;
  double free_ray_occupied_delta = 0.25;
  bool ground_relative = true;
  // 地面估计:ground_fit_band 是传感器下方用于拟合的最大高度差。
  // 拟合 z = a + bx*(x-x0) + by*(y-y0),
  // 这样地图系残留的俯仰/横滚和缓坡都不会让地面点漏进障碍高度带。
  double ground_radius = 4.0;
  double ground_fit_band = 0.60;
  double ground_max_slope = 0.30;
  double ground_smoothing = 0.3;
  double ground_max_step = 0.25;
  double blind_hold_sec = 2.0;
  double occupied_decay = 0.12;
  double free_decay = 0.02;
  int min_component_cells = 2;
  double raycast_dedupe_deg = 0.5;
  double inflation_radius = 0.50;
};

struct CostmapSnapshot {
  double resolution = 0.05;
  double origin_x = 0.0;
  double origin_y = 0.0;
  int width = 0;
  int height = 0;
  double inflation_radius = 0.0;
  std::vector<int8_t> cells;
};

class RollingCostmap {
 public:
  explicit RollingCostmap(const CostmapParams& params);

  void reset(double robot_x, double robot_y);

  void update(const PointCloudT& ground, const PointCloudT& nonground,
              const Eigen::Isometry3d& sensor_to_map, double now_sec);

  void decay(double now_sec);

  void takeSnapshot(CostmapSnapshot* snapshot) const;

  // 显示/规划用的代价图:0 / 膨胀代价 1..99 / 100 致命 / -1 未知。
  static nav_msgs::msg::OccupancyGrid toMessage(const CostmapSnapshot& snapshot,
                                                const std::string& frame_id,
                                                const rclcpp::Time& stamp);

  // ESDF 用的二值障碍图:只保留致命格,不做膨胀(-1 未知 / 0 空闲 / 100 致命)。
  static nav_msgs::msg::OccupancyGrid toObstacleMessage(const CostmapSnapshot& snapshot,
                                                        const std::string& frame_id,
                                                        const rclcpp::Time& stamp);

  bool needsRecenter(double robot_x, double robot_y) const;

  void recenter(double robot_x, double robot_y);

  size_t occupiedCells() const { return occupied_cells_; }

  bool hasGround() const { return ground_valid_; }

  // 地面平面 z = groundHeight(x, y);坐标原点在最近一次地面观测处。
  double groundHeight(double x, double y) const;

  double groundZ() const { return groundHeight(ground_x_, ground_y_); }

  uint64_t version() const { return version_; }

  double resolution() const { return params_.resolution; }

  int width() const { return width_; }

  int height() const { return height_; }

  double originX() const { return origin_x_; }

  double originY() const { return origin_y_; }

 private:
  void allocate(int width, int height, double origin_x, double origin_y);
  bool index(double x, double y, int* cell_x, int* cell_y) const;
  size_t position(int x, int y) const {
    return static_cast<size_t>(y) * static_cast<size_t>(width_) + static_cast<size_t>(x);
  }
  bool heightAboveGround(const Eigen::Vector3d& world, double* height) const;
  double heightAt(const Eigen::Vector3d& world) const;
  void addFree(int x, int y, double now_sec, bool ground_endpoint = false);
  void addOccupied(int x, int y, double now_sec);
  void castRay(int start_x, int start_y, int end_x, int end_y, double z_start, double z_end,
               double now_sec);
  void clearGround(const std::vector<Eigen::Vector3d>& ground, const Eigen::Vector3d& origin,
                   double now_sec);
  double obstacleHeight(const Eigen::Vector3d& world, int x, int y) const;
  void updateGroundLevel(const PointCloudT& ground, const Eigen::Isometry3d& sensor_to_map);
  // 本帧融合按三步走,顺序不能变:
  //   1) collectObstacleHits 统计每格落入障碍高度带的点数;
  //   2) selectObstacleCells 按点数门槛确定本帧的障碍格(frame_blocked_);
  //   3) 清障射线跑在 frame_blocked_ 之后,保证本帧已命中的格不会被穿透射线擦掉。
  void collectObstacleHits(const PointCloudT& nonground,
                           const Eigen::Isometry3d& sensor_to_map);
  void selectObstacleCells(const Eigen::Isometry3d& sensor_to_map);
  void markObstacles(const Eigen::Isometry3d& sensor_to_map, double now_sec);
  void resetFrameMasks();
  void clearFreeSpace(const PointCloudT& nonground, const Eigen::Isometry3d& sensor_to_map,
                      double now_sec);
  size_t countOccupied() const;

  CostmapParams params_;
  int width_ = 0;
  int height_ = 0;
  double origin_x_ = 0.0;
  double origin_y_ = 0.0;
  float occupied_threshold_ = 0.0f;
  float ray_block_odds_ = 3.15f;
  float free_ray_occupied_delta_ = 0.25f;
  float min_log_odds_ = -3.0f;
  float max_log_odds_ = 3.5f;
  float occupied_delta_ = 0.85f;
  float free_delta_ = 0.12f;
  float free_decay_ = 0.02f;
  float occupied_decay_ = 0.12f;
  double max_range2_ = 0.0;

  std::vector<float> log_odds_;
  // Keep absolute timestamps in double precision. Float spacing at Unix-epoch scale
  // is about 128 seconds, too coarse for blind_hold_sec.
  std::vector<double> last_seen_;
  // 逐帧重建的两张掩码(见 update()):
  //   frame_hits_ / frame_hit_height_ : 每格本帧命中障碍高度带的点数 / 首个命中点的离地高度
  //   frame_blocked_                  : 1 = 本帧命中的障碍格, 2 = 其 8 邻域中“当前仍占据”的格
  // 本帧命中的格不会被清空。占据邻格允许实测地面端点清障，穿透射线跳过它们。
  std::vector<uint16_t> frame_hits_;
  std::vector<float> frame_hit_height_;
  std::vector<uint8_t> frame_blocked_;
  std::vector<uint8_t> frame_cleared_;
  std::vector<float> frame_ground_z_;
  bool frame_observed_ = false;

  bool ground_valid_ = false;
  double ground_x_ = 0.0;
  double ground_y_ = 0.0;
  double ground_a_ = 0.0;
  double ground_gx_ = 0.0;
  double ground_gy_ = 0.0;
  double ground_smoothing_ = 0.3;
  double ground_max_slope_ = 0.30;
  double ground_fit_band_ = 0.60;
  float clear_min_z_ = -0.30f;
  float clear_max_z_ = 1.30f;
  float obstacle_min_z_ = 0.05f;
  float obstacle_max_z_ = 1.50f;
  double obstacle_near_range2_ = 0.0;
  int obstacle_min_points_near_ = 1;

  size_t occupied_cells_ = 0;
  uint64_t version_ = 0;
};

}
