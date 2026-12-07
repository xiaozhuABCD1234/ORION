// Copyright (c) 2026 ORION / nav2_mppi_planner authors.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef NAV2_MPPI_PLANNER__LOCAL_PLANNER_NODE_HPP_
#define NAV2_MPPI_PLANNER__LOCAL_PLANNER_NODE_HPP_

#include <chrono>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/map_meta_data.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "robot_control/msg/local_trajectory.hpp"
#include "robot_model/msg/robot_profile.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "mppi_core/esdf_costmap.hpp"
#include "nav2_mppi_planner/goal_checker.hpp"
#include "mppi_core/trajectory_utils.hpp"

namespace nav2_util
{
class NodeThread;
}  // namespace nav2_util

namespace nav2_mppi_planner
{

class EsdfLayer;

/**
 * @brief Differential-drive dynamic-window local planner.
 *
 * Pipeline per control cycle (default 20 Hz):
 *   global path (map) + map->base_footprint TF + fresh local obstacles
 *     -> prune path -> sampled forward/angular-velocity rollouts checked against the footprint
 *        costmap + InflationLayer built from the EsdfLayer
 *     -> geometry_msgs/TwistStamped on /cmd_vel
 *     -> robot_control/LocalTrajectory on /planner/local_trajectory
 *     -> visualization_msgs/MarkerArray on /planner/local_markers
 *
 * Any missing input (no path / no obstacle data / no TF / costmap stale / all rollouts colliding)
 * results in a zero TwistStamped plus an empty LocalTrajectory; the node never relies on
 * stale controls.
 *
 * The node owns an in-process nav2_costmap_2d::Costmap2DROS lifecycle node named
 * "<namespace>/local_costmap/local_costmap" which is configured, spun on its own thread and
 * activated manually (no lifecycle manager required).
 *
 * Threading: all of this node's subscriptions and the control timer are expected to run on
 * a single-threaded executor (see main.cpp); the costmap node has its own executor thread
 * and its own update thread, exactly like nav2_controller does.
 */
class LocalPlannerNav2 : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit LocalPlannerNav2(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~LocalPlannerNav2() override;

  /**
   * @brief Bring up the costmap node and local DWA controller.
   *
   * Must be called after the node is owned by a shared_ptr (it uses shared_from_this()).
   * Safe to call when TF is not up yet; the control timer retries activation later.
   */
  bool initialize();

  bool ready() const {return ready_;}
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmapRos() const {return costmap_ros_;}

private:
  void declareParameters();
  void createInterfaces();

  // subscriptions
  void pathCallback(const nav_msgs::msg::Path::SharedPtr msg);
  void esdfImageCallback(const sensor_msgs::msg::Image::SharedPtr msg);
  void esdfMetaCallback(const nav_msgs::msg::MapMetaData::SharedPtr msg);
  void obstacleGridCallback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void robotProfileCallback(const robot_model::msg::RobotProfile::SharedPtr msg);

  // control loop
  void startTimer();
  void timerCallback();
  bool ensureReady();
  bool activateCostmapIfPossible();
  bool finishSetup();
  bool lookupRobotPose(geometry_msgs::msg::PoseStamped * pose);
  void updateRobotSpeed(geometry_msgs::msg::Twist * speed);
  void globalStatusCallback(const std_msgs::msg::String::SharedPtr msg);
  void navigationEnabledCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void chassisEnabledCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void estopActiveCallback(const std_msgs::msg::Bool::SharedPtr msg);
  bool recoveryInputsReady() const;
  bool recoveryTrajectorySafe(
    const geometry_msgs::msg::PoseStamped & start, double reverse_distance,
    int turn_sign, double * score) const;
  bool tryStartRecovery(
    const geometry_msgs::msg::PoseStamped & robot_pose, bool tracking_stall = false);
  void recoveryTick(const geometry_msgs::msg::PoseStamped & robot_pose);
  void finishRecovery(const char * status, const char * reason, bool exhausted);
  void completeRecovery();
  void resetRecovery();
  bool buildPlan(
    const geometry_msgs::msg::PoseStamped & robot_pose, nav_msgs::msg::Path * plan) const;
  bool computeDwaCommand(
    const geometry_msgs::msg::PoseStamped & robot_pose,
    const geometry_msgs::msg::Twist & robot_speed, const nav_msgs::msg::Path & plan,
    const geometry_msgs::msg::Pose & goal, geometry_msgs::msg::TwistStamped * command,
    std::vector<TrajectoryPoint> * trajectory) const;

  // ESDF plumbing
  struct PendingEsdf
  {
    builtin_interfaces::msg::Time stamp;
    uint32_t width{0};
    uint32_t height{0};
    std::vector<float> distance;
  };
  const nav_msgs::msg::MapMetaData * matchMeta(const builtin_interfaces::msg::Time & stamp) const;
  bool tryMaterializeEsdf();
  void pushObstaclesToLayer();

  // output helpers
  void publishZero(const char * reason);
  void publishStatus(const char * status);
  void publishPlanStatus(const char * status);
  void publishCommand(double vx, double vy, double wz);
  void publishTrajectory(const robot_control::msg::LocalTrajectory & trajectory);
  void publishMarkers(const std::vector<TrajectoryPoint> & points);
  void publishClearMarkers();

  // params / state
  std::string world_frame_{"map"};
  std::string robot_frame_{"base_footprint"};
  std::string path_topic_{"/planner/path"};
  std::string esdf_topic_{"/esdf/local/distance"};
  std::string esdf_meta_topic_{"/esdf/local/meta"};
  std::string obstacle_grid_topic_{"/costmap_2d/obstacle_grid"};
  std::string obstacle_mode_;
  bool use_esdf_clearance_{false};
  std::string odom_topic_{"/odom"};
  std::string profile_topic_{"/robot_profile"};
  std::string cmd_vel_topic_{"/cmd_vel"};
  std::string trajectory_topic_{"/planner/local_trajectory"};
  std::string marker_topic_{"/planner/local_markers"};

  double controller_frequency_{20.0};
  double obstacle_timeout_{0.5};
  double odom_timeout_{0.5};
  double goal_change_threshold_{0.25};
  double path_tail_length_{8.0};
  int path_backtrack_{2};
  bool publish_markers_{true};
  bool publish_cmd_vel_{true};
  bool apply_footprint_{true};
  bool apply_speed_limits_{true};
  bool costmap_transform_tolerance_ok_{true};

  // costmap / local controller
  bool ready_{false};
  bool costmap_configured_{false};
  bool costmap_activated_{false};
  bool setup_failed_{false};
  std::chrono::steady_clock::time_point last_activation_attempt_{};
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::unique_ptr<nav2_util::NodeThread> costmap_thread_;
  std::shared_ptr<EsdfLayer> esdf_layer_;
  std::unique_ptr<GoalChecker> goal_checker_;
  double dwa_vx_max_{1.0};
  double dwa_vx_min_{0.0};
  double dwa_wz_max_{0.4};
  double dwa_accel_x_{0.5};
  double dwa_accel_wz_{0.8};
  double dwa_sim_time_{2.0};
  double dwa_sim_granularity_{0.10};
  double dwa_path_weight_{4.0};
  double dwa_goal_weight_{1.0};
  double dwa_progress_weight_{3.0};
  double dwa_heading_weight_{0.8};
  double dwa_obstacle_weight_{4.0};
  double dwa_speed_weight_{0.7};
  double dwa_turn_weight_{0.15};
  int dwa_vx_samples_{7};
  int dwa_wz_samples_{15};

  enum class RecoveryStage {kIdle, kReverse, kTurn};
  bool recovery_enabled_{false};
  bool retry_stalled_tracking_{false};
  double tracking_stall_timeout_{3.0};
  std::optional<geometry_msgs::msg::PoseStamped> tracking_progress_pose_;
  std::chrono::steady_clock::time_point tracking_progress_since_{};
  bool recovery_collision_check_enabled_{true};
  double recovery_trigger_delay_{2.0};
  double recovery_reverse_distance_{0.15};
  double recovery_reverse_speed_{0.08};
  double recovery_turn_angle_{0.26};
  double recovery_turn_speed_{0.20};
  double recovery_collision_step_{0.025};
  double recovery_replan_wait_{1.5};
  int recovery_max_attempts_{2};
  std::string recovery_global_status_topic_{"/planner/global_status"};
  std::string recovery_navigation_enabled_topic_{"/nav_web/navigation_enabled"};
  std::string recovery_chassis_enabled_topic_{"/m20/enabled"};
  std::string recovery_estop_active_topic_{"/m20/estop_active"};
  std::string recovery_global_status_{"unknown"};
  bool recovery_navigation_enabled_{false};
  bool recovery_chassis_enabled_{false};
  bool recovery_estop_active_{true};
  bool recovery_navigation_state_received_{false};
  bool recovery_chassis_state_received_{false};
  bool recovery_estop_state_received_{false};
  RecoveryStage recovery_stage_{RecoveryStage::kIdle};
  geometry_msgs::msg::PoseStamped recovery_stage_start_pose_;
  int recovery_turn_sign_{1};
  double recovery_selected_reverse_distance_{0.0};
  int recovery_attempts_{0};
  bool recovery_exhausted_{false};
  std::optional<std::chrono::steady_clock::time_point> recovery_failure_since_;
  std::optional<std::chrono::steady_clock::time_point> local_failure_since_;
  std::optional<std::chrono::steady_clock::time_point> recovery_stage_start_;
  std::chrono::steady_clock::time_point recovery_retry_after_{};
  std::chrono::steady_clock::time_point recovery_navigation_state_rx_{};
  std::chrono::steady_clock::time_point recovery_chassis_state_rx_{};
  std::chrono::steady_clock::time_point recovery_estop_state_rx_{};

  // path / goal
  bool has_path_{false};
  bool has_goal_{false};
  bool goal_reached_{false};
  nav_msgs::msg::Path raw_path_;
  nav_msgs::msg::Path oriented_path_;
  geometry_msgs::msg::PoseStamped last_goal_;

  // The message stamp tracks observations, while receive time detects transport loss.
  std::shared_ptr<const EsdfGrid> latest_esdf_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest_obstacles_;
  builtin_interfaces::msg::Time last_observation_stamp_;
  std::chrono::steady_clock::time_point last_obstacle_rx_{};
  std::deque<nav_msgs::msg::MapMetaData> metas_;
  std::deque<PendingEsdf> pending_esdf_;

  // odometry / profile
  bool has_odom_{false};
  nav_msgs::msg::Odometry last_odom_;
  std::chrono::steady_clock::time_point last_odom_rx_{};
  double profile_max_linear_{0.80};
  double profile_max_angular_{1.20};

  // output bookkeeping
  bool zero_published_{true};
  std::string last_status_;
  std::chrono::steady_clock::time_point last_status_publish_{};
  std::string last_plan_status_;

  // ROS interfaces
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<robot_control::msg::LocalTrajectory>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr reached_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr plan_status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr global_status_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr navigation_enabled_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr chassis_enabled_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_active_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr esdf_image_sub_;
  rclcpp::Subscription<nav_msgs::msg::MapMetaData>::SharedPtr esdf_meta_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr obstacle_grid_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<robot_model::msg::RobotProfile>::SharedPtr profile_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace nav2_mppi_planner

#endif  // NAV2_MPPI_PLANNER__LOCAL_PLANNER_NODE_HPP_
