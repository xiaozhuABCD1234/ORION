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

#include "nav2_mppi_planner/local_planner_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_util/node_thread.hpp"
#include "tf2/time.h"
#include "tf2/utils.h"

#include "nav2_mppi_planner/esdf_layer.hpp"

namespace nav2_mppi_planner
{

namespace
{

using namespace std::chrono_literals;  // NOLINT

constexpr double kPi = 3.14159265358979323846;

double yawFromPose(const geometry_msgs::msg::Pose & pose)
{
  return tf2::getYaw(pose.orientation);
}

double distance2d(const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b)
{
  return std::hypot(a.position.x - b.position.x, a.position.y - b.position.y);
}

bool allFinite(const geometry_msgs::msg::Twist & twist)
{
  return std::isfinite(twist.linear.x) && std::isfinite(twist.linear.y) &&
         std::isfinite(twist.angular.z);
}

}  // namespace

LocalPlannerNav2::LocalPlannerNav2(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("local_planner_nav2", options)
{
  declareParameters();
  createInterfaces();
  RCLCPP_INFO(
    get_logger(),
    "local_planner_nav2: path=%s obstacle_mode=%s obstacle_input=%s "
    "cmd_vel=%s (publish=%s) trajectory=%s "
    "frames=%s->%s",
    path_topic_.c_str(), obstacle_mode_.c_str(),
    use_esdf_clearance_ ? esdf_topic_.c_str() : obstacle_grid_topic_.c_str(),
    cmd_vel_topic_.c_str(),
    publish_cmd_vel_ ? "true" : "false", trajectory_topic_.c_str(), world_frame_.c_str(),
    robot_frame_.c_str());
}

LocalPlannerNav2::~LocalPlannerNav2()
{
  timer_.reset();

  // Stop spinning the costmap node before tearing its lifecycle down.
  costmap_thread_.reset();
  esdf_layer_.reset();

  if (costmap_ros_) {
    try {
      if (costmap_ros_->get_current_state().id() ==
        lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
      {
        costmap_ros_->deactivate();  // joins the costmap update thread
      }
    } catch (...) {
    }
    try {
      if (costmap_ros_->get_current_state().id() !=
        lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED)
      {
        costmap_ros_->cleanup();
      }
    } catch (...) {
    }
  }
  costmap_ros_.reset();
}

void LocalPlannerNav2::declareParameters()
{
  world_frame_ = declare_parameter<std::string>("frames.world", "map");
  robot_frame_ = declare_parameter<std::string>("frames.robot", "base_footprint");

  path_topic_ = declare_parameter<std::string>("topics.path", "/planner/path");
  esdf_topic_ = declare_parameter<std::string>("topics.esdf", "/esdf/local/distance");
  esdf_meta_topic_ =
    declare_parameter<std::string>("topics.esdf_meta", "/esdf/local/meta");
  obstacle_grid_topic_ =
    declare_parameter<std::string>("topics.obstacle_grid", "/costmap_2d/obstacle_grid");
  rcl_interfaces::msg::ParameterDescriptor mode_descriptor;
  mode_descriptor.read_only = true;
  obstacle_mode_ = declare_parameter<std::string>(
    "obstacle_mode", "obstacle_grid", mode_descriptor);
  use_esdf_clearance_ = obstacle_mode_ == "esdf_clearance";
  if (!use_esdf_clearance_ && obstacle_mode_ != "obstacle_grid") {
    throw std::invalid_argument("obstacle_mode must be obstacle_grid or esdf_clearance");
  }
  odom_topic_ = declare_parameter<std::string>("topics.odom", "/odom");
  profile_topic_ =
    declare_parameter<std::string>("topics.robot_profile", "/robot_profile");
  cmd_vel_topic_ = declare_parameter<std::string>("topics.cmd_vel", "/cmd_vel");
  trajectory_topic_ = declare_parameter<std::string>(
    "topics.trajectory", "/planner/local_trajectory");
  marker_topic_ =
    declare_parameter<std::string>("topics.markers", "/planner/local_markers");

  controller_frequency_ = declare_parameter<double>("controller_frequency", 20.0);
  controller_frequency_ = std::clamp(controller_frequency_, 1.0, 200.0);

  const auto legacy_timeout = declare_parameter<double>("runtime.esdf_timeout", 0.5);
  obstacle_timeout_ = declare_parameter<double>("runtime.obstacle_timeout", legacy_timeout);
  if (!std::isfinite(obstacle_timeout_) || obstacle_timeout_ <= 0.0) {
    throw std::invalid_argument("runtime.obstacle_timeout must be finite and positive");
  }
  odom_timeout_ = declare_parameter<double>("runtime.odom_timeout", 0.5);
  goal_change_threshold_ =
    declare_parameter<double>("runtime.goal_change_threshold", 0.25);
  path_tail_length_ = declare_parameter<double>("runtime.path_tail_length", 8.0);
  path_backtrack_ = declare_parameter<int>("runtime.path_backtrack", 2);
  publish_markers_ = declare_parameter<bool>("runtime.publish_markers", true);
  publish_cmd_vel_ = declare_parameter<bool>("runtime.publish_cmd_vel", true);
  apply_footprint_ = declare_parameter<bool>("profile.apply_footprint", true);
  apply_speed_limits_ = declare_parameter<bool>("profile.apply_speed_limits", true);

  dwa_vx_max_ = std::clamp(declare_parameter<double>("dwa.vx_max", 1.0), 0.05, 1.0);
  dwa_vx_min_ = std::clamp(declare_parameter<double>("dwa.vx_min", 0.0), 0.0, dwa_vx_max_);
  dwa_wz_max_ = std::clamp(declare_parameter<double>("dwa.wz_max", 0.4), 0.05, 1.0);
  dwa_accel_x_ = std::clamp(declare_parameter<double>("dwa.accel_x", 0.5), 0.05, 3.0);
  dwa_accel_wz_ = std::clamp(declare_parameter<double>("dwa.accel_wz", 0.8), 0.05, 5.0);
  dwa_sim_time_ = std::clamp(declare_parameter<double>("dwa.sim_time", 2.0), 0.5, 4.0);
  dwa_sim_granularity_ = std::clamp(
    declare_parameter<double>("dwa.sim_granularity", 0.10), 0.02, 0.25);
  dwa_vx_samples_ = std::clamp(
    static_cast<int>(declare_parameter<int>("dwa.vx_samples", 7)), 2, 21);
  dwa_wz_samples_ = std::clamp(
    static_cast<int>(declare_parameter<int>("dwa.wz_samples", 15)), 3, 31);
  if (dwa_wz_samples_ % 2 == 0) ++dwa_wz_samples_;
  dwa_path_weight_ = std::clamp(declare_parameter<double>("dwa.path_weight", 4.0), 0.0, 100.0);
  dwa_goal_weight_ = std::clamp(declare_parameter<double>("dwa.goal_weight", 1.0), 0.0, 100.0);
  dwa_progress_weight_ = std::clamp(
    declare_parameter<double>("dwa.progress_weight", 3.0), 0.0, 100.0);
  dwa_heading_weight_ = std::clamp(
    declare_parameter<double>("dwa.heading_weight", 0.8), 0.0, 100.0);
  dwa_obstacle_weight_ = std::clamp(
    declare_parameter<double>("dwa.obstacle_weight", 4.0), 0.0, 100.0);
  dwa_speed_weight_ = std::clamp(declare_parameter<double>("dwa.speed_weight", 0.7), 0.0, 10.0);
  dwa_turn_weight_ = std::clamp(declare_parameter<double>("dwa.turn_weight", 0.15), 0.0, 10.0);

  recovery_enabled_ = declare_parameter<bool>("recovery.enabled", false);
  retry_stalled_tracking_ = declare_parameter<bool>("recovery.retry_stalled_tracking", false);
  tracking_stall_timeout_ = std::clamp(
    declare_parameter<double>("recovery.stall_timeout", 3.0), 1.0, 30.0);
  recovery_collision_check_enabled_ = declare_parameter<bool>(
    "recovery.collision_check_enabled", true);
  recovery_trigger_delay_ = std::clamp(
    declare_parameter<double>("recovery.trigger_delay", 2.0), 0.5, 30.0);
  recovery_reverse_distance_ = std::clamp(
    declare_parameter<double>("recovery.reverse_distance", 0.15), 0.05, 0.30);
  recovery_reverse_speed_ = std::clamp(
    declare_parameter<double>("recovery.reverse_speed", 0.08), 0.02, 0.15);
  recovery_turn_angle_ = std::clamp(
    declare_parameter<double>("recovery.turn_angle", 0.26), 0.05, 0.50);
  recovery_turn_speed_ = std::clamp(
    declare_parameter<double>("recovery.turn_speed", 0.20), 0.05, 0.40);
  recovery_collision_step_ = std::clamp(
    declare_parameter<double>("recovery.collision_step", 0.025), 0.01, 0.05);
  recovery_replan_wait_ = std::clamp(
    declare_parameter<double>("recovery.replan_wait", 1.5), 0.5, 5.0);
  recovery_max_attempts_ = std::clamp(
    static_cast<int>(declare_parameter<int>("recovery.max_attempts", 2)), 1, 3);
  recovery_global_status_topic_ = declare_parameter<std::string>(
    "recovery.global_status_topic", "/planner/global_status");
  recovery_navigation_enabled_topic_ = declare_parameter<std::string>(
    "recovery.navigation_enabled_topic", "/nav_web/navigation_enabled");
  recovery_chassis_enabled_topic_ = declare_parameter<std::string>(
    "recovery.chassis_enabled_topic", "/m20/enabled");
  recovery_estop_active_topic_ = declare_parameter<std::string>(
    "recovery.estop_active_topic", "/m20/estop_active");

}

void LocalPlannerNav2::createInterfaces()
{
  if (publish_cmd_vel_) {
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(cmd_vel_topic_, 1);
  }
  trajectory_pub_ = create_publisher<robot_control::msg::LocalTrajectory>(
    trajectory_topic_, rclcpp::QoS(1));
  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    marker_topic_, rclcpp::QoS(1));

  // Latched upstream publishers (planner path, esdf image/meta, robot profile). A
  // transient_local subscriber is compatible with both latched and volatile publishers.
  const auto latched = rclcpp::QoS(1).transient_local().reliable();
  reached_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/planner/reached_goal", latched);
  status_pub_ = create_publisher<std_msgs::msg::String>("/planner/local_status", latched);
  plan_status_pub_ = create_publisher<std_msgs::msg::String>(
    "/planner/local_plan_status", latched);
  publishPlanStatus("waiting_global_path");

  path_sub_ = create_subscription<nav_msgs::msg::Path>(
    path_topic_, latched,
    [this](const nav_msgs::msg::Path::SharedPtr msg) {pathCallback(msg);});
  global_status_sub_ = create_subscription<std_msgs::msg::String>(
    recovery_global_status_topic_, latched,
    [this](const std_msgs::msg::String::SharedPtr msg) {globalStatusCallback(msg);});
  navigation_enabled_sub_ = create_subscription<std_msgs::msg::Bool>(
    recovery_navigation_enabled_topic_, latched,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {navigationEnabledCallback(msg);});
  chassis_enabled_sub_ = create_subscription<std_msgs::msg::Bool>(
    recovery_chassis_enabled_topic_, rclcpp::QoS(10).reliable(),
    [this](const std_msgs::msg::Bool::SharedPtr msg) {chassisEnabledCallback(msg);});
  estop_active_sub_ = create_subscription<std_msgs::msg::Bool>(
    recovery_estop_active_topic_, rclcpp::QoS(10).reliable(),
    [this](const std_msgs::msg::Bool::SharedPtr msg) {estopActiveCallback(msg);});
  if (use_esdf_clearance_) {
    esdf_image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      esdf_topic_, latched,
      [this](const sensor_msgs::msg::Image::SharedPtr msg) {esdfImageCallback(msg);});
    esdf_meta_sub_ = create_subscription<nav_msgs::msg::MapMetaData>(
      esdf_meta_topic_, latched,
      [this](const nav_msgs::msg::MapMetaData::SharedPtr msg) {esdfMetaCallback(msg);});
  } else {
    obstacle_grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      obstacle_grid_topic_, latched,
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
        obstacleGridCallback(std::move(msg));
      });
  }
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    odom_topic_, rclcpp::SensorDataQoS(),
    [this](const nav_msgs::msg::Odometry::SharedPtr msg) {odomCallback(msg);});
  profile_sub_ = create_subscription<robot_model::msg::RobotProfile>(
    profile_topic_, latched,
    [this](const robot_model::msg::RobotProfile::SharedPtr msg) {
      robotProfileCallback(msg);
    });
}

bool LocalPlannerNav2::initialize()
{
  if (costmap_ros_) {
    return ready_;
  }

  // nav2_controller's pattern: an embedded Costmap2DROS lifecycle node named
  // "<namespace>/local_costmap/local_costmap", configured and activated manually, spun on
  // its own NodeThread so its TF listener / layers / map update thread keep running while
  // this node handles the control loop.
  costmap_ros_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
    "local_costmap", std::string(get_namespace()), "local_costmap",
    get_parameter("use_sim_time").as_bool());

  const auto configure_state = costmap_ros_->configure();
  if (configure_state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
    setup_failed_ = true;
    RCLCPP_ERROR(
      get_logger(),
      "Failed to configure the embedded local_costmap; the planner will keep publishing "
      "zero velocity. Check the costmap parameters (costmap.yaml) and that the "
      "nav2_mppi_planner/EsdfLayer plugin is found by pluginlib.");
    startTimer();
    return false;
  }
  costmap_configured_ = true;
  costmap_thread_ = std::make_unique<nav2_util::NodeThread>(costmap_ros_);

  startTimer();
  return ready_;
}

void LocalPlannerNav2::startTimer()
{
  if (timer_) {
    return;
  }
  const double frequency = std::clamp(controller_frequency_, 1.0, 200.0);
  const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / frequency));
  timer_ = create_wall_timer(period, [this]() {timerCallback();});
  RCLCPP_INFO(
    get_logger(), "control loop started at %.1f Hz (period %.1f ms)", frequency,
    period.count() / 1e6);
}

bool LocalPlannerNav2::activateCostmapIfPossible()
{
  if (!costmap_ros_ || !costmap_configured_ || setup_failed_) {
    return false;
  }
  if (costmap_activated_) {
    return ready_;
  }

  const auto now_steady = std::chrono::steady_clock::now();
  if (now_steady - last_activation_attempt_ < std::chrono::seconds(1)) {
    return false;
  }
  last_activation_attempt_ = now_steady;

  if (!costmap_ros_->getTfBuffer()->canTransform(
      world_frame_, robot_frame_, tf2::TimePointZero))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "waiting for TF %s -> %s before activating local_costmap",
      world_frame_.c_str(), robot_frame_.c_str());
    return false;
  }

  RCLCPP_INFO(get_logger(), "activating embedded local_costmap");
  const auto activate_state = costmap_ros_->activate();
  if (activate_state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "local_costmap activation failed (state id %u); will retry",
      static_cast<unsigned int>(activate_state.id()));
    return false;
  }
  costmap_activated_ = true;
  return finishSetup();
}

bool LocalPlannerNav2::finishSetup()
{
  if (setup_failed_) {
    return false;
  }
  try {
    auto * plugins = costmap_ros_->getLayeredCostmap()->getPlugins();
    for (auto & plugin : *plugins) {
      auto layer = std::dynamic_pointer_cast<EsdfLayer>(plugin);
      if (layer) {
        esdf_layer_ = layer;
        break;
      }
    }
    if (!esdf_layer_) {
      RCLCPP_ERROR(
        get_logger(),
        "local_costmap does not contain a nav2_mppi_planner/EsdfLayer plugin. Refusing to "
        "drive (the local controller would only see an empty costmap). Check "
        "costmap.yaml: plugins: [esdf_layer, inflation_layer] and esdf_layer.plugin.");
      setup_failed_ = true;
      return false;
    }

    const std::string costmap_global_frame = costmap_ros_->getGlobalFrameID();
    if (costmap_global_frame != world_frame_) {
      RCLCPP_ERROR(
        get_logger(),
        "costmap global_frame '%s' differs from frames.world '%s'; controller paths are in the "
        "world frame and are not transformed internally. Refusing to drive.",
        costmap_global_frame.c_str(), world_frame_.c_str());
      setup_failed_ = true;
      return false;
    }
    if (apply_footprint_ && costmap_ros_->getUseRadius()) {
      RCLCPP_WARN(
        get_logger(),
        "local_costmap is configured with robot_radius, but footprint collision checking "
        "requires a polygon footprint. Waiting for "
        "/robot_profile or costmap.yaml footprint.");
    }

    goal_checker_ = std::make_unique<GoalChecker>();
    goal_checker_->initialize(shared_from_this(), "goal_checker", costmap_ros_);

    pushObstaclesToLayer();
    ready_ = true;
    RCLCPP_INFO(
      get_logger(),
      "DWA local controller ready: vx=[%.2f, %.2f] m/s, wz=+/-%.2f rad/s, "
      "horizon=%.2f s costmap=%.1fx%.1f m",
      dwa_vx_min_, dwa_vx_max_, dwa_wz_max_, dwa_sim_time_,
      costmap_ros_->getCostmap()->getSizeInMetersX(),
      costmap_ros_->getCostmap()->getSizeInMetersY());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "DWA local controller setup failed: %s", e.what());
    setup_failed_ = true;
    ready_ = false;
  }
  return ready_;
}

void LocalPlannerNav2::pathCallback(const nav_msgs::msg::Path::SharedPtr msg)
{
  if (!msg) {
    return;
  }
  raw_path_ = *msg;

  if (msg->poses.size() < 2) {
    if (has_path_) {
      RCLCPP_WARN(get_logger(), "global path cleared/too short; publishing zero velocity");
    }
    publishPlanStatus("waiting_global_path");
    has_path_ = false;
    has_goal_ = false;
    goal_reached_ = false;
    oriented_path_ = *msg;
    return;
  }

  if (!msg->header.frame_id.empty() && msg->header.frame_id != world_frame_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "ignoring global path in frame '%s' (expected '%s'); no TF transform is applied",
      msg->header.frame_id.c_str(), world_frame_.c_str());
    has_path_ = false;
    publishPlanStatus("invalid_global_path_frame");
    return;
  }

  oriented_path_ = *msg;
  fillPathYaws(oriented_path_);
  oriented_path_.poses.back() = msg->poses.back();
  has_path_ = true;

  const auto & goal = msg->poses.back();
  const bool identified_goal = goal.header.stamp != msg->header.stamp;
  const bool goal_changed = !has_goal_ ||
    (identified_goal && goal.header.stamp != last_goal_.header.stamp) ||
    distance2d(goal.pose, last_goal_.pose) > goal_change_threshold_ ||
    std::abs(shortestAngularDistance(yawFromPose(last_goal_.pose), yawFromPose(goal.pose))) > 1e-6;
  if (goal_changed) {
    resetRecovery();
    publishPlanStatus("evaluating");
    last_goal_ = goal;
    has_goal_ = true;
    goal_reached_ = false;
    if (goal_checker_) {
      goal_checker_->reset();
    }
    RCLCPP_INFO(get_logger(), "new goal (%.2f, %.2f)",
      goal.pose.position.x, goal.pose.position.y);
  }
}

void LocalPlannerNav2::esdfMetaCallback(const nav_msgs::msg::MapMetaData::SharedPtr msg)
{
  if (!msg) {
    return;
  }
  metas_.push_back(*msg);
  while (metas_.size() > 8) {
    metas_.pop_front();
  }
  tryMaterializeEsdf();
}

void LocalPlannerNav2::esdfImageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  if (!msg || msg->header.frame_id != world_frame_) {
    return;
  }
  if (msg->encoding != "32FC1") {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "unsupported ESDF encoding '%s' (expected 32FC1)",
      msg->encoding.c_str());
    return;
  }
  const std::size_t cells =
    static_cast<std::size_t>(msg->width) * static_cast<std::size_t>(msg->height);
  if (cells == 0 || msg->is_bigendian ||
    msg->step != static_cast<std::size_t>(msg->width) * sizeof(float) ||
    cells > msg->data.size() / sizeof(float))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "dropping malformed ESDF image (%ux%u, %zu bytes)",
      msg->width, msg->height, msg->data.size());
    return;
  }

  PendingEsdf pending;
  pending.stamp = msg->header.stamp;
  pending.width = msg->width;
  pending.height = msg->height;
  pending.distance.resize(cells);
  std::memcpy(pending.distance.data(), msg->data.data(), cells * sizeof(float));

  pending_esdf_.push_back(std::move(pending));
  while (pending_esdf_.size() > 4) {
    pending_esdf_.pop_front();
  }
  tryMaterializeEsdf();
}

void LocalPlannerNav2::obstacleGridCallback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
  const auto & info = msg->info;
  const auto cells = static_cast<std::size_t>(info.width) * info.height;
  if (msg->header.frame_id != world_frame_ || cells == 0 || msg->data.size() != cells ||
    !std::isfinite(info.resolution) || info.resolution <= 0.0 ||
    !std::isfinite(info.origin.position.x) || !std::isfinite(info.origin.position.y) ||
    info.origin.orientation.x != 0.0 || info.origin.orientation.y != 0.0 ||
    info.origin.orientation.z != 0.0 || std::abs(info.origin.orientation.w) != 1.0)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Ignoring invalid obstacle grid");
    return;
  }
  last_observation_stamp_ = msg->header.stamp;
  last_obstacle_rx_ = std::chrono::steady_clock::now();
  latest_obstacles_ = std::move(msg);
  pushObstaclesToLayer();
}

const nav_msgs::msg::MapMetaData * LocalPlannerNav2::matchMeta(
  const builtin_interfaces::msg::Time & stamp) const
{
  for (auto it = metas_.rbegin(); it != metas_.rend(); ++it) {
    if (it->map_load_time.sec == stamp.sec &&
      it->map_load_time.nanosec == stamp.nanosec)
    {
      return &(*it);
    }
  }
  return nullptr;
}

bool LocalPlannerNav2::tryMaterializeEsdf()
{
  if (pending_esdf_.empty() || metas_.empty()) {
    return false;
  }

  bool materialized = false;
  for (auto it = pending_esdf_.begin(); it != pending_esdf_.end();) {
    const nav_msgs::msg::MapMetaData * meta = matchMeta(it->stamp);
    if (meta == nullptr) {
      ++it;
      continue;
    }
    if (meta->width != it->width || meta->height != it->height ||
      !std::isfinite(meta->resolution) || !(meta->resolution > 0.0) ||
      !std::isfinite(meta->origin.position.x) || !std::isfinite(meta->origin.position.y))
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "ESDF image/meta mismatch (image %ux%u, meta %ux%u, resolution %.3f); dropping",
        it->width, it->height, meta->width, meta->height,
        static_cast<double>(meta->resolution));
      it = pending_esdf_.erase(it);
      continue;
    }

    EsdfGrid grid;
    grid.width = static_cast<int>(it->width);
    grid.height = static_cast<int>(it->height);
    grid.resolution = static_cast<double>(meta->resolution);
    grid.origin_x = meta->origin.position.x;
    grid.origin_y = meta->origin.position.y;
    grid.distance = std::move(it->distance);

    latest_esdf_ = std::make_shared<const EsdfGrid>(std::move(grid));
    last_observation_stamp_ = it->stamp;
    last_obstacle_rx_ = std::chrono::steady_clock::now();
    it = pending_esdf_.erase(it);
    materialized = true;
    break;  // only the newest usable frame matters
  }

  if (materialized) {
    pushObstaclesToLayer();
  }
  return materialized;
}

void LocalPlannerNav2::pushObstaclesToLayer()
{
  if (!esdf_layer_) {
    return;
  }
  if (latest_esdf_) {
    esdf_layer_->setEsdf(
      latest_esdf_, rclcpp::Time(last_observation_stamp_, get_clock()->get_clock_type()));
  } else if (latest_obstacles_) {
    esdf_layer_->setObstacleGrid(latest_obstacles_);
  }
}

void LocalPlannerNav2::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  if (!msg) {
    return;
  }
  last_odom_ = *msg;
  has_odom_ = true;
  last_odom_rx_ = std::chrono::steady_clock::now();
}

void LocalPlannerNav2::globalStatusCallback(const std_msgs::msg::String::SharedPtr msg)
{
  if (!msg) return;
  recovery_global_status_ = msg->data;
  const auto now = std::chrono::steady_clock::now();
  const bool failed = recovery_global_status_ == "no_path" ||
    recovery_global_status_ == "path_footprint_rejected";
  if (failed) {
    if (!recovery_failure_since_) recovery_failure_since_ = now;
  } else {
    recovery_failure_since_.reset();
  }

  if (recovery_global_status_ == "idle" || recovery_global_status_ == "goal_reached") {
    resetRecovery();
  }
}

void LocalPlannerNav2::navigationEnabledCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (!msg) return;
  recovery_navigation_enabled_ = msg->data;
  recovery_navigation_state_received_ = true;
  recovery_navigation_state_rx_ = std::chrono::steady_clock::now();
  if (!msg->data) resetRecovery();
}

void LocalPlannerNav2::chassisEnabledCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (!msg) return;
  recovery_chassis_enabled_ = msg->data;
  recovery_chassis_state_received_ = true;
  recovery_chassis_state_rx_ = std::chrono::steady_clock::now();
}

void LocalPlannerNav2::estopActiveCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (!msg) return;
  recovery_estop_active_ = msg->data;
  recovery_estop_state_received_ = true;
  recovery_estop_state_rx_ = std::chrono::steady_clock::now();
}

bool LocalPlannerNav2::recoveryInputsReady() const
{
  const auto now = std::chrono::steady_clock::now();
  constexpr auto max_status_age = 500ms;
  return recovery_navigation_state_received_ &&
         recovery_navigation_enabled_ && recovery_chassis_state_received_ &&
         recovery_chassis_enabled_ && recovery_estop_state_received_ &&
         !recovery_estop_active_ &&
         now - recovery_chassis_state_rx_ <= max_status_age &&
         now - recovery_estop_state_rx_ <= max_status_age;
}

bool LocalPlannerNav2::recoveryTrajectorySafe(
  const geometry_msgs::msg::PoseStamped & start, const double reverse_distance,
  const int turn_sign, double * score) const
{
  if (!std::isfinite(reverse_distance) || reverse_distance < 0.0 ||
      (turn_sign < -1 || turn_sign > 1))
  {
    return false;
  }
  if (!recovery_collision_check_enabled_) {
    if (score) *score = 0.0;
    return true;
  }
  if (!costmap_ros_) return false;
  auto * costmap = costmap_ros_->getCostmap();
  if (!costmap || !(costmap->getResolution() > 0.0)) return false;

  const auto footprint = costmap_ros_->getRobotFootprint();
  if (footprint.size() < 3) return false;
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(costmap);
  const double yaw = yawFromPose(start.pose);
  if (!std::isfinite(yaw)) return false;

  double total_cost = 0.0;
  size_t samples = 0;
  const auto safe_pose = [&](const double x, const double y, const double heading) {
      const double cost = checker.footprintCostAtPose(x, y, heading, footprint);
      if (!std::isfinite(cost) || cost < 0.0 ||
          cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
      {
        return false;
      }
      total_cost += cost;
      ++samples;
      return true;
    };

  if (reverse_distance > 1e-4) {
    const double step = std::min(recovery_collision_step_, costmap->getResolution() * 0.5);
    const int count = std::max(1, static_cast<int>(std::ceil(reverse_distance / step)));
    for (int i = 0; i <= count; ++i) {
      const double distance = reverse_distance * static_cast<double>(i) / count;
      const double x = start.pose.position.x - distance * std::cos(yaw);
      const double y = start.pose.position.y - distance * std::sin(yaw);
      if (!safe_pose(x, y, yaw)) return false;
    }
  } else if (!safe_pose(start.pose.position.x, start.pose.position.y, yaw)) {
    return false;
  }

  if (turn_sign != 0) {
    const double end_x = start.pose.position.x - reverse_distance * std::cos(yaw);
    const double end_y = start.pose.position.y - reverse_distance * std::sin(yaw);
    const double angular_step = 0.04;
    const int count = std::max(1, static_cast<int>(std::ceil(recovery_turn_angle_ / angular_step)));
    for (int i = 1; i <= count; ++i) {
      const double angle = yaw + static_cast<double>(turn_sign) * recovery_turn_angle_ *
        static_cast<double>(i) / count;
      if (!safe_pose(end_x, end_y, angle)) return false;
    }
  }

  if (score) *score = samples > 0 ? total_cost / static_cast<double>(samples) : 0.0;
  return samples > 0;
}

bool LocalPlannerNav2::tryStartRecovery(
  const geometry_msgs::msg::PoseStamped & robot_pose, const bool tracking_stall)
{
  if (!recovery_enabled_ || recovery_stage_ != RecoveryStage::kIdle ||
      recovery_exhausted_ || !recoveryInputsReady())
  {
    return false;
  }

  const auto now = std::chrono::steady_clock::now();
  if (now < recovery_retry_after_) return false;
  const bool global_failure = recovery_failure_since_ &&
    now - *recovery_failure_since_ >= std::chrono::duration<double>(recovery_trigger_delay_);
  const bool local_failure = local_failure_since_ &&
    now - *local_failure_since_ >= std::chrono::duration<double>(recovery_trigger_delay_);
  if (!tracking_stall && !global_failure && !local_failure) return false;

  if (recovery_attempts_ >= recovery_max_attempts_) {
    recovery_exhausted_ = true;
    publishPlanStatus("recovery_failed");
    publishZero("recovery attempt limit reached");
    RCLCPP_WARN(get_logger(), "recovery stopped after %d attempts", recovery_attempts_);
    return false;
  }

  auto * costmap = costmap_ros_ ? costmap_ros_->getCostmap() : nullptr;
  if (!costmap) return false;
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));

  struct Candidate
  {
    double reverse_distance;
    int turn_sign;
    double score;
  };
  const std::vector<std::pair<double, int>> candidates{
    {recovery_reverse_distance_, 1}, {recovery_reverse_distance_, -1},
    {recovery_reverse_distance_, 0}, {0.0, 1}, {0.0, -1}};
  std::optional<Candidate> best;
  for (const auto & candidate : candidates) {
    double score = 0.0;
    if (!recoveryTrajectorySafe(robot_pose, candidate.first, candidate.second, &score)) continue;
    if (!best || score < best->score) {
      best = Candidate{candidate.first, candidate.second, score};
    }
  }

  if (!best) {
    recovery_exhausted_ = true;
    publishPlanStatus("recovery_no_safe_motion");
    publishZero("no collision-free recovery maneuver");
    RCLCPP_WARN(get_logger(), "recovery blocked: no collision-free reverse/turn maneuver");
    return false;
  }

  ++recovery_attempts_;
  recovery_turn_sign_ = best->turn_sign;
  recovery_selected_reverse_distance_ = best->reverse_distance;
  recovery_stage_start_pose_ = robot_pose;
  recovery_stage_start_ = now;
  if (recovery_selected_reverse_distance_ > 1e-4) {
    recovery_stage_ = RecoveryStage::kReverse;
    publishPlanStatus("recovering_reverse");
  } else {
    recovery_stage_ = RecoveryStage::kTurn;
    publishPlanStatus("recovering_turn");
  }
  RCLCPP_WARN(
    get_logger(), "starting recovery %d/%d: reverse %.2f m, turn sign %d, costmap collision check %s",
    recovery_attempts_, recovery_max_attempts_, recovery_selected_reverse_distance_,
    recovery_turn_sign_, recovery_collision_check_enabled_ ? "enabled" : "disabled");
  return true;
}

void LocalPlannerNav2::finishRecovery(
  const char * status, const char * reason, const bool exhausted)
{
  recovery_stage_ = RecoveryStage::kIdle;
  recovery_stage_start_.reset();
  recovery_retry_after_ = std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(recovery_replan_wait_));
  if (exhausted) recovery_exhausted_ = true;
  publishPlanStatus(status);
  publishZero(reason);
  RCLCPP_WARN(get_logger(), "recovery stopped: %s", reason);
}

void LocalPlannerNav2::completeRecovery()
{
  recovery_stage_ = RecoveryStage::kIdle;
  recovery_stage_start_.reset();
  tracking_progress_pose_.reset();
  recovery_failure_since_.reset();
  local_failure_since_.reset();
  publishZero("self recovery complete; resume existing path");
  publishPlanStatus(has_path_ ? "tracking" : "waiting_global_path");
  RCLCPP_INFO(get_logger(), "self recovery complete; keeping the existing global path");
}

void LocalPlannerNav2::resetRecovery()
{
  tracking_progress_pose_.reset();
  recovery_stage_ = RecoveryStage::kIdle;
  recovery_stage_start_.reset();
  recovery_failure_since_.reset();
  local_failure_since_.reset();
  recovery_retry_after_ = std::chrono::steady_clock::time_point{};
  recovery_attempts_ = 0;
  recovery_exhausted_ = false;
}

void LocalPlannerNav2::recoveryTick(
  const geometry_msgs::msg::PoseStamped & robot_pose)
{
  if (recovery_stage_ == RecoveryStage::kIdle) return;
  if (!recoveryInputsReady()) {
    finishRecovery("recovery_aborted", "navigation/chassis/estop interlock not ready", true);
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  const double elapsed = recovery_stage_start_ ?
    std::chrono::duration<double>(now - *recovery_stage_start_).count() : 0.0;
  if (recovery_stage_ == RecoveryStage::kReverse) {
    const double traveled = distance2d(robot_pose.pose, recovery_stage_start_pose_.pose);
    if (traveled >= recovery_selected_reverse_distance_ - 0.015) {
      if (recovery_turn_sign_ == 0) {
        completeRecovery();
        return;
      } else {
        recovery_stage_ = RecoveryStage::kTurn;
        recovery_stage_start_pose_ = robot_pose;
      }
      recovery_stage_start_ = now;
      publishZero("recovery reverse segment complete");
      publishPlanStatus("recovering_turn");
      return;
    }
    const double timeout = recovery_selected_reverse_distance_ /
      std::max(0.02, recovery_reverse_speed_) + 2.0;
    if (elapsed > timeout) {
      finishRecovery("recovery_failed", "reverse maneuver made insufficient progress",
        recovery_attempts_ >= recovery_max_attempts_);
      return;
    }
    const double remaining = std::max(0.0, recovery_selected_reverse_distance_ - traveled);
    auto * costmap = costmap_ros_ ? costmap_ros_->getCostmap() : nullptr;
    if (!costmap) {
      finishRecovery("recovery_aborted", "local costmap unavailable", true);
      return;
    }
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
    if (recovery_collision_check_enabled_ &&
        !recoveryTrajectorySafe(robot_pose, remaining, recovery_turn_sign_, nullptr)) {
      finishRecovery("recovery_no_safe_motion", "updated costmap blocks recovery path",
        recovery_attempts_ >= recovery_max_attempts_);
      return;
    }
    const double ramp = std::clamp(elapsed / 0.4, 0.0, 1.0);
    const double speed = std::min(recovery_reverse_speed_, profile_max_linear_) * ramp;
    publishCommand(-speed, 0.0, 0.0);
    zero_published_ = false;
    publishPlanStatus("recovering_reverse");
    return;
  }

  if (recovery_stage_ == RecoveryStage::kTurn) {
    const double start_yaw = yawFromPose(recovery_stage_start_pose_.pose);
    const double current_yaw = yawFromPose(robot_pose.pose);
    const double turned = static_cast<double>(recovery_turn_sign_) *
      std::remainder(current_yaw - start_yaw, 2.0 * kPi);
    if (turned >= recovery_turn_angle_ - 0.02) {
      completeRecovery();
      return;
    }
    const double timeout = recovery_turn_angle_ / std::max(0.05, recovery_turn_speed_) + 2.0;
    if (elapsed > timeout || turned < -0.08) {
      finishRecovery("recovery_failed", "turn maneuver made insufficient progress",
        recovery_attempts_ >= recovery_max_attempts_);
      return;
    }
    auto * costmap = costmap_ros_ ? costmap_ros_->getCostmap() : nullptr;
    if (!costmap) {
      finishRecovery("recovery_aborted", "local costmap unavailable", true);
      return;
    }
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
    if (recovery_collision_check_enabled_ &&
        !recoveryTrajectorySafe(robot_pose, 0.0, recovery_turn_sign_, nullptr)) {
      finishRecovery("recovery_no_safe_motion", "updated costmap blocks recovery turn",
        recovery_attempts_ >= recovery_max_attempts_);
      return;
    }
    const double ramp = std::clamp(elapsed / 0.4, 0.0, 1.0);
    const double speed = std::min(recovery_turn_speed_, profile_max_angular_) * ramp;
    publishCommand(0.0, 0.0, static_cast<double>(recovery_turn_sign_) * speed);
    zero_published_ = false;
    publishPlanStatus("recovering_turn");
  }
}

void LocalPlannerNav2::robotProfileCallback(
  const robot_model::msg::RobotProfile::SharedPtr msg)
{
  if (!msg) {
    return;
  }

  if (apply_speed_limits_) {
    if (msg->max_linear_velocity > 0.0) {
      profile_max_linear_ = msg->max_linear_velocity;
    }
    if (msg->max_angular_velocity > 0.0) {
      profile_max_angular_ = msg->max_angular_velocity;
    }
  }

  if (!apply_footprint_ || !costmap_ros_ || !costmap_configured_) {
    return;
  }
  if (msg->footprint.points.size() < 3) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "robot_profile footprint has %zu points (< 3); keeping the costmap footprint",
      msg->footprint.points.size());
    return;
  }

  std::vector<geometry_msgs::msg::Point> footprint;
  footprint.reserve(msg->footprint.points.size());
  for (const auto & point : msg->footprint.points) {
    geometry_msgs::msg::Point converted;
    converted.x = point.x;
    converted.y = point.y;
    converted.z = 0.0;
    footprint.push_back(converted);
  }
  costmap_ros_->setRobotFootprint(footprint);
}

bool LocalPlannerNav2::lookupRobotPose(geometry_msgs::msg::PoseStamped * pose)
{
  if (!costmap_ros_) {
    return false;
  }
  geometry_msgs::msg::PoseStamped current;
  // Uses the costmap's TF buffer and transform_tolerance; the result is in the costmap
  // global frame, which finishSetup() has verified equals frames.world.
  if (!costmap_ros_->getRobotPose(current)) {
    return false;
  }
  const rclcpp::Time stamp(current.header.stamp, get_clock()->get_clock_type());
  if (stamp.nanoseconds() != 0 &&
    std::abs((now() - stamp).seconds()) > costmap_ros_->getTransformTolerance())
  {
    return false;
  }
  current.header.frame_id = world_frame_;
  current.header.stamp = now();
  *pose = current;
  return true;
}

void LocalPlannerNav2::updateRobotSpeed(geometry_msgs::msg::Twist * speed)
{
  geometry_msgs::msg::Twist current;
  if (has_odom_) {
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_odom_rx_).count();
    if (age <= odom_timeout_) {
      current = last_odom_.twist.twist;
    }
  }
  // DWA uses body-frame velocity feedback; no odometry or stale odometry means zero speed.
  current.linear.z = 0.0;
  current.angular.x = 0.0;
  current.angular.y = 0.0;
  if (!allFinite(current)) {
    current = geometry_msgs::msg::Twist{};
  }
  *speed = current;
}

bool LocalPlannerNav2::buildPlan(
  const geometry_msgs::msg::PoseStamped & robot_pose, nav_msgs::msg::Path * plan) const
{
  const auto & poses = oriented_path_.poses;
  if (poses.size() < 2) {
    return false;
  }

  std::vector<path_ops::Pose2d> path;
  path.reserve(poses.size());
  for (const auto & pose : poses) {
    path.push_back(
      {pose.pose.position.x, pose.pose.position.y, yawFromPose(pose.pose)});
  }
  const path_ops::Pose2d robot{
    robot_pose.pose.position.x, robot_pose.pose.position.y, yawFromPose(robot_pose.pose)};
  const std::size_t backtrack = static_cast<std::size_t>(std::max(0, path_backtrack_));
  const path_ops::PathWindow window =
    path_ops::selectWindow(path, robot, backtrack, path_tail_length_);
  if (window.end <= window.begin + 1) {
    return false;
  }

  plan->header = oriented_path_.header;
  plan->header.stamp = now();
  plan->poses.clear();
  plan->poses.reserve(window.end - window.begin);
  for (std::size_t i = window.begin; i < window.end; ++i) {
    plan->poses.push_back(poses[i]);
  }
  return plan->poses.size() >= 2;
}

bool LocalPlannerNav2::computeDwaCommand(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const geometry_msgs::msg::Twist & robot_speed, const nav_msgs::msg::Path & plan,
  const geometry_msgs::msg::Pose & goal, geometry_msgs::msg::TwistStamped * command,
  std::vector<TrajectoryPoint> * trajectory) const
{
  if (!command || !trajectory || plan.poses.size() < 2 || !costmap_ros_) return false;
  auto * costmap = costmap_ros_->getCostmap();
  if (!costmap || costmap_ros_->getRobotFootprint().size() < 3) return false;

  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> checker(costmap);
  const auto footprint = costmap_ros_->getRobotFootprint();
  const double sim_step = dwa_sim_granularity_;
  const int steps = std::max(1, static_cast<int>(std::ceil(dwa_sim_time_ / sim_step)));
  const double start_x = robot_pose.pose.position.x;
  const double start_y = robot_pose.pose.position.y;
  const double start_yaw = yawFromPose(robot_pose.pose);
  const double start_goal_distance = distance2d(robot_pose.pose, goal);
  const double current_v = std::clamp(robot_speed.linear.x, dwa_vx_min_, dwa_vx_max_);
  const double current_w = std::clamp(robot_speed.angular.z, -dwa_wz_max_, dwa_wz_max_);
  const double control_dt = 1.0 / std::max(1.0, controller_frequency_);
  const double min_v = std::max(dwa_vx_min_, current_v - dwa_accel_x_ * dwa_sim_time_);
  const double max_v = std::min(dwa_vx_max_, current_v + dwa_accel_x_ * dwa_sim_time_);
  const double min_w = std::max(-dwa_wz_max_, current_w - dwa_accel_wz_ * dwa_sim_time_);
  const double max_w = std::min(dwa_wz_max_, current_w + dwa_accel_wz_ * dwa_sim_time_);
  double best_score = std::numeric_limits<double>::infinity();
  bool found = false;

  for (int vi = 0; vi < dwa_vx_samples_; ++vi) {
    const double target_v = dwa_vx_samples_ == 1 ? min_v :
      min_v + (max_v - min_v) * static_cast<double>(vi) / (dwa_vx_samples_ - 1);
    for (int wi = 0; wi < dwa_wz_samples_; ++wi) {
      const double target_w = min_w + (max_w - min_w) *
        static_cast<double>(wi) / (dwa_wz_samples_ - 1);
      double x = start_x;
      double y = start_y;
      double yaw = start_yaw;
      double v = current_v;
      double w = current_w;
      double path_cost = 0.0;
      double heading_cost = 0.0;
      double obstacle_cost = 0.0;
      double first_v = 0.0;
      double first_w = 0.0;
      std::vector<TrajectoryPoint> candidate;
      candidate.reserve(static_cast<std::size_t>(steps + 1));
      candidate.push_back({x, y, yaw});
      bool safe = true;

      for (int step = 0; step < steps; ++step) {
        const double dt = std::min(sim_step, dwa_sim_time_ - step * sim_step);
        if (dt <= 0.0) break;
        v += std::clamp(target_v - v, -dwa_accel_x_ * dt, dwa_accel_x_ * dt);
        w += std::clamp(target_w - w, -dwa_accel_wz_ * dt, dwa_accel_wz_ * dt);
        if (std::abs(w) > 1e-4) {
          x += (v / w) * (std::sin(yaw + w * dt) - std::sin(yaw));
          y -= (v / w) * (std::cos(yaw + w * dt) - std::cos(yaw));
        } else {
          x += v * std::cos(yaw) * dt;
          y += v * std::sin(yaw) * dt;
        }
        yaw = normalizeAngle(yaw + w * dt);
        if (step == 0) {
          first_v = current_v + std::clamp(
            target_v - current_v, -dwa_accel_x_ * control_dt, dwa_accel_x_ * control_dt);
          first_w = current_w + std::clamp(
            target_w - current_w, -dwa_accel_wz_ * control_dt, dwa_accel_wz_ * control_dt);
        }

        const double footprint_cost = checker.footprintCostAtPose(x, y, yaw, footprint);
        if (!std::isfinite(footprint_cost) || footprint_cost < 0.0 ||
          footprint_cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
        {
          safe = false;
          break;
        }
        obstacle_cost += footprint_cost /
          static_cast<double>(nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);

        double nearest_distance = std::numeric_limits<double>::infinity();
        double path_heading = yaw;
        for (std::size_t pi = 0; pi < plan.poses.size(); ++pi) {
          const auto & pose = plan.poses[pi].pose;
          const double distance = std::hypot(x - pose.position.x, y - pose.position.y);
          if (distance < nearest_distance) {
            nearest_distance = distance;
            path_heading = yawFromPose(pose);
          }
        }
        path_cost += nearest_distance * nearest_distance;
        const double heading_error = shortestAngularDistance(yaw, path_heading);
        heading_cost += 1.0 - std::cos(heading_error);
        candidate.push_back({x, y, yaw});
      }
      if (!safe || candidate.size() < 2) continue;

      const double final_distance = std::hypot(x - goal.position.x, y - goal.position.y);
      const double terminal_yaw_error = shortestAngularDistance(yaw, yawFromPose(goal));
      const double count = static_cast<double>(candidate.size() - 1);
      const double score =
        dwa_path_weight_ * (path_cost / count) +
        dwa_goal_weight_ * final_distance +
        dwa_progress_weight_ * (final_distance - start_goal_distance) +
        dwa_heading_weight_ * (heading_cost / count) +
        dwa_obstacle_weight_ * (obstacle_cost / count) +
        0.20 * std::abs(terminal_yaw_error) -
        dwa_speed_weight_ * target_v + dwa_turn_weight_ * std::abs(target_w);
      if (score < best_score) {
        best_score = score;
        command->twist.linear.x = first_v;
        command->twist.linear.y = 0.0;
        command->twist.angular.z = first_w;
        *trajectory = std::move(candidate);
        found = true;
      }
    }
  }
  return found;
}

void LocalPlannerNav2::timerCallback()
{
  const auto abortRecoveryForSafety = [this](const char * reason) {
      tracking_progress_pose_.reset();
      if (recovery_stage_ != RecoveryStage::kIdle) {
        finishRecovery("recovery_aborted", reason, false);
      }
    };

  if (!ready_) {
    if (!setup_failed_ && activateCostmapIfPossible() && ready_) {
      // costmap just came up; fall through into the normal cycle
    } else {
      abortRecoveryForSafety("DWA controller or local costmap is not ready");
      publishPlanStatus(setup_failed_ ? "controller_setup_failed" : "waiting_local_costmap");
      publishStatus(setup_failed_ ? "DWA 初始化失败" : "等待定位和局部代价图启动");
      publishZero(setup_failed_ ? "DWA setup failed" : "waiting for costmap/TF");
      return;
    }
  }

  const double receive_age = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - last_obstacle_rx_).count();
  if (!latest_esdf_ && !latest_obstacles_) {
    abortRecoveryForSafety("local obstacle observations are missing");
    publishPlanStatus("waiting_obstacles");
    publishStatus("等待局部障碍数据");
    publishZero("no local obstacle observations received");
    return;
  }
  if (receive_age > obstacle_timeout_) {
    abortRecoveryForSafety("local obstacle messages timed out");
    publishPlanStatus("obstacle_receive_timeout");
    publishStatus("局部障碍数据接收超时");
    publishZero("local obstacle messages timed out");
    return;
  }
  if (!esdf_layer_->hasFreshData()) {
    abortRecoveryForSafety("local obstacle source stamp is stale");
    publishPlanStatus("obstacle_stamp_stale");
    publishStatus("局部障碍观测时间戳过期");
    publishZero("local obstacle source stamp is stale");
    return;
  }

  geometry_msgs::msg::PoseStamped robot_pose;
  if (!lookupRobotPose(&robot_pose)) {
    abortRecoveryForSafety("robot pose is unavailable");
    publishPlanStatus("waiting_robot_pose");
    publishStatus("等待有效的机器人位姿");
    publishZero("no map->base_footprint TF");
    return;
  }

  if (!costmap_ros_ || !costmap_ros_->isCurrent()) {
    abortRecoveryForSafety("local costmap is not current");
    publishPlanStatus("waiting_costmap_update");
    publishStatus("等待局部代价图更新");
    publishZero("costmap not current");
    return;
  }
  if (!has_odom_ || std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_odom_rx_).count() > odom_timeout_)
  {
    abortRecoveryForSafety("odometry is stale");
    publishPlanStatus("waiting_odometry");
    publishStatus("等待新鲜的里程计");
    publishZero("no fresh odometry");
    return;
  }
  publishStatus("ready");

  if (recovery_stage_ != RecoveryStage::kIdle) {
    recoveryTick(robot_pose);
    return;
  }

  if (!has_path_) {
    tracking_progress_pose_.reset();
    if (tryStartRecovery(robot_pose)) {
      recoveryTick(robot_pose);
      return;
    }
    if (!recovery_exhausted_) publishPlanStatus("waiting_global_path");
    publishZero("no global path");
    return;
  }

  geometry_msgs::msg::Twist robot_speed;
  updateRobotSpeed(&robot_speed);

  auto goal = oriented_path_.poses.back().pose;
  if (goal_reached_ || (goal_checker_ &&
    goal_checker_->isGoalReached(robot_pose.pose, goal, robot_speed)))
  {
    publishPlanStatus("goal_reached");
    if (!goal_reached_) {
      RCLCPP_INFO(
        get_logger(), "goal reached (xy %.2f m, yaw %.2f rad); publishing zero velocity",
        goal_checker_->xyTolerance(), goal_checker_->yawTolerance());
      publishZero("goal reached");
      reached_pub_->publish(oriented_path_.poses.back());
    } else {
      publishZero("goal reached");
    }
    goal_reached_ = true;
    return;
  }
  goal_reached_ = false;

  if (!costmap_ros_ || !goal_checker_) {
    publishPlanStatus("controller_unavailable");
    publishZero("local DWA controller unavailable");
    return;
  }

  const auto tracking_now = std::chrono::steady_clock::now();
  if (retry_stalled_tracking_ && recovery_exhausted_) {
    publishPlanStatus("recovery_failed");
    publishZero("self recovery attempts exhausted");
    return;
  }
  if (retry_stalled_tracking_ && !recoveryInputsReady()) {
    tracking_progress_pose_.reset();
  }

  nav_msgs::msg::Path plan;
  if (!buildPlan(robot_pose, &plan)) {
    publishPlanStatus("local_path_too_short");
    publishZero("no usable plan after pruning");
    return;
  }

  geometry_msgs::msg::TwistStamped command;
  std::vector<TrajectoryPoint> points;
  bool valid_command = false;
  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
  if (costmap) {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*(costmap->getMutex()));
    valid_command = computeDwaCommand(robot_pose, robot_speed, plan, goal, &command, &points);
  }
  if (!valid_command) {
    if (!local_failure_since_) local_failure_since_ = std::chrono::steady_clock::now();
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "DWA found no collision-free velocity rollout; publishing zero velocity");
    if (tryStartRecovery(robot_pose)) {
      recoveryTick(robot_pose);
      return;
    }
    if (!recovery_exhausted_) publishPlanStatus("no_collision_free_rollout");
    publishZero("all DWA rollouts collide");
    return;
  }

  local_failure_since_.reset();
  clampTwist(
    command.twist, profile_max_linear_, profile_max_linear_, profile_max_angular_);
  if (!allFinite(command.twist)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "DWA produced a non-finite command; zeroing");
    publishZero("non-finite command");
    return;
  }

  // While a target remains ahead, sustained turning without translation is also a stall.
  if (retry_stalled_tracking_ && recoveryInputsReady() &&
    distance2d(robot_pose.pose, goal) > 0.35)
  {
    const auto & twist = command.twist;
    if (!tracking_progress_pose_ ||
      distance2d(robot_pose.pose, tracking_progress_pose_->pose) >= 0.12)
    {
      tracking_progress_pose_ = robot_pose;
      tracking_progress_since_ = tracking_now;
    } else if (tracking_now - tracking_progress_since_ >=
      std::chrono::duration<double>(tracking_stall_timeout_))
    {
      tracking_progress_pose_.reset();
      if (tryStartRecovery(robot_pose, true)) {
        recoveryTick(robot_pose);
        return;
      }
      publishPlanStatus(recovery_exhausted_ ? "recovery_failed" : "recovery_no_safe_motion");
      publishZero("tracking stalled; no safe self recovery is available");
      return;
    }
  } else {
    tracking_progress_pose_.reset();
  }

  command.header.stamp = now();
  command.header.frame_id = robot_frame_;
  if (cmd_pub_) cmd_pub_->publish(command);
  zero_published_ = false;
  publishPlanStatus("tracking");

  std_msgs::msg::Header header;
  header.stamp = now();
  header.frame_id = world_frame_;
  publishTrajectory(makeLocalTrajectory(points, dwa_sim_granularity_, header));
  if (publish_markers_) {
    publishMarkers(points);
  }
}

void LocalPlannerNav2::publishCommand(const double vx, const double vy, const double wz)
{
  if (!cmd_pub_) {
    return;
  }
  cmd_pub_->publish(makeTwistStamped(vx, vy, wz, robot_frame_, now()));
}

void LocalPlannerNav2::publishTrajectory(
  const robot_control::msg::LocalTrajectory & trajectory)
{
  trajectory_pub_->publish(trajectory);
}

void LocalPlannerNav2::publishStatus(const char * status)
{
  const auto timestamp = std::chrono::steady_clock::now();
  if (last_status_ == status && timestamp - last_status_publish_ < 500ms) return;
  last_status_ = status;
  last_status_publish_ = timestamp;
  std_msgs::msg::String message;
  message.data = last_status_;
  status_pub_->publish(message);
}

void LocalPlannerNav2::publishPlanStatus(const char * status)
{
  if (last_plan_status_ == status) return;
  last_plan_status_ = status;
  std_msgs::msg::String message;
  message.data = last_plan_status_;
  plan_status_pub_->publish(message);
}

void LocalPlannerNav2::publishZero(const char * reason)
{
  if (!zero_published_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 3000, "%s -> publishing zero velocity", reason);
    zero_published_ = true;
    if (publish_markers_) {
      publishClearMarkers();
    }
  }
  publishCommand(0.0, 0.0, 0.0);

  std_msgs::msg::Header header;
  header.stamp = now();
  header.frame_id = world_frame_;
  publishTrajectory(makeLocalTrajectory({}, dwa_sim_granularity_, header));
}

void LocalPlannerNav2::publishClearMarkers()
{
  visualization_msgs::msg::MarkerArray markers;
  visualization_msgs::msg::Marker clear;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  markers.markers.push_back(clear);
  marker_pub_->publish(markers);
}

void LocalPlannerNav2::publishMarkers(const std::vector<TrajectoryPoint> & points)
{
  if (points.size() < 2) {
    publishClearMarkers();
    return;
  }

  visualization_msgs::msg::MarkerArray markers;
  visualization_msgs::msg::Marker clear;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  markers.markers.push_back(clear);

  visualization_msgs::msg::Marker line;
  line.header.stamp = now();
  line.header.frame_id = world_frame_;
  line.ns = "local_planner_nav2";
  line.id = 1;
  line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  line.action = visualization_msgs::msg::Marker::ADD;
  line.scale.x = 0.03;
  line.color.r = 0.20f;
  line.color.g = 0.95f;
  line.color.b = 0.35f;
  line.color.a = 0.95f;
  line.pose.orientation.w = 1.0;
  line.points.reserve(points.size());
  for (const auto & point : points) {
    geometry_msgs::msg::Point marker_point;
    marker_point.x = point.x;
    marker_point.y = point.y;
    marker_point.z = 0.05;
    line.points.push_back(marker_point);
  }
  markers.markers.push_back(line);

  visualization_msgs::msg::Marker goal_marker;
  goal_marker.header.stamp = now();
  goal_marker.header.frame_id = world_frame_;
  goal_marker.ns = "local_planner_nav2";
  goal_marker.id = 2;
  goal_marker.type = visualization_msgs::msg::Marker::SPHERE;
  goal_marker.action = visualization_msgs::msg::Marker::ADD;
  goal_marker.scale.x = 0.15;
  goal_marker.scale.y = 0.15;
  goal_marker.scale.z = 0.15;
  goal_marker.color.r = 0.95f;
  goal_marker.color.g = 0.75f;
  goal_marker.color.b = 0.10f;
  goal_marker.color.a = 0.90f;
  goal_marker.pose.orientation.w = 1.0;
  if (!oriented_path_.poses.empty()) {
    goal_marker.pose.position = oriented_path_.poses.back().pose.position;
  }
  markers.markers.push_back(goal_marker);

  marker_pub_->publish(markers);
}

}  // namespace nav2_mppi_planner
