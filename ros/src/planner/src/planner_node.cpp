#include "geometry/cost_field.hpp"
#include "planner_core/distance_field.hpp"
#include "planner_core/footprint_checker.hpp"
#include "geometry/grid.hpp"
#include "geometry/path2d.hpp"
#include "planner_core/path_check.hpp"
#include "planner_core/smoother.hpp"
#include "planner_core/search.hpp"
#include "robot_model/msg/robot_profile.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/map_meta_data.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <limits>
#include <string>
#include <vector>

namespace planner {

namespace {

double polylineLength(const std::vector<Point2d>& points) {
  double total = 0.0;
  for (std::size_t i = 0; i + 1 < points.size(); ++i) {
    total += pointDistance(points[i], points[i + 1]);
  }
  return total;
}

}

class PlannerNode : public rclcpp::Node {
 public:
  PlannerNode() : rclcpp::Node("planner"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_) {
    loadParameters();

    rclcpp::QoS latched(1);
    latched.transient_local().reliable();

    path_pub_ = create_publisher<nav_msgs::msg::Path>(path_topic_, latched);
    raw_pub_ = create_publisher<nav_msgs::msg::Path>(path_topic_ + "/raw", latched);
    ready_pub_ = create_publisher<std_msgs::msg::Bool>("/planner/global_ready", latched);
    planning_status_pub_ = create_publisher<std_msgs::msg::String>(
        "/planner/global_status", latched);
    setPlanningStatus("idle");
    cost_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        cost_topic_, latched,
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) { costCallback(msg); });
    esdf_sub_ = create_subscription<sensor_msgs::msg::Image>(
        esdf_topic_, latched,
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { esdfCallback(msg); });
    meta_sub_ = create_subscription<nav_msgs::msg::MapMetaData>(
        esdf_meta_topic_, latched,
        [this](nav_msgs::msg::MapMetaData::ConstSharedPtr msg) { metaCallback(msg); });
    profile_sub_ = create_subscription<robot_model::msg::RobotProfile>(
        profile_topic_, latched,
        [this](robot_model::msg::RobotProfile::ConstSharedPtr msg) { profileCallback(msg); });
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        goal_topic_, 10,
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) { goalCallback(msg); });
    // One ordered command stream: one pose sets a goal, an empty path cancels it.
    web_command_sub_ = create_subscription<nav_msgs::msg::Path>(
        "/planner/web_command", 10, [this](nav_msgs::msg::Path::ConstSharedPtr command) {
          if (command->poses.empty()) {
            has_goal_ = false;
            setPlanningStatus("idle");
            clearPath();
          } else if (navigation_enabled_ && command->poses.size() == 1 &&
                     command->header.frame_id == world_frame_) {
            acceptGoal(command->poses.front());
          }
        });
    reached_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/planner/reached_goal", latched, [this](const geometry_msgs::msg::PoseStamped& goal) {
          if (has_goal_ && goal.header == last_goal_.header && goal.pose == last_goal_.pose) {
            has_goal_ = false;
            setPlanningStatus("goal_reached");
            clearPath();
          }
        });
    rclcpp::QoS mode_qos(1);
    mode_qos.transient_local().reliable();
    navigation_mode_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/nav_web/navigation_enabled", mode_qos,
        [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
          if (navigation_enabled_ == msg->data) return;
          navigation_enabled_ = msg->data;
          if (!navigation_enabled_) {
            has_goal_ = false;
            clearPath();
          }
          setPlanningStatus(navigation_enabled_ ? (has_goal_ ? "planning" : "idle") : "idle");
           RCLCPP_INFO(get_logger(), "planner navigation %s",
                      navigation_enabled_ ? "enabled" : "disabled");
        });
    local_plan_status_sub_ = create_subscription<std_msgs::msg::String>(
        "/planner/local_plan_status", latched,
        [this](std_msgs::msg::String::ConstSharedPtr msg) {
          if (!msg) return;
          const bool hold = msg->data.rfind("recovering_", 0) == 0 ||
            msg->data == "recovery_failed" || msg->data == "recovery_no_safe_motion";
          local_recovery_hold_ = hold;
        });
    replan_timer_ = create_wall_timer(
        std::chrono::seconds(1), [this]() {
          std_msgs::msg::Bool ready;
          ready.data = profile_ready_ && field_ready_ && !grid_.empty() && !field_.empty();
          ready_pub_->publish(ready);
          replan();
        });

    RCLCPP_INFO(get_logger(), "planner: cost=%s esdf=%s goal=%s path=%s world=%s robot=%s",
                cost_topic_.c_str(), esdf_topic_.c_str(), goal_topic_.c_str(),
                path_topic_.c_str(), world_frame_.c_str(), robot_frame_.c_str());
  }

 private:
  template <typename T>
  T param(const std::string& name, const T& default_value) {
    return declare_parameter<T>(name, default_value);
  }

  void loadParameters() {
    cost_topic_ = param<std::string>("topics.cost", cost_topic_);
    esdf_topic_ = param<std::string>("topics.esdf", esdf_topic_);
    esdf_meta_topic_ = param<std::string>("topics.esdf_meta", esdf_meta_topic_);
    profile_topic_ = param<std::string>("topics.robot_profile", profile_topic_);
    goal_topic_ = param<std::string>("topics.goal", goal_topic_);
    path_topic_ = param<std::string>("topics.path", path_topic_);
    world_frame_ = param<std::string>("frames.world", world_frame_);
    robot_frame_ = param<std::string>("frames.robot", robot_frame_);
    tf_timeout_ms_ = param<int>("frames.tf_timeout_ms", tf_timeout_ms_);

    options_.angle_search = param<bool>("search.angle_search", options_.angle_search);
    options_.cost_weight = param<double>("search.cost_weight", options_.cost_weight);
    options_.max_expansions = param<int>("search.max_expansions", options_.max_expansions);
    options_.sample_step = param<double>("search.sample_step", options_.sample_step);
    options_.time_budget_ms = param<double>("search.time_budget_ms", options_.time_budget_ms);
    options_.region_margin = param<double>("search.region_margin", options_.region_margin);
    options_.cache = makeSearchCache();
    options_.cost_at = [this](double x, double y) { return searchCostAt(x, y); };
    goal_tolerance_ = param<double>("search.goal_tolerance", goal_tolerance_);
    min_clearance_ = param<double>("collision.min_clearance", min_clearance_);
    inflation_radius_ = param<double>("collision.inflation_radius", inflation_radius_);
    inflation_radius_ = std::max(0.0, inflation_radius_);
    sample_step_ = param<double>("collision.sample_step", sample_step_);
    allow_unknown_ = param<bool>("collision.allow_unknown", allow_unknown_);
    options_.allow_unknown = allow_unknown_;
    min_goal_distance_ = param<double>("collision.min_goal_distance", min_goal_distance_);

    smoother_enabled_ = param<bool>("smoother.enabled", smoother_enabled_);
    smoother_params_.iterations = param<int>("smoother.iterations", smoother_params_.iterations);
    smoother_params_.tolerance = param<double>("smoother.tolerance", smoother_params_.tolerance);
    smoother_params_.w_data = param<double>("smoother.w_data", smoother_params_.w_data);
    smoother_params_.w_smooth = param<double>("smoother.w_smooth", smoother_params_.w_smooth);
    smoother_params_.w_obstacle = param<double>("smoother.w_obstacle", smoother_params_.w_obstacle);
    smoother_params_.alpha = param<double>("smoother.alpha", smoother_params_.alpha);
    smoother_params_.max_step = param<double>("smoother.max_step", smoother_params_.max_step);
    smoother_params_.min_clearance =
        param<double>("smoother.min_clearance", smoother_params_.min_clearance);
    smoother_params_.obstacle_margin =
        param<double>("smoother.obstacle_margin", smoother_params_.obstacle_margin);
    smoother_params_.time_budget_ms =
        param<double>("smoother.time_budget_ms", smoother_params_.time_budget_ms);
    smoother_params_.refinement = param<int>("smoother.refinement", smoother_params_.refinement);
    smooth_max_distance_ = param<double>("smoother.field_max_distance", smooth_max_distance_);
    smoother_max_deviation_ = param<double>("smoother.max_deviation", smoother_max_deviation_);
  }

  void profileCallback(robot_model::msg::RobotProfile::ConstSharedPtr msg) {
    robot_model::FootprintParams params;
    for (const auto& point : msg->footprint.points) params.points.push_back({point.x, point.y});
    const robot_model::Footprint footprint = robot_model::makeFootprint(params);
    checker_.configure(footprint, min_clearance_, sample_step_);
    // 内切/外接半径随轮廓变化,搜索代价场的致命区边界也随之变化。
    ++environment_version_;
    const bool was_ready = profile_ready_;
    profile_ready_ = checker_.valid();
    if (!was_ready) {
      RCLCPP_INFO(get_logger(), "planner: footprint %zu points inscribed=%.3f circumscribed=%.3f",
                  footprint.points.size(), checker_.inscribedRadius(),
                  checker_.circumscribedRadius());
    }
  }

  void costCallback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
    const auto width = static_cast<int64_t>(msg->info.width);
    const auto height = static_cast<int64_t>(msg->info.height);
    if (width <= 0 || height <= 0 || !(msg->info.resolution > 0.0f)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "planner: ignoring invalid costmap %ldx%ld res=%.3f",
                           static_cast<long>(width), static_cast<long>(height),
                           static_cast<double>(msg->info.resolution));
      return;
    }
    const size_t total = static_cast<size_t>(width) * static_cast<size_t>(height);
    if (msg->data.size() < total) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "planner: truncated costmap data (%zu < %zu), keeping previous grid",
                           msg->data.size(), total);
      return;
    }

    grid_.width = static_cast<int>(width);
    grid_.height = static_cast<int>(height);
    grid_.resolution = msg->info.resolution;
    grid_.origin_x = msg->info.origin.position.x;
    grid_.origin_y = msg->info.origin.position.y;
    grid_.cost.assign(total, 1.0f);
    grid_.blocked.assign(total, 0);
    grid_.unknown.assign(total, 0);
    for (size_t i = 0; i < total; ++i) {
      const int8_t value = msg->data[i];
      if (value < 0) {
        grid_.unknown[i] = 1;
        if (!allow_unknown_) grid_.blocked[i] = 1;
      } else if (value >= 65) {
        grid_.blocked[i] = 1;
      } else if (value > 0) {
        grid_.cost[i] = 1.0f + options_.cost_weight * static_cast<float>(value) / 100.0f;
      }
    }
    // 搜索窗口代价场依赖 occupancy(障碍/未知) 与 ESDF(膨胀代价),两者变化都失效缓存。
    ++environment_version_;
  }

  void metaCallback(nav_msgs::msg::MapMetaData::ConstSharedPtr msg) {
    if (msg->width == 0 || msg->height == 0 || !std::isfinite(msg->resolution) ||
        !(msg->resolution > 0.0f) || !std::isfinite(msg->origin.position.x) ||
        !std::isfinite(msg->origin.position.y)) return;
    pending_metas_.push_back(std::move(msg));
    if (pending_metas_.size() > 4) pending_metas_.pop_front();
    updateEsdf();
  }

  void esdfCallback(sensor_msgs::msg::Image::ConstSharedPtr msg) {
    const size_t total = static_cast<size_t>(msg->width) * msg->height;
    if (msg->header.frame_id != world_frame_ || msg->encoding != "32FC1" ||
        msg->is_bigendian || total == 0 || total > msg->data.size() / sizeof(float) ||
        msg->step != static_cast<size_t>(msg->width) * sizeof(float)) return;
    pending_images_.push_back(std::move(msg));
    if (pending_images_.size() > 4) pending_images_.pop_front();
    updateEsdf();
  }

  void updateEsdf() {
    for (auto image = pending_images_.rbegin(); image != pending_images_.rend(); ++image) {
      const auto& msg = **image;
      const auto meta = std::find_if(pending_metas_.rbegin(), pending_metas_.rend(),
          [&msg](const auto& candidate) {
            return candidate->map_load_time == msg.header.stamp &&
                   candidate->width == msg.width && candidate->height == msg.height;
          });
      if (meta == pending_metas_.rend()) continue;

      const auto& info = **meta;
      field_.width = static_cast<int>(info.width);
      field_.height = static_cast<int>(info.height);
      field_.resolution = info.resolution;
      field_.origin_x = info.origin.position.x;
      field_.origin_y = info.origin.position.y;
      field_.data.resize(static_cast<size_t>(info.width) * info.height);
      std::memcpy(field_.data.data(), msg.data.data(), field_.data.size() * sizeof(float));
      field_.max_distance = 0.0f;
      for (const float distance : field_.data) {
        field_.max_distance = std::max(field_.max_distance, distance);
      }
      pending_images_.erase(pending_images_.begin(), image.base());
      pending_metas_.erase(pending_metas_.begin(), meta.base());
      field_ready_ = true;
      refreshSmoothField();
      ++environment_version_;
      return;
    }
  }

  void refreshSmoothField() {
    if (field_.width <= 0 || field_.height <= 0 || field_.data.empty()) return;
    smooth_field_.update(field_.data, field_.width, field_.height, field_.resolution,
                         field_.origin_x, field_.origin_y, smooth_max_distance_);
  }

  void publishPath(const std::vector<Point2d>& points,
                   const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr& publisher,
                   const geometry_msgs::msg::PoseStamped* terminal_goal = nullptr) {
    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = world_frame_;
    path.poses.resize(points.size());
    for (size_t i = 0; i < points.size(); ++i) {
      path.poses[i].header = path.header;
      path.poses[i].pose.position.x = points[i].x;
      path.poses[i].pose.position.y = points[i].y;
      path.poses[i].pose.orientation.w = 1.0;
    }
    if (terminal_goal && !path.poses.empty()) path.poses.back() = *terminal_goal;
    publisher->publish(path);
  }

  void clearPath() {
    const std::vector<Point2d> empty;
    publishPath(empty, path_pub_);
    publishPath(empty, raw_pub_);
  }

  void goalCallback(geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
    if (navigation_enabled_) acceptGoal(*msg);
  }

  void acceptGoal(geometry_msgs::msg::PoseStamped goal) {
    const auto& q = goal.pose.orientation;
    const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if ((!goal.header.frame_id.empty() && goal.header.frame_id != world_frame_) ||
        !std::isfinite(goal.pose.position.x) || !std::isfinite(goal.pose.position.y) ||
        !std::isfinite(norm)) {
      RCLCPP_WARN(get_logger(), "planner: invalid goal pose or frame");
      has_goal_ = false;
      setPlanningStatus("invalid_goal");
      clearPath();
      return;
    }
    goal.header.frame_id = world_frame_;
    if (goal.header.stamp.sec == 0 && goal.header.stamp.nanosec == 0) goal.header.stamp = now();
    goal.pose.position.z = 0.0;
    if (norm > 0.0) {
      goal.pose.orientation.x /= norm;
      goal.pose.orientation.y /= norm;
      goal.pose.orientation.z /= norm;
      goal.pose.orientation.w /= norm;
    } else {
      goal.pose.orientation.w = 1.0;
    }
    last_goal_ = goal;
    has_goal_ = true;
    setPlanningStatus("planning");
    planGoal(true);
  }

  void setPlanningStatus(const std::string& status) {
    if (planning_status_ == status) return;
    planning_status_ = status;
    std_msgs::msg::String message;
    message.data = planning_status_;
    planning_status_pub_->publish(message);
  }

  void replan() {
    if (local_recovery_hold_) return;
    if (navigation_enabled_ && has_goal_) {
      planGoal(false);
    } else if (!has_goal_) {
      setPlanningStatus("idle");
    }
  }

  void planGoal(bool announce) {
    if (!navigation_enabled_) {
      setPlanningStatus("idle");
      return;
    }
    if (!profile_ready_) {
      setPlanningStatus("waiting_profile");
      RCLCPP_WARN(get_logger(), "planner: robot profile not received yet");
      if (announce) clearPath();
      return;
    }
    if (!field_ready_) {
      setPlanningStatus("waiting_esdf");
      RCLCPP_WARN(get_logger(), "planner: esdf not received yet");
      if (announce) clearPath();
      return;
    }
    if (grid_.empty()) {
      setPlanningStatus("waiting_map");
      RCLCPP_WARN(get_logger(), "planner: cost grid empty");
      if (announce) clearPath();
      return;
    }

    geometry_msgs::msg::TransformStamped robot;
    try {
      const auto timeout = tf2::durationFromSec(
          tf_timeout_ms_ > 0 ? static_cast<double>(tf_timeout_ms_) / 1000.0 : 0.0);
      robot = tf_buffer_.lookupTransform(world_frame_, robot_frame_, tf2::TimePointZero,
                                         timeout);
    } catch (const std::exception& exception) {
      setPlanningStatus("waiting_transform");
      RCLCPP_WARN(get_logger(), "planner: %s->%s failed: %s", world_frame_.c_str(),
                  robot_frame_.c_str(), exception.what());
      // TF 连续丢失时不要保留旧路径:控制器/局部规划器会继续执行过期数据。
      if (++tf_failures_ >= kMaxTfFailures || announce) {
        RCLCPP_WARN(get_logger(), "planner: %d consecutive TF failures, clearing path",
                    tf_failures_);
        clearPath();
      }
      return;
    }
    tf_failures_ = 0;

    Point2d start;
    start.x = robot.transform.translation.x;
    start.y = robot.transform.translation.y;
    tf2::Quaternion quaternion(robot.transform.rotation.x, robot.transform.rotation.y,
                               robot.transform.rotation.z, robot.transform.rotation.w);
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);

    const Point2d goal{last_goal_.pose.position.x, last_goal_.pose.position.y};
    int goal_x = 0;
    int goal_y = 0;
    const auto& q = last_goal_.pose.orientation;
    const double goal_yaw = tf2::getYaw(tf2::Quaternion(q.x, q.y, q.z, q.w));
    if (!grid_.worldToCell(goal.x, goal.y, &goal_x, &goal_y)) {
      setPlanningStatus("goal_outside_map");
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "planner: requested goal is outside the map");
      clearPath();
      return;
    }
    Point2d resolved_goal = goal;
    if (!snapGoalToFree(&resolved_goal, goal_yaw)) {
      setPlanningStatus("goal_blocked");
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "planner: no footprint-free goal pose within %.2f m",
                           goal_tolerance_);
      clearPath();
      return;
    }
    const double goal_adjustment = pointDistance(goal, resolved_goal);
    if (goal_adjustment > 1e-3) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "planner: requested goal is obstructed; using safe pose (%.2f %.2f), offset %.2f m",
          resolved_goal.x, resolved_goal.y, goal_adjustment);
    }
    geometry_msgs::msg::PoseStamped resolved_goal_pose = last_goal_;
    resolved_goal_pose.pose.position.x = resolved_goal.x;
    resolved_goal_pose.pose.position.y = resolved_goal.y;

    if (pointDistance(start, resolved_goal) <= min_goal_distance_) {
      const std::vector<Point2d> direct{start, resolved_goal};
      if (validatePath(direct, field_, checker_, sample_step_, nullptr)) {
        publishPath(direct, raw_pub_, &resolved_goal_pose);
        publishPath(direct, path_pub_, &resolved_goal_pose);
        setPlanningStatus("success");
        return;
      }
    }

    const auto begin = std::chrono::steady_clock::now();
    // 不再对整幅地图做二值膨胀:搜索时按窗口用 ESDF 生成代价场(见 searchCostAt)。
    options_.environment_version = environment_version_;

    if (!snapToFree(&start)) {
      setPlanningStatus("start_blocked");
      RCLCPP_WARN(
          get_logger(),
          "planner: start (%.2f %.2f) blocked or outside the map", start.x, start.y);
      clearPath();
      return;
    }
    const FreeFn is_free = [this](double x, double y, double heading) {
      return checker_.freeAt(field_, x, y, heading);
    };
    // Theta* searches cell centers; snapGoalToFree resolves the requested pose to a
    // footprint-safe cell within goal_tolerance_ before the search starts.
    Point2d search_goal = resolved_goal;

    // 第一次按内切半径搜索;若最终轮廓校验失败(nav2 Theta* 擦角/漏格或矩形足迹碰撞),
    // 再按外接半径搜索并额外膨胀 1 格,为方向未知的 Theta* 路径留出足够净空。
    SearchResult result;
    std::vector<Point2d> dense;
    PathCheckStats raw_check;
    bool validated = false;
    for (int attempt = 0; attempt < 2; ++attempt) {
      options_.dilate_lethal = attempt == 1;
      Point2d attempt_goal = attempt == 1 ? goal : search_goal;
      if (attempt == 1) {
        const Point2d previous_goal = attempt_goal;
        if (!snapGoalToFree(&attempt_goal, goal_yaw)) break;
        const double adjustment = pointDistance(previous_goal, attempt_goal);
        if (adjustment > 1e-3) {
          RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 2000,
              "planner: conservative search moved terminal pose to (%.2f %.2f), offset %.2f m",
              attempt_goal.x, attempt_goal.y, adjustment);
        }
      }
      result = plan(grid_, start, attempt_goal, options_, is_free);
      if (!result.success) {
        break;
      }
      // Theta* 只输出稀疏拐点(相邻点常有好几米),直接交给 smoothPath 会被 Laplacian 项
      // 抹成“捷径”(实测 10.58 m 的绕行被压成 8.89 m 的穿墙直线)。先按 sample_step 加密成
      // 密集折线,平滑器才有足够的约束点;平滑结果再逐段做轮廓校验,不通过就回退原始路径。
      dense.clear();
      resamplePath(result.path, sample_step_, &dense);
      if (dense.size() < 2) dense = result.path;
      if (pointDistance(dense.back(), attempt_goal) > 1e-6) dense.push_back(attempt_goal);
      if (validatePath(dense, field_, checker_, sample_step_, &raw_check)) {
        validated = true;
        resolved_goal = attempt_goal;
        break;
      }
      if (attempt == 0) {
        const std::size_t violations = raw_check.violations;
        const double worst = raw_check.min_clearance;
        std::vector<Point2d> repaired = dense;
        const bool repaired_path = repairPath(&repaired);
        repaired.back() = attempt_goal;
        if (repaired_path && validatePath(repaired, field_, checker_, sample_step_, &raw_check)) {
          dense = std::move(repaired);
          validated = true;
          resolved_goal = attempt_goal;
          RCLCPP_INFO(
              get_logger(),
              "planner: raw path repaired by ESDF gradient (%zu violations, worst %.2f m -> ok)",
              violations, worst);
          break;
        }
        RCLCPP_INFO(
            get_logger(),
            "planner: raw path fails footprint check (%zu/%zu samples, worst clearance %.2f m "
            "at (%.2f %.2f)); retry with circumscribed-radius cost and 1-cell dilation",
            raw_check.violations, raw_check.samples, raw_check.min_clearance,
            raw_check.worst.x, raw_check.worst.y);
      }
    }
    options_.dilate_lethal = false;
    const double elapsed_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();

    if (!result.success) {
      setPlanningStatus("no_path");
      RCLCPP_WARN(get_logger(), "planner: no path (expanded=%zu, %.1f ms, %s)", result.expanded,
                  elapsed_ms, result.timed_out ? "budget" : "exhausted");
      clearPath();
      return;
    }
    if (!validated) {
      setPlanningStatus("path_footprint_rejected");
      RCLCPP_WARN(get_logger(),
                  "planner: raw path fails footprint check (%zu/%zu samples, worst clearance "
                  "%.2f m at (%.2f %.2f)) even after lethal-band dilation, clearing path",
                  raw_check.violations, raw_check.samples, raw_check.min_clearance,
                  raw_check.worst.x, raw_check.worst.y);
      clearPath();
      return;
    }

    std::vector<Point2d> published = dense;
    resolved_goal_pose.pose.position.x = resolved_goal.x;
    resolved_goal_pose.pose.position.y = resolved_goal.y;
    SmootherStats stats;
    bool smoothed_kept = false;
    if (smoother_enabled_) {
      std::vector<Point2d> smoothed;
      smoothPath(dense, smooth_field_, smoother_params_, &smoothed, &stats);
      PathCheckStats smooth_check;
      const bool collision_ok =
          validatePath(smoothed, field_, checker_, sample_step_, &smooth_check);
      const bool deviation_ok =
          smoother_max_deviation_ <= 0.0 || stats.max_deviation <= smoother_max_deviation_;
      if (collision_ok && deviation_ok) {
        published = std::move(smoothed);
        smoothed_kept = true;
      } else {
        RCLCPP_WARN(get_logger(),
                    "planner: smoothed path rejected (deviation %.2f m, clearance %.2f m, "
                    "violations %zu/%zu) -> publish raw path",
                    stats.max_deviation, smooth_check.min_clearance, smooth_check.violations,
                    smooth_check.samples);
      }
    }
    publishPath(published, path_pub_, &resolved_goal_pose);
    publishPath(result.path, raw_pub_, &resolved_goal_pose);
    setPlanningStatus("success");

    if (announce) {
      RCLCPP_INFO(get_logger(),
                  "planner: %zu waypoints (%zu dense) expanded=%zu length=%.2f m (raw %.2f m) "
                  "start=(%.2f %.2f %.1f deg) %.1f ms",
                  published.size(), dense.size(), result.expanded, polylineLength(published),
                  result.cost, start.x, start.y, yaw * 180.0 / M_PI, elapsed_ms);
      RCLCPP_INFO(get_logger(),
                  "planner: smoothed=%s deviation=%.3f m clearance(vertex)=%.3f m "
                  "clearance(segment)=%.3f m iterations=%d%s",
                  smoothed_kept ? "yes" : "no", stats.max_deviation, stats.min_clearance,
                  stats.min_segment_clearance, stats.iterations,
                  stats.used_field ? "" : " (no esdf)");
    } else {
      RCLCPP_DEBUG(get_logger(), "planner: replanned %zu waypoints (%zu dense) %.1f ms",
                   published.size(), dense.size(), elapsed_ms);
    }
  }

  // ESDF 派生代价(与 search.cpp 的 nav2 costmap 映射一致):
  //   d < inscribed_radius          -> 254 致命
  //   inscribed..inflation_radius   -> 252..1 线性衰减(可通行但被罚)
  //   d >= inflation_radius         -> 0
  // 未知格 -> 255(allow_unknown 时)/254; 出图 -> 254; 无 ESDF 数据 -> -1(由 search 回退
  // 到 occupancy 代价)。门洞中心落在 1..252 区间,不再像旧二值膨胀那样被判死。
  // 用 ESDF 距离场梯度把不满足轮廓校验的路径点朝远离障碍的方向推开,再复验。
  // nav2 Theta* 的 losCheck 会擦着膨胀带走(实测最差余量 0.22~0.36 m,校验要求
  // 内切半径+min_clearance≈0.39 m),逐点推开 5~10 cm 即可通过,且不像“整图再膨胀
  // 一圈”那样把门洞/起点附近整体判死。
  bool repairPath(std::vector<Point2d>* path) const {
    if (field_.empty() || path->size() < 2 || !checker_.valid()) return false;
    const double sample = std::max(0.02, grid_.resolution);
    const double target = checker_.inscribedRadius() + 0.02;
    bool repaired = false;
    for (int iteration = 0; iteration < 60; ++iteration) {
      bool all_free = true;
      for (std::size_t i = 0; i < path->size(); ++i) {
        const Point2d& previous = path->at(i == 0 ? 0 : i - 1);
        const Point2d& next = path->at(i + 1 < path->size() ? i + 1 : i);
        const double tangent = std::atan2(next.y - previous.y, next.x - previous.x);
        Point2d& point = path->at(i);
        if (checker_.freeAt(field_, point.x, point.y, tangent)) continue;
        all_free = false;
        const double center = static_cast<double>(field_.at(point.x, point.y));
        const double gx = static_cast<double>(field_.at(point.x + sample, point.y)) -
                          static_cast<double>(field_.at(point.x - sample, point.y));
        const double gy = static_cast<double>(field_.at(point.x, point.y + sample)) -
                          static_cast<double>(field_.at(point.x, point.y - sample));
        const double norm = std::hypot(gx, gy);
        if (!(norm > 1e-9)) continue;
        const double step = std::clamp(target - center, 0.02, 0.10);
        point.x += step * gx / norm;
        point.y += step * gy / norm;
        repaired = true;
      }
      if (all_free) break;
    }
    return repaired;
  }

  int searchCostAt(double x, double y) const {
    if (grid_.empty()) return kNavCostLethal;
    int cx = 0;
    int cy = 0;
    if (!grid_.worldToCell(x, y, &cx, &cy)) return kNavCostLethal;
    if (grid_.blockedAt(cx, cy)) return kNavCostLethal;
    if (grid_.unknownAt(cx, cy)) {
      return allow_unknown_ ? kNavCostUnknown : kNavCostLethal;
    }
    if (!checker_.valid() || field_.empty()) return -1;
    const double lethal_radius = options_.dilate_lethal ? checker_.circumscribedRadius()
                                                        : checker_.inscribedRadius();
    return costFromClearance(static_cast<double>(field_.at(x, y)), lethal_radius,
                             inflation_radius_);
  }

  bool goalCellFree(int cell_x, int cell_y, double yaw) const {
    if (!grid_.inside(cell_x, cell_y) || grid_.blockedAt(cell_x, cell_y)) return false;
    Point2d center;
    grid_.cellToWorld(cell_x, cell_y, &center.x, &center.y);
    return searchCostAt(center.x, center.y) != kNavCostLethal &&
           checker_.freeAt(field_, center.x, center.y, yaw);
  }

  bool snapGoalToFree(Point2d* point, double yaw) const {
    if (!point || grid_.empty() || !(grid_.resolution > 0.0)) return false;
    const Point2d requested = *point;
    int cx = 0;
    int cy = 0;
    if (!grid_.worldToCell(requested.x, requested.y, &cx, &cy)) return false;

    const int radius = std::max(0, static_cast<int>(std::ceil(goal_tolerance_ / grid_.resolution)));
    if (!grid_.blockedAt(cx, cy) &&
        searchCostAt(requested.x, requested.y) != kNavCostLethal &&
        checker_.freeAt(field_, requested.x, requested.y, yaw) && goalCellFree(cx, cy, yaw)) {
      return true;
    }
    for (int r = 0; r <= radius; ++r) {
      double best_distance = std::numeric_limits<double>::infinity();
      int best_x = -1;
      int best_y = -1;
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          if (std::max(std::abs(dx), std::abs(dy)) != r) continue;
          const int nx = cx + dx;
          const int ny = cy + dy;
          if (!grid_.inside(nx, ny) || !goalCellFree(nx, ny, yaw)) continue;
          Point2d candidate;
          grid_.cellToWorld(nx, ny, &candidate.x, &candidate.y);
          const double distance = pointDistance(requested, candidate);
          if (distance > goal_tolerance_ + 1e-9 || distance >= best_distance) continue;
          best_distance = distance;
          best_x = nx;
          best_y = ny;
        }
      }
      if (best_x >= 0) {
        grid_.cellToWorld(best_x, best_y, &point->x, &point->y);
        return true;
      }
    }
    return false;
  }

  bool snapToFree(Point2d* point) const {
    int cx = 0;
    int cy = 0;
    if (!grid_.worldToCell(point->x, point->y, &cx, &cy)) return false;
    Point2d center;
    grid_.cellToWorld(cx, cy, &center.x, &center.y);
    if (searchCostAt(center.x, center.y) != kNavCostLethal) {
      *point = center;
      return true;
    }
    const int radius = std::max(1, static_cast<int>(std::ceil(goal_tolerance_ / grid_.resolution)));
    for (int r = 1; r <= radius; ++r) {
      double best = 1e9;
      int best_x = -1;
      int best_y = -1;
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          if (std::max(std::abs(dx), std::abs(dy)) != r) continue;
          const int nx = cx + dx;
          const int ny = cy + dy;
          if (!grid_.inside(nx, ny)) continue;
          double world_x = 0.0;
          double world_y = 0.0;
          grid_.cellToWorld(nx, ny, &world_x, &world_y);
          if (searchCostAt(world_x, world_y) == kNavCostLethal) continue;
          const double distance = std::hypot(dx, dy);
          if (distance < best) {
            best = distance;
            best_x = nx;
            best_y = ny;
          }
        }
      }
      if (best_x >= 0) {
        grid_.cellToWorld(best_x, best_y, &point->x, &point->y);
        return true;
      }
    }
    return false;
  }

  std::string cost_topic_ = "/occupancy_map_2d/map";
  std::string esdf_topic_ = "/esdf/global/distance";
  std::string esdf_meta_topic_ = "/esdf/global/meta";
  std::string profile_topic_ = "/robot_profile";
  std::string goal_topic_ = "/goal_pose";
  geometry_msgs::msg::PoseStamped last_goal_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr web_command_sub_;
  bool has_goal_ = false;
  std::string path_topic_ = "/planner/path";
  std::string world_frame_ = "map";
  std::string robot_frame_ = "base_footprint";
  int tf_timeout_ms_ = 100;
  double min_clearance_ = 0.05;
  double inflation_radius_ = 0.40;
  double sample_step_ = 0.05;
  bool allow_unknown_ = true;
  double min_goal_distance_ = 0.20;
  double goal_tolerance_ = 0.50;

  bool smoother_enabled_ = true;
  double smooth_max_distance_ = 5.0;
  // 平滑结果只有在“逐段轮廓无碰 + 偏移不超过阈值”时才对外发布,否则回退原始路径。
  double smoother_max_deviation_ = 0.30;
  SmootherParams smoother_params_;
  DistanceField smooth_field_;

  GridMap grid_;
  EsdfField field_;
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> pending_images_;
  std::deque<nav_msgs::msg::MapMetaData::ConstSharedPtr> pending_metas_;
  FootprintChecker checker_;
  SearchOptions options_;
  // occupancy / ESDF / footprint 任一更新时自增,用于失效搜索窗口代价场缓存。
  uint64_t environment_version_ = 0;
  bool profile_ready_ = false;
  // Standalone ROS launches retain their original behavior; nav_web publishes false
  // immediately when its operator console starts in mapping mode.
  bool navigation_enabled_ = true;
  bool field_ready_ = false;
  // 连续 TF 失败次数:超过阈值后清空路径,避免控制器继续执行过期路径。
  int tf_failures_ = 0;
  static constexpr int kMaxTfFailures = 3;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr raw_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr planning_status_pub_;
  std::string planning_status_;
  bool local_recovery_hold_{false};
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr cost_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr esdf_sub_;
  rclcpp::Subscription<nav_msgs::msg::MapMetaData>::SharedPtr meta_sub_;
  rclcpp::Subscription<robot_model::msg::RobotProfile>::SharedPtr profile_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr reached_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr navigation_mode_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr local_plan_status_sub_;
  rclcpp::TimerBase::SharedPtr replan_timer_;
};

}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<planner::PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
