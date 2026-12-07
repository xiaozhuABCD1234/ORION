#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/bool.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_control/chassis.hpp"
#include "robot_control/msg/local_trajectory.hpp"
#include "robot_control/path.hpp"
#include "robot_control/pure_pursuit.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace robot_control {

// 通用控制节点：只依赖标准消息与参数化底盘配置，不依赖本仓库的 esdf/robot_model。
class ControlNode : public rclcpp::Node {
 public:
  ControlNode() : Node("robot_control") {
    world_frame_ = declare_parameter<std::string>("frames.world", "map");
    robot_frame_ = declare_parameter<std::string>("frames.robot", "base_footprint");
    tf_timeout_ms_ = declare_parameter<int>("frames.tf_timeout_ms", 100);

    path_topic_ = declare_parameter<std::string>("topics.path", "/planner/path");
    trajectory_topic_ =
        declare_parameter<std::string>("topics.trajectory", "/planner/local_trajectory");
    cmd_topic_ = declare_parameter<std::string>("topics.cmd_vel", "/cmd_vel");
    ackermann_topic_ = declare_parameter<std::string>("topics.ackermann", "/ackermann_cmd");
    estop_topic_ = declare_parameter<std::string>("topics.estop", "/estop");
    teleop_topic_ = declare_parameter<std::string>("topics.teleop", "/teleop/cmd_vel");

    source_ = declare_parameter<std::string>("control.source", "trajectory");
    const auto nav_cmd_vel_topic = declare_parameter<std::string>("topics.nav_cmd_vel", "/cmd_vel_nav");
    // 局部轨迹失效时是否回退到全局路径。默认关闭:局部规划器已经判定不可行时继续
    // 盲跟全局路径会把车顶到障碍物上(实测顶墙),宁可停车等新轨迹。
    allow_path_fallback_ = declare_parameter<bool>("control.allow_path_fallback", false);
    resample_step_ = declare_parameter<double>("control.resample_step", 0.05);
    goal_tolerance_ = declare_parameter<double>("control.goal_tolerance", 0.20);
    period_ms_ = declare_parameter<int>("runtime.period_ms", 50);
    trajectory_timeout_ = declare_parameter<double>("runtime.trajectory_timeout", 0.50);
    publish_markers_ = declare_parameter<bool>("runtime.publish_markers", true);

    chassis_.type =
        chassisTypeFromString(declare_parameter<std::string>("chassis.type", "differential"));
    chassis_.wheelbase = declare_parameter<double>("chassis.wheelbase", 0.50);
    chassis_.track_width = declare_parameter<double>("chassis.track_width", 0.40);
    chassis_.max_steering = declare_parameter<double>("chassis.max_steering", 0.60);

    limits_.max_linear_velocity = declare_parameter<double>("limits.max_linear_velocity", 0.80);
    limits_.max_angular_velocity = declare_parameter<double>("limits.max_angular_velocity", 1.20);
    limits_.max_linear_acceleration =
        declare_parameter<double>("limits.max_linear_acceleration", 0.80);
    limits_.max_angular_acceleration =
        declare_parameter<double>("limits.max_angular_acceleration", 2.00);

    params_.desired_linear = declare_parameter<double>("pure_pursuit.desired_linear", 0.60);
    params_.lookahead_time = declare_parameter<double>("pure_pursuit.lookahead_time", 1.10);
    params_.min_lookahead = declare_parameter<double>("pure_pursuit.min_lookahead", 0.35);
    params_.max_lookahead = declare_parameter<double>("pure_pursuit.max_lookahead", 1.10);
    params_.min_radius = declare_parameter<double>("pure_pursuit.min_radius", 0.35);
    params_.approach_distance = declare_parameter<double>("pure_pursuit.approach_distance", 0.70);
    params_.min_approach_speed =
        declare_parameter<double>("pure_pursuit.min_approach_speed", 0.06);
    params_.rotate_angle = declare_parameter<double>("pure_pursuit.rotate_angle", 1.20);
    params_.rotate_angular = declare_parameter<double>("pure_pursuit.rotate_angular", 0.90);
    params_.goal_tolerance = goal_tolerance_;

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_topic_, 10);
    if (chassis_.type == ChassisType::kAckermann) {
      ackermann_pub_ =
          create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(ackermann_topic_, 10);
    }
    marker_pub_ =
        create_publisher<visualization_msgs::msg::MarkerArray>("~/markers", 1);

    path_sub_ = create_subscription<nav_msgs::msg::Path>(
        path_topic_, rclcpp::QoS(1).transient_local(),
        [this](const nav_msgs::msg::Path::SharedPtr msg) { pathCallback(msg); });
    trajectory_sub_ = create_subscription<robot_control::msg::LocalTrajectory>(
        trajectory_topic_, 1,
        [this](const robot_control::msg::LocalTrajectory::SharedPtr msg) {
          trajectoryCallback(msg);
        });
    if (source_ == "velocity") {
      velocity_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
          nav_cmd_vel_topic, 1, [this](const geometry_msgs::msg::TwistStamped& msg) {
            velocity_ready_ = msg.header.frame_id == robot_frame_ &&
                std::isfinite(msg.twist.linear.x) && std::isfinite(msg.twist.angular.z);
            velocity_command_ = {msg.twist.linear.x, msg.twist.angular.z};
            velocity_receipt_ = std::chrono::steady_clock::now();
          });
    }
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
        estop_topic_, rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          if (msg->data == estop_) return;
          estop_ = msg->data;
          velocity_ready_ = false;
          current_ = Command{};
          if (estop_) {
            publishStop(periodMs() / 1000.0, true);
            RCLCPP_WARN(get_logger(), "estop engaged: cmd_vel forced to zero");
          } else {
            RCLCPP_INFO(get_logger(), "estop released");
          }
        });
    rclcpp::QoS mode_qos(1);
    mode_qos.transient_local().reliable();
    navigation_mode_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/nav_web/navigation_enabled", mode_qos,
        [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
          if (navigation_enabled_ == msg->data) return;
          navigation_enabled_ = msg->data;
          path_ready_ = false;
          trajectory_ready_ = false;
          velocity_ready_ = false;
          teleop_ready_ = false;
          current_ = Command{};
          if (!navigation_enabled_) publishStop(periodMs() / 1000.0, true);
          RCLCPP_INFO(get_logger(), "robot_control navigation %s",
                      navigation_enabled_ ? "enabled" : "disabled");
        });
    teleop_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        teleop_topic_, 10,
        [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
          teleop_command_.linear = msg->linear.x;
          teleop_command_.angular = msg->angular.z;
          teleop_receipt_ = std::chrono::steady_clock::now();
          teleop_ready_ = true;
        });

    timer_ = create_wall_timer(std::chrono::milliseconds(std::max(5, period_ms_)),
                               [this]() { timerCallback(); });

    RCLCPP_INFO(get_logger(),
                "robot_control: chassis=%s path=%s trajectory=%s cmd_vel=%s source=%s",
                chassisTypeToString(chassis_.type).c_str(), path_topic_.c_str(),
                trajectory_topic_.c_str(), cmd_topic_.c_str(), source_.c_str());
  }

 private:
  void pathCallback(const nav_msgs::msg::Path::SharedPtr msg) {
    std::vector<Point> raw;
    raw.reserve(msg->poses.size());
    for (const auto& pose : msg->poses) {
      raw.push_back(Point{pose.pose.position.x, pose.pose.position.y});
    }
    std::vector<Point> resampled;
    resamplePath(raw, resample_step_, &resampled);
    if (resampled.size() < 2) {
      path_ready_ = false;
      trajectory_ready_ = false;
      return;
    }
    path_ = makePath(resampled);
    path_ready_ = true;
    finished_ = false;
  }

  void trajectoryCallback(const robot_control::msg::LocalTrajectory::SharedPtr msg) {
    std::vector<Point> points;
    std::vector<double> yaws;
    points.reserve(msg->poses.size());
    yaws.reserve(msg->poses.size());
    for (const auto& pose : msg->poses) {
      points.push_back(Point{pose.x, pose.y});
      yaws.push_back(pose.theta);
    }
    if (!path_ready_ || points.size() < 2) {
      trajectory_ready_ = false;
      return;
    }
    trajectory_ = makePath(points);
    trajectory_linear_ = msg->linear_velocity;
    trajectory_yaws_ = std::move(yaws);
    double span = 0.0;
    for (const auto& point : points) {
      span = std::max(span, std::hypot(point.x - points.front().x, point.y - points.front().y));
    }
    trajectory_span_ = span;
    const double yaw_delta = trajectory_yaws_.back() - trajectory_yaws_.front();
    trajectory_yaw_delta_ = std::atan2(std::sin(yaw_delta), std::cos(yaw_delta));
    // 局部轨迹重新出现前向位移,说明 MPPI 已脱离“原地转”状态,恢复正常的到点判定。
    if (span > 0.25) finished_ = false;
    trajectory_receipt_ = std::chrono::steady_clock::now();
    trajectory_ready_ = true;
  }

  bool lookupPose(Pose2D* pose) {
    try {
      const geometry_msgs::msg::TransformStamped transform = tf_buffer_->lookupTransform(
          world_frame_, robot_frame_, tf2::TimePointZero,
          tf2::durationFromSec(static_cast<double>(tf_timeout_ms_) / 1000.0));
      pose->x = transform.transform.translation.x;
      pose->y = transform.transform.translation.y;
      const auto& rotation = transform.transform.rotation;
      pose->yaw = std::atan2(2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
                             1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z));
      return true;
    } catch (const std::exception&) {
      return false;
    }
  }

  void publishCommand(const Command& command) {
    const ChassisOutput output = toChassis(command, chassis_);
    geometry_msgs::msg::Twist twist;
    twist.linear.x = output.linear;
    twist.linear.y = output.lateral;
    twist.angular.z = output.angular;
    cmd_pub_->publish(twist);

    if (chassis_.type == ChassisType::kAckermann && ackermann_pub_) {
      ackermann_msgs::msg::AckermannDriveStamped message;
      message.header.stamp = now();
      message.header.frame_id = world_frame_;
      message.drive.speed = output.linear;
      message.drive.steering_angle = output.steering;
      ackermann_pub_->publish(message);
    }
  }

  // immediate=true 用于急停:直接给零,不做减速斜坡;其余停车走限幅,和正常指令一致。
  void publishStop(double dt, bool immediate = false) {
    current_ = immediate ? Command{} : applyLimits(current_, Command{}, dt, limits_);
    publishCommand(current_);
  }

  void publishMarkers(const Point& carrot) {
    if (!publish_markers_) return;
    visualization_msgs::msg::MarkerArray array;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear);

    visualization_msgs::msg::Marker marker;
    marker.header.stamp = now();
    marker.header.frame_id = world_frame_;
    marker.ns = "robot_control";
    marker.id = 1;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = 0.12;
    marker.scale.y = 0.12;
    marker.scale.z = 0.12;
    marker.color.r = 0.98f;
    marker.color.g = 0.85f;
    marker.color.b = 0.15f;
    marker.color.a = 0.95f;
    marker.pose.position.x = carrot.x;
    marker.pose.position.y = carrot.y;
    marker.pose.orientation.w = 1.0;
    array.markers.push_back(marker);
    marker_pub_->publish(array);
  }

  double periodMs() const { return static_cast<double>(std::max(5, period_ms_)); }

  void timerCallback() {
    // 用实测周期而不是标称周期做加速度限幅:定时器抖动/回调阻塞时标称值会低估
    // 实际间隔,导致角速度/线速度一次跳变超过 limits.max_*_acceleration。
    const double nominal_dt = periodMs() / 1000.0;
    const auto tick_time = std::chrono::steady_clock::now();
    double dt = nominal_dt;
    if (has_last_tick_) {
      const double measured =
          std::chrono::duration<double>(tick_time - last_tick_).count();
      // 上限取 4 倍标称周期,避免长时间挂起后一次用超大 dt 放开限幅。
      dt = std::clamp(measured, 1e-3, 4.0 * nominal_dt);
    }
    last_tick_ = tick_time;
    has_last_tick_ = true;
    if (estop_) {
      publishStop(dt, true);
      return;
    }
    if (teleop_ready_) {
      const auto teleop_age = std::chrono::steady_clock::now() - teleop_receipt_;
      if (std::chrono::duration<double>(teleop_age).count() <= teleop_timeout_) {
        const Command applied = applyLimits(current_, teleop_command_, dt, limits_);
        publishCommand(applied);
        current_ = applied;
        return;
      }
      teleop_ready_ = false;
    }
    if (!navigation_enabled_) {
      publishStop(dt);
      return;
    }
    if (source_ == "velocity") {
      const auto velocity_age = std::chrono::duration<double>(tick_time - velocity_receipt_);
      if (!velocity_ready_ || velocity_age.count() > trajectory_timeout_) {
        publishStop(dt, true);
        return;
      }
      current_ = applyLimits(current_, velocity_command_, dt, limits_);
      publishCommand(current_);
      return;
    }
    const auto age = std::chrono::steady_clock::now() - trajectory_receipt_;
    const bool trajectory_fresh = trajectory_ready_ &&
        std::chrono::duration<double>(age).count() <= trajectory_timeout_;
    const bool strict = source_ == "trajectory_only";

    const Path2D* active = nullptr;
    bool using_trajectory = false;
    if (source_ == "path") {
      if (path_ready_) active = &path_;
    } else if (path_ready_ && trajectory_fresh) {
      active = &trajectory_;
      using_trajectory = true;
    } else if (!strict && allow_path_fallback_ && path_ready_) {
      active = &path_;
    }
    if (active == nullptr) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "robot_control: no fresh trajectory, holding position");
      publishStop(dt);
      return;
    }

    Pose2D pose;
    if (!lookupPose(&pose)) {
      if (strict || ++tf_failures_ > 2) publishStop(dt);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "no transform %s -> %s", world_frame_.c_str(),
                           robot_frame_.c_str());
      return;
    }
    tf_failures_ = 0;

    const double speed_reference = std::max(current_.linear, 0.2);
    const PurePursuitOutput pursuit =
        purePursuit(*active, pose, speed_reference, finished_ ? 0.0 : 1.0, params_);
    Command desired = pursuit.command;
    if (using_trajectory && pursuit.carrot_index < trajectory_linear_.size()) {
      desired.linear = std::min(
          desired.linear, std::max(0.0, trajectory_linear_[pursuit.carrot_index]));
    }
    if (pursuit.reached) {
      // 局部轨迹的“末端”不是任务终点:纯跟踪在预测位移接近 0(MPPI 计划原地转向)时
      // 会因末端距机器人 < goal_tolerance 而误判“到达”并停车。这里区分三种情况:
      //   1) 全局路径终点已到 -> 任务完成;
      //   2) 轨迹几乎无位移但朝向明显变化(MPPI 要原地转)-> 按轨迹末端朝向旋转;
      //   3) 其他(局部规划收敛/障碍停车)-> 保持原行为,停车等新轨迹。
      const bool task_finished =
          path_ready_ && !path_.points.empty() &&
          std::hypot(pose.x - path_.points.back().x, pose.y - path_.points.back().y) <=
              goal_tolerance_;
      if (using_trajectory && !task_finished && trajectory_span_ < 0.15 &&
          std::fabs(trajectory_yaw_delta_) > 0.35) {
        const double target_yaw = pose.yaw + trajectory_yaw_delta_;
        const double yaw_error = std::atan2(std::sin(target_yaw - pose.yaw),
                                            std::cos(target_yaw - pose.yaw));
        desired = Command{};
        desired.angular = std::clamp(1.5 * yaw_error, -limits_.max_angular_velocity,
                                     limits_.max_angular_velocity);
        finished_ = false;
      } else {
        desired = Command{};
        finished_ = true;
      }
    }

    const Command applied = applyLimits(current_, desired, dt, limits_);
    publishCommand(applied);
    publishMarkers(pursuit.carrot);
    current_ = applied;
  }

  std::string world_frame_;
  std::string robot_frame_;
  int tf_timeout_ms_ = 100;
  std::string path_topic_;
  std::string trajectory_topic_;
  std::string cmd_topic_;
  std::string ackermann_topic_;
  std::string estop_topic_;
  std::string teleop_topic_;
  std::string source_;
  bool allow_path_fallback_ = false;
  double resample_step_ = 0.05;
  double goal_tolerance_ = 0.20;
  int period_ms_ = 50;
  double trajectory_timeout_ = 0.50;
  bool publish_markers_ = true;
  // 实测控制周期(用于加速度限幅):第一次回调前用标称周期。
  std::chrono::steady_clock::time_point last_tick_{};
  bool has_last_tick_ = false;
  bool estop_ = false;
  // Standalone ROS launches retain their original behavior; nav_web publishes false
  // immediately when its operator console starts in mapping mode.
  bool navigation_enabled_ = true;
  bool teleop_ready_ = false;
  double teleop_timeout_ = 0.35;
  Command teleop_command_;
  std::chrono::steady_clock::time_point teleop_receipt_{};

  ChassisParams chassis_;
  ChassisLimits limits_;
  PurePursuitParams params_;

  Path2D path_;
  Path2D trajectory_;
  std::vector<double> trajectory_linear_;
  std::vector<double> trajectory_yaws_;
  double trajectory_span_ = 0.0;
  double trajectory_yaw_delta_ = 0.0;
  bool path_ready_ = false;
  bool trajectory_ready_ = false;
  bool velocity_ready_ = false;
  Command velocity_command_;
  std::chrono::steady_clock::time_point velocity_receipt_{};
  bool finished_ = false;
  int tf_failures_ = 0;
  Command current_;
  std::chrono::steady_clock::time_point trajectory_receipt_{};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr ackermann_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<robot_control::msg::LocalTrajectory>::SharedPtr trajectory_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr navigation_mode_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr teleop_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robot_control::ControlNode>());
  rclcpp::shutdown();
  return 0;
}
