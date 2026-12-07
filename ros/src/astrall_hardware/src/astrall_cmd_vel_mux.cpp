// 全向底盘速度仲裁节点：/cmd_vel_nav(MPPI TwistStamped) + /cmd_vel(遥控 Twist)
// -> /omni_wheel_drive_controller/cmd_vel(TwistStamped)。
//
// 本节点在转发前加入
// 导航/遥控/急停仲裁，替代 robot_control(control_node) 的仲裁职责。这样 MPPI 的
// 全向速度(vx+vy+wz)可以直接进 omni_wheel_drive_controller，不再经过只支持差速的
// 轨迹跟踪器。
#include "astrall_hardware/cmd_vel_arbiter.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace
{

using astrall_hardware::ArbiterConfig;
using astrall_hardware::CmdVelArbiter;
using astrall_hardware::TwistCommand;
using std::chrono::duration;
using std::chrono::steady_clock;

class CmdVelMux : public rclcpp::Node
{
public:
  CmdVelMux()
  : rclcpp::Node("astrall_cmd_vel_mux")
  {
    nav_topic_ = declare_parameter<std::string>("nav_topic", "/cmd_vel_nav");
    manual_topic_ = declare_parameter<std::string>("manual_topic", "/cmd_vel");
    estop_topic_ = declare_parameter<std::string>("estop_topic", "/estop");
    navigation_mode_topic_ =
      declare_parameter<std::string>("navigation_mode_topic", "/nav_web/navigation_enabled");
    output_topic_ = declare_parameter<std::string>("output_topic", "/astrall/cmd_vel");
    output_type_ = declare_parameter<std::string>("output_type", "twist_stamped");
    frame_id_ = declare_parameter<std::string>("frame_id", "base_footprint");
    const double teleop_timeout = declare_parameter<double>("manual_timeout", 0.35);
    const double nav_timeout = declare_parameter<double>("nav_timeout", 0.5);
    const int publish_period_ms = declare_parameter<int>("publish_period_ms", 50);
    publish_only_when_active_ = declare_parameter<bool>("publish_only_when_active", false);

    ArbiterConfig config;
    config.manual_timeout = std::max(0.01, teleop_timeout);
    config.nav_timeout = std::max(0.01, nav_timeout);
    arbiter_ = CmdVelArbiter(config);

    if (output_type_ == "twist") {
      twist_publisher_ = create_publisher<geometry_msgs::msg::Twist>(
        output_topic_, rclcpp::QoS(1).reliable());
    } else {
      stamped_publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>(
        output_topic_, rclcpp::QoS(1).reliable());
    }
    nav_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      nav_topic_, rclcpp::QoS(1).reliable(),
      [this](const geometry_msgs::msg::TwistStamped::SharedPtr message) {
        arbiter_.updateNavigation(toCommand(*message), nowSeconds());
      });
    manual_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      manual_topic_, rclcpp::QoS(10).reliable(),
      [this](const geometry_msgs::msg::Twist::SharedPtr message) {
        arbiter_.updateManual(toCommand(*message), nowSeconds());
      });
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      estop_topic_, rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr message) {
        arbiter_.setEstop(message->data);
      });
    navigation_mode_sub_ = create_subscription<std_msgs::msg::Bool>(
      navigation_mode_topic_, rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::Bool::SharedPtr message) {
        arbiter_.setNavigationEnabled(message->data);
      });

    timer_ = create_wall_timer(
      std::chrono::milliseconds(std::max(10, publish_period_ms)),
      [this]() {publishCurrent();});

    RCLCPP_INFO(
      get_logger(),
      "cmd_vel mux: nav=%s manual=%s estop=%s mode=%s -> %s (manual %.2fs / nav %.2fs)",
      nav_topic_.c_str(), manual_topic_.c_str(), estop_topic_.c_str(),
      navigation_mode_topic_.c_str(), output_topic_.c_str(),
      config.manual_timeout, config.nav_timeout);
    RCLCPP_INFO(get_logger(), "cmd_vel mux output type: %s", output_type_.c_str());
  }

private:
  double nowSeconds() const
  {
    return duration<double>(steady_clock::now().time_since_epoch()).count();
  }

  template<typename MessageT>
  static TwistCommand toCommand(const MessageT & message)
  {
    TwistCommand command;
    command.vx = message.twist.linear.x;
    command.vy = message.twist.linear.y;
    command.wz = message.twist.angular.z;
    return command;
  }

  static TwistCommand toCommand(const geometry_msgs::msg::Twist & message)
  {
    TwistCommand command;
    command.vx = message.linear.x;
    command.vy = message.linear.y;
    command.wz = message.angular.z;
    return command;
  }

  void publishCurrent()
  {
    TwistCommand command;
    const auto source = arbiter_.select(nowSeconds(), &command);
    if (publish_only_when_active_ && source == CmdVelArbiter::Source::kNone)
    {
      return;
    }
    if (twist_publisher_) {
      // 轮足机器狗的 SDK 桥直接吃 Twist（与旧 astrall_bridge 话题契约一致）。
      geometry_msgs::msg::Twist message;
      message.linear.x = command.vx;
      message.linear.y = command.vy;
      message.angular.z = command.wz;
      twist_publisher_->publish(message);
    } else {
      geometry_msgs::msg::TwistStamped message;
      message.header.stamp = now();
      message.header.frame_id = frame_id_;
      message.twist.linear.x = command.vx;
      message.twist.linear.y = command.vy;
      message.twist.angular.z = command.wz;
      stamped_publisher_->publish(message);
    }

    if (source != last_source_)
    {
      const char * name = source == CmdVelArbiter::Source::kManual ? "manual" :
        (source == CmdVelArbiter::Source::kNavigation ? "navigation" : "zero");
      RCLCPP_INFO(
        get_logger(), "cmd_vel source -> %s (vx %.3f vy %.3f wz %.3f)", name,
        command.vx, command.vy, command.wz);
      last_source_ = source;
    }
  }

  std::string nav_topic_;
  std::string manual_topic_;
  std::string estop_topic_;
  std::string navigation_mode_topic_;
  std::string output_topic_;
  std::string output_type_ = "twist_stamped";
  std::string frame_id_;
  bool publish_only_when_active_ = false;
  CmdVelArbiter arbiter_{};
  CmdVelArbiter::Source last_source_{CmdVelArbiter::Source::kNone};
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr stamped_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr nav_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr manual_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr navigation_mode_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelMux>());
  rclcpp::shutdown();
  return 0;
}
