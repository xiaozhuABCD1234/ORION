#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

using namespace std::chrono_literals;

class M20Bridge final : public rclcpp::Node
{
public:
  M20Bridge()
  : Node("m20_bridge")
  {
    command_topic_ = declare_parameter<std::string>("topics.command", "/m20/cmd_vel");
    state_command_topic_ =
      declare_parameter<std::string>("topics.state_command", "/m20/command_state");
    sdk_command_topic_ =
      declare_parameter<std::string>("topics.sdk_command", "/rl_deploy/cmd_vel");
    sdk_state_command_topic_ = declare_parameter<std::string>(
      "topics.sdk_state_command", "/rl_deploy/command_state");
    estop_topic_ = declare_parameter<std::string>("topics.estop", "/estop");
    enabled_topic_ = declare_parameter<std::string>("topics.enabled", "/m20/enabled");
    estop_active_topic_ =
      declare_parameter<std::string>("topics.estop_active", "/m20/estop_active");
    enable_service_ = declare_parameter<std::string>("services.enable", "/m20/enable");

    max_forward_ = positive_limit("limits.max_forward", 0.25);
    max_reverse_ = positive_limit("limits.max_reverse", 0.20);
    max_side_ = positive_limit("limits.max_side", 0.20);
    max_yaw_ = positive_limit("limits.max_yaw", 0.35);
    command_timeout_ = declare_parameter<double>("limits.command_timeout", 0.25);
    const int publish_period_ms = declare_parameter<int>("runtime.publish_period_ms", 20);
    if (!std::isfinite(command_timeout_) || command_timeout_ <= 0.0) {
      throw std::invalid_argument("limits.command_timeout must be positive");
    }

    sdk_command_pub_ = create_publisher<geometry_msgs::msg::Twist>(
      sdk_command_topic_, rclcpp::QoS(1).reliable());
    sdk_state_command_pub_ = create_publisher<std_msgs::msg::String>(
      sdk_state_command_topic_, rclcpp::QoS(1).reliable());
    enabled_pub_ = create_publisher<std_msgs::msg::Bool>(enabled_topic_, 1);
    estop_active_pub_ = create_publisher<std_msgs::msg::Bool>(estop_active_topic_, 1);

    command_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      command_topic_, rclcpp::QoS(1).reliable(),
      [this](const geometry_msgs::msg::Twist & message) {onCommand(message);});
    state_command_sub_ = create_subscription<std_msgs::msg::String>(
      state_command_topic_, rclcpp::QoS(10).reliable(),
      [this](const std_msgs::msg::String & message) {onStateCommand(message);});
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      estop_topic_, rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::Bool & message) {
        if (message.data) {
          estop_ = true;
          enabled_ = false;
          command_ = geometry_msgs::msg::Twist{};
          publishCommand(geometry_msgs::msg::Twist{});
        } else {
          estop_ = false;
        }
        publishStatus();
      });

    enable_service_handle_ = create_service<std_srvs::srv::SetBool>(
      enable_service_,
      [this](
        const std_srvs::srv::SetBool::Request::SharedPtr request,
        std_srvs::srv::SetBool::Response::SharedPtr response) {
        if (!request->data) {
          enabled_ = false;
          command_ = geometry_msgs::msg::Twist{};
          publishCommand(command_);
          response->success = true;
          response->message = "M20 速度转发已关闭";
          publishStatus();
          return;
        }
        if (estop_) {
          response->success = false;
          response->message = "急停锁定中：先复位 /estop，再重新使能";
          return;
        }
        if (sdk_command_pub_->get_subscription_count() == 0 ||
          sdk_state_command_pub_->get_subscription_count() == 0)
        {
          response->success = false;
          response->message =
            "M20 SDK ROS 2 输入接口不可见：确认 rl_deploy 正在运行且使用 kRos2 模式，"
            "并检查 ROS_DOMAIN_ID / Fast DDS 网络";
          return;
        }
        enabled_ = true;
        command_ = geometry_msgs::msg::Twist{};
        last_command_ = std::chrono::steady_clock::now();
        response->success = true;
        response->message = "M20 速度转发已使能；请确认机器人处于 RL 控制状态";
        publishStatus();
      });

    timer_ = create_wall_timer(
      std::chrono::milliseconds(std::max(10, publish_period_ms)), [this]() {tick();});
    publishStatus();
    RCLCPP_INFO(
      get_logger(),
      "M20 SDK bridge: input=%s SDK=%s state=%s -> %s; limits=(+%.2f,-%.2f,side %.2f,yaw %.2f)",
      command_topic_.c_str(), sdk_command_topic_.c_str(), state_command_topic_.c_str(),
      sdk_state_command_topic_.c_str(), max_forward_, max_reverse_, max_side_, max_yaw_);
  }

  ~M20Bridge() override
  {
    enabled_ = false;
    publishCommand(geometry_msgs::msg::Twist{});
  }

private:
  double positive_limit(const std::string & name, double fallback)
  {
    const double value = declare_parameter<double>(name, fallback);
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument(name + " must be finite and positive");
    }
    return value;
  }

  static bool validStateCommand(const std::string & value)
  {
    return value == "stand" || value == "rl_control" ||
           value == "lie_down" || value == "damping";
  }

  void onCommand(const geometry_msgs::msg::Twist & message)
  {
    if (!enabled_ || estop_) {
      return;
    }
    if (!std::isfinite(message.linear.x) || !std::isfinite(message.linear.y) ||
      !std::isfinite(message.angular.z))
    {
      command_ = geometry_msgs::msg::Twist{};
      last_command_ = std::chrono::steady_clock::now();
      return;
    }
    command_ = geometry_msgs::msg::Twist{};
    command_.linear.x = std::clamp(message.linear.x, -max_reverse_, max_forward_);
    command_.linear.y = std::clamp(message.linear.y, -max_side_, max_side_);
    command_.angular.z = std::clamp(message.angular.z, -max_yaw_, max_yaw_);
    last_command_ = std::chrono::steady_clock::now();
  }

  void onStateCommand(const std_msgs::msg::String & message)
  {
    if (!validStateCommand(message.data)) {
      RCLCPP_WARN(get_logger(), "忽略未知 M20 状态命令: %s", message.data.c_str());
      return;
    }
    if (estop_) {
      RCLCPP_WARN(get_logger(), "急停锁定中，忽略 M20 状态命令: %s", message.data.c_str());
      return;
    }
    if (message.data == "lie_down" || message.data == "damping") {
      enabled_ = false;
      command_ = geometry_msgs::msg::Twist{};
      publishCommand(command_);
      publishStatus();
    }
    sdk_state_command_pub_->publish(message);
    RCLCPP_INFO(get_logger(), "M20 状态命令 -> %s", message.data.c_str());
  }

  void tick()
  {
    const auto now = std::chrono::steady_clock::now();
    if (!enabled_ || estop_ || now - last_command_ >= std::chrono::duration<double>(command_timeout_)) {
      command_ = geometry_msgs::msg::Twist{};
    }
    publishCommand(command_);
    if (now - last_status_ >= 100ms) {
      last_status_ = now;
      publishStatus();
    }
  }

  void publishCommand(const geometry_msgs::msg::Twist & command)
  {
    sdk_command_pub_->publish(command);
  }

  void publishStatus()
  {
    std_msgs::msg::Bool enabled;
    enabled.data = enabled_ && !estop_;
    enabled_pub_->publish(enabled);
    std_msgs::msg::Bool estop;
    estop.data = estop_;
    estop_active_pub_->publish(estop);
  }

  std::string command_topic_;
  std::string state_command_topic_;
  std::string sdk_command_topic_;
  std::string sdk_state_command_topic_;
  std::string estop_topic_;
  std::string enabled_topic_;
  std::string estop_active_topic_;
  std::string enable_service_;
  double max_forward_{0.25};
  double max_reverse_{0.20};
  double max_side_{0.20};
  double max_yaw_{0.35};
  double command_timeout_{0.25};
  bool enabled_{false};
  bool estop_{false};
  geometry_msgs::msg::Twist command_;
  std::chrono::steady_clock::time_point last_command_{std::chrono::steady_clock::now()};
  std::chrono::steady_clock::time_point last_status_{std::chrono::steady_clock::now()};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr sdk_command_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr sdk_state_command_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enabled_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_active_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_command_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_handle_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<M20Bridge>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("m20_bridge"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
