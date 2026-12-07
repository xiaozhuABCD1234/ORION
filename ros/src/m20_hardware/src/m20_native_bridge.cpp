/**
 * ORION - M20 native (DrDDS) velocity bridge.
 *
 * The vendor's optional `sdk_deploy`/`rl_deploy` process exposes /rl_deploy/cmd_vel and
 * /rl_deploy/command_state, but it has to be built and started on the robot's own compute
 * unit. This node instead drives the interfaces the M20 already publishes:
 *
 *   /m20/cmd_vel (Twist) + /m20/command_state (String)
 *     -> m20_native_bridge -> /NAV_CMD (drdds/msg/NavCmd, 20 Hz)
 *                          -> /MOTION_STATE (drdds/msg/MotionState, on demand)
 *   /MOTION_INFO (drdds/msg/MotionInfo)  -> liveness + feedback
 *   /HES_STATUS  (drdds/msg/StdMsgInt32) -> hardware emergency stop
 *
 * Safety:
 *  - starts disabled; /m20/enable refuses unless the robot actually subscribes to
 *    /NAV_CMD (proves the reconstructed DrDDS type matches), /MOTION_INFO is fresh and
 *    the hardware e-stop reports clear;
 *  - velocity is zeroed on command timeout, ORION e-stop, hardware e-stop or loss of
 *    /MOTION_INFO, and a zero command keeps being published at the fixed rate so the
 *    robot never holds a stale velocity;
 *  - limits are conservative and configurable (config/m20_native.yaml).
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include <drdds/msg/motion_info.hpp>
#include <drdds/msg/motion_state.hpp>
#include <drdds/msg/nav_cmd.hpp>
#include <drdds/msg/std_msg_int32.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

using namespace std::chrono_literals;

namespace
{
enum MotionStateValue : std::int32_t
{
  kStateIdle = 0,
  kStateStand = 1,
  kStateSoftEstop = 2,
  kStateDamping = 3,
  kStateLieDown = 4,
  kStateRlControl = 0x11,
};

std::int32_t stateValue(const std::string & name)
{
  if (name == "stand") {return kStateStand;}
  if (name == "rl_control") {return kStateRlControl;}
  if (name == "lie_down") {return kStateLieDown;}
  if (name == "damping") {return kStateDamping;}
  return -1;
}
}  // namespace

class M20NativeBridge final : public rclcpp::Node
{
public:
  M20NativeBridge()
  : Node("m20_native_bridge")
  {
    command_topic_ = declare_parameter<std::string>("topics.command", "/m20/cmd_vel");
    state_command_topic_ = declare_parameter<std::string>(
      "topics.state_command", "/m20/command_state");
    nav_cmd_topic_ = declare_parameter<std::string>("topics.nav_cmd", "/NAV_CMD");
    motion_state_topic_ = declare_parameter<std::string>(
      "topics.motion_state", "/MOTION_STATE");
    hes_topic_ = declare_parameter<std::string>("topics.hes_status", "/HES_STATUS");
    motion_info_topic_ = declare_parameter<std::string>(
      "topics.motion_info", "/MOTION_INFO");
    estop_topic_ = declare_parameter<std::string>("topics.estop", "/estop");
    enabled_topic_ = declare_parameter<std::string>("topics.enabled", "/m20/enabled");
    estop_active_topic_ = declare_parameter<std::string>(
      "topics.estop_active", "/m20/estop_active");
    enable_service_ = declare_parameter<std::string>("services.enable", "/m20/enable");

    max_forward_ = positive_limit("limits.max_forward", 0.10);
    max_reverse_ = positive_limit("limits.max_reverse", 0.08);
    max_side_ = positive_limit("limits.max_side", 0.08);
    max_yaw_ = positive_limit("limits.max_yaw", 0.15);
    command_timeout_ = declare_parameter<double>("limits.command_timeout", 0.25);
    const int publish_period_ms = declare_parameter<int>("runtime.publish_period_ms", 50);
    motion_info_timeout_ = declare_parameter<double>("runtime.motion_info_timeout", 1.5);
    const int state_repeat_count = static_cast<int>(
      declare_parameter<int>("runtime.state_repeat_count", 5));
    state_repeat_count_ = state_repeat_count > 0 ? state_repeat_count : 1;
    if (!std::isfinite(command_timeout_) || command_timeout_ <= 0.0) {
      throw std::invalid_argument("limits.command_timeout must be positive");
    }
    if (!std::isfinite(motion_info_timeout_) || motion_info_timeout_ <= 0.0) {
      throw std::invalid_argument("runtime.motion_info_timeout must be positive");
    }

    nav_cmd_pub_ = create_publisher<drdds::msg::NavCmd>(nav_cmd_topic_, rclcpp::QoS(1).reliable());
    motion_state_pub_ = create_publisher<drdds::msg::MotionState>(
      motion_state_topic_, rclcpp::QoS(10).reliable());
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
          publishNavCmd(geometry_msgs::msg::Twist{});
        } else {
          estop_ = false;
        }
        publishStatus();
      });
    hes_sub_ = create_subscription<drdds::msg::StdMsgInt32>(
      hes_topic_, rclcpp::QoS(1).reliable(),
      [this](const drdds::msg::StdMsgInt32 & message) {
        if (message.data != hes_state_) {
          if (message.data != 0 && enabled_) {
            enabled_ = false;
            command_ = geometry_msgs::msg::Twist{};
            RCLCPP_ERROR(get_logger(), "M20 硬急停触发，已关闭速度转发");
          }
          hes_state_ = message.data;
          if (!logged_hes_) {
            logged_hes_ = true;
            RCLCPP_INFO(get_logger(), "收到 %s: %d (0=未触发)", hes_topic_.c_str(), message.data);
          }
        }
      });
    motion_info_sub_ = create_subscription<drdds::msg::MotionInfo>(
      motion_info_topic_, rclcpp::QoS(10).reliable(),
      [this](const drdds::msg::MotionInfo & message) {
        last_motion_info_ = std::chrono::steady_clock::now();
        robot_state_ = message.data.state;
        robot_gait_ = message.data.gait;
        robot_vel_x_ = message.data.vel_x;
        robot_vel_y_ = message.data.vel_y;
        robot_vel_yaw_ = message.data.vel_yaw;
        if (!logged_motion_info_) {
          logged_motion_info_ = true;
          RCLCPP_INFO(
            get_logger(),
            "收到 %s: state=%d gait=%u vx=%.2f vy=%.2f wyaw=%.2f height=%.2f",
            motion_info_topic_.c_str(), static_cast<int>(message.data.state),
            static_cast<unsigned>(message.data.gait), message.data.vel_x,
            message.data.vel_y, message.data.vel_yaw, message.data.height);
        }
      });

    enable_service_handle_ = create_service<std_srvs::srv::SetBool>(
      enable_service_,
      [this](
        const std_srvs::srv::SetBool::Request::SharedPtr request,
        std_srvs::srv::SetBool::Response::SharedPtr response) {
        if (!request->data) {
          enabled_ = false;
          command_ = geometry_msgs::msg::Twist{};
          publishNavCmd(command_);
          response->success = true;
          response->message = "M20 原生速度转发已关闭";
          publishStatus();
          return;
        }
        if (estop_ || hes_state_ != 0) {
          response->success = false;
          response->message = "急停锁定中：先复位 /estop 与机器人硬急停，再重新使能";
          return;
        }
        if (nav_cmd_pub_->get_subscription_count() == 0) {
          response->success = false;
          response->message =
            "机器狗未订阅 " + nav_cmd_topic_ +
            "：确认机器人在同一 ROS_DOMAIN_ID 且 DrDDS 类型匹配（drdds/msg/NavCmd）";
          return;
        }
        if (!motionInfoFresh()) {
          response->success = false;
          response->message =
            "未收到 " + motion_info_topic_ + "：机器人运控服务(rl_deploy)未运行或 DDS 未连通";
          return;
        }
        enabled_ = true;
        command_ = geometry_msgs::msg::Twist{};
        last_command_ = std::chrono::steady_clock::now();
        response->success = true;
        response->message =
          "M20 原生速度转发已使能；要求机器人处于导航模式且 /NAV_CMD 未被 planner 占用";
        publishStatus();
      });

    startup_timer_ = create_wall_timer(2s, [this]() {
        RCLCPP_INFO(
          get_logger(), "%s 当前匹配订阅者: %zu", nav_cmd_topic_.c_str(),
          nav_cmd_pub_->get_subscription_count());
        startup_timer_->cancel();
      });
    timer_ = create_wall_timer(
      std::chrono::milliseconds(std::max(10, publish_period_ms)), [this]() {tick();});
    publishStatus();
    RCLCPP_INFO(
      get_logger(),
      "M20 原生 bridge: %s + %s -> %s (%.0f Hz), 状态 %s, 急停 %s/%s; limits=(+%.2f,-%.2f,side %.2f,yaw %.2f)",
      command_topic_.c_str(), state_command_topic_.c_str(), nav_cmd_topic_.c_str(),
      1000.0 / static_cast<double>(std::max(10, publish_period_ms)),
      motion_state_topic_.c_str(), estop_topic_.c_str(), hes_topic_.c_str(),
      max_forward_, max_reverse_, max_side_, max_yaw_);
  }

  ~M20NativeBridge() override
  {
    enabled_ = false;
    publishNavCmd(geometry_msgs::msg::Twist{});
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

  bool motionInfoFresh() const
  {
    return std::chrono::steady_clock::now() - last_motion_info_ <
           std::chrono::duration<double>(motion_info_timeout_);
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
    const std::int32_t state = stateValue(message.data);
    if (state < 0) {
      RCLCPP_WARN(get_logger(), "忽略未知 M20 状态命令: %s", message.data.c_str());
      return;
    }
    if (estop_ || hes_state_ != 0) {
      RCLCPP_WARN(get_logger(), "急停锁定中，忽略 M20 状态命令: %s", message.data.c_str());
      return;
    }
    if (state == kStateLieDown || state == kStateDamping || state == kStateSoftEstop) {
      enabled_ = false;
      command_ = geometry_msgs::msg::Twist{};
      publishNavCmd(command_);
      publishStatus();
    }
    pending_state_ = state;
    state_repeats_ = state_repeat_count_;
    RCLCPP_INFO(
      get_logger(), "M20 状态命令 -> %s (state=%d)", message.data.c_str(),
      static_cast<int>(state));
  }

  void tick()
  {
    const auto now = std::chrono::steady_clock::now();
    if (!enabled_ || estop_ || hes_state_ != 0 || !motionInfoFresh() ||
      now - last_command_ >= std::chrono::duration<double>(command_timeout_))
    {
      command_ = geometry_msgs::msg::Twist{};
    }
    publishNavCmd(command_);
    if (state_repeats_ > 0) {
      publishMotionState();
      --state_repeats_;
    }
    if (now - last_status_ >= 100ms) {
      last_status_ = now;
      publishStatus();
    }
  }

  void publishNavCmd(const geometry_msgs::msg::Twist & command)
  {
    drdds::msg::NavCmd message;
    const rclcpp::Time stamp = now();
    message.header.frame_id = 0;
    message.header.timestamp.sec = static_cast<std::int32_t>(stamp.seconds());
    message.header.timestamp.nsec = static_cast<std::uint32_t>(
      stamp.nanoseconds() % 1000000000LL);
    message.data.x_vel = static_cast<float>(command.linear.x);
    message.data.y_vel = static_cast<float>(command.linear.y);
    message.data.yaw_vel = static_cast<float>(command.angular.z);
    nav_cmd_pub_->publish(message);
  }

  void publishMotionState()
  {
    drdds::msg::MotionState message;
    const rclcpp::Time stamp = now();
    message.header.frame_id = 0;
    message.header.timestamp.sec = static_cast<std::int32_t>(stamp.seconds());
    message.header.timestamp.nsec = static_cast<std::uint32_t>(
      stamp.nanoseconds() % 1000000000LL);
    message.data.state = pending_state_;
    motion_state_pub_->publish(message);
  }

  void publishStatus()
  {
    std_msgs::msg::Bool enabled;
    enabled.data = enabled_ && !estop_ && hes_state_ == 0;
    enabled_pub_->publish(enabled);
    std_msgs::msg::Bool estop;
    estop.data = estop_ || hes_state_ != 0;
    estop_active_pub_->publish(estop);
  }

  std::string command_topic_;
  std::string state_command_topic_;
  std::string nav_cmd_topic_;
  std::string motion_state_topic_;
  std::string hes_topic_;
  std::string motion_info_topic_;
  std::string estop_topic_;
  std::string enabled_topic_;
  std::string estop_active_topic_;
  std::string enable_service_;

  double max_forward_{0.10};
  double max_reverse_{0.08};
  double max_side_{0.08};
  double max_yaw_{0.15};
  double command_timeout_{0.25};
  double motion_info_timeout_{1.5};
  int state_repeat_count_{5};

  bool logged_motion_info_{false};
  bool logged_hes_{false};
  bool enabled_{false};
  bool estop_{false};
  std::int32_t hes_state_{0};
  std::int32_t pending_state_{kStateIdle};
  int state_repeats_{0};

  std::int32_t robot_state_{0};
  std::uint32_t robot_gait_{0};
  float robot_vel_x_{0.0F};
  float robot_vel_y_{0.0F};
  float robot_vel_yaw_{0.0F};

  geometry_msgs::msg::Twist command_;
  std::chrono::steady_clock::time_point last_command_{std::chrono::steady_clock::now()};
  std::chrono::steady_clock::time_point last_status_{std::chrono::steady_clock::now()};
  std::chrono::steady_clock::time_point last_motion_info_{std::chrono::steady_clock::time_point{}};

  rclcpp::Publisher<drdds::msg::NavCmd>::SharedPtr nav_cmd_pub_;
  rclcpp::Publisher<drdds::msg::MotionState>::SharedPtr motion_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enabled_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_active_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_command_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<drdds::msg::StdMsgInt32>::SharedPtr hes_sub_;
  rclcpp::Subscription<drdds::msg::MotionInfo>::SharedPtr motion_info_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_service_handle_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr startup_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<M20NativeBridge>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("m20_native_bridge"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
