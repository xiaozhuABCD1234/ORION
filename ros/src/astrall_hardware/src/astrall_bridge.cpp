// 璇玑 Astrall（Hypertron 轮足四足机器狗）SDK 速度桥。
//
// 设计说明（2026-12-02 修正）：Astrall 是**轮足四足机器狗**，SDK 只提供机体系速度
// AstrallMove(vx, vy, vyaw) 与步态状态机，没有轮关节/轮式运动学接口。因此本节点直接
// 消费机体系 Twist（导航链路由 astrall_cmd_vel_mux 仲裁后输出），做限幅/超时/使能/
// 心跳/急停后调用 AstrallMove；不再经过 controller_manager / omni_wheel_drive_controller
// 的"假四轮"模型（该模型已删除）。
//
// 语义沿用原 robot_control/src/astrall_bridge.cpp（真机验证过的行为）：
//   - 使能 = MOVE 模式 + AstrallAuthControl(SDK) 成功 + 一次零速指令；
//   - 失能 = 零速 + 交还遥控器控制权；
//   - 心跳 100 ms，速度输入超过 command_timeout 未更新则发零速；
//   - 失去控制权/退出行走模式/SDK 调用失败 → 自动关闭速度输出；
//   - /estop、/astrall/enabled、/astrall/estop_active、/astrall/enable 四个旧契约保留。
#include <algorithm>
#include <cstdio>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "astrall_hardware/twist_limits.hpp"
#include "interface.h"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Twist = geometry_msgs::msg::Twist;
using Enable = std_srvs::srv::SetBool;

class AstrallBridge : public rclcpp::Node
{
public:
  AstrallBridge()
  : rclcpp::Node("astrall_bridge")
  {
    command_topic_ = declare_parameter<std::string>("topics.command", "/astrall/cmd_vel");
    estop_topic_ = declare_parameter<std::string>("topics.estop", "/estop");
    enabled_topic_ = declare_parameter<std::string>("topics.enabled", "/astrall/enabled");
    estop_active_topic_ =
      declare_parameter<std::string>("topics.estop_active", "/astrall/estop_active");
    enable_service_ = declare_parameter<std::string>("services.enable", "/astrall/enable");
    max_linear_ = limit_parameter("limits.max_linear", 1.0);
    max_yaw_ = limit_parameter("limits.max_yaw", 1.0);
    command_timeout_ = declare_parameter<double>("limits.command_timeout", 0.25);
    heartbeat_period_ms_ = declare_parameter<int>("runtime.heartbeat_period_ms", 100);
    sdk_init_timeout_ms_ = declare_parameter<int>("runtime.sdk_init_timeout_ms", 3000);

    if (!std::isfinite(command_timeout_) || command_timeout_ <= 0.0) {
      throw std::invalid_argument("limits.command_timeout must be positive");
    }

    command_sub_ = create_subscription<Twist>(
      command_topic_, 1, [this](const Twist & msg) {onCommand(msg);});
    status_pub_ = create_publisher<std_msgs::msg::Bool>(enabled_topic_, 1);
    estop_pub_ = create_publisher<std_msgs::msg::Bool>(estop_active_topic_, 1);
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      estop_topic_, rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::Bool & msg) {
        if (msg.data == estop_) {
          return;
        }
        estop_ = msg.data;
        command_ = Twist{};
        if (estop_ && enabled_) {
          AstrallMove(0, 0, 0, 500);
        }
        publish_status();
        publish_estop();
      });
    enable_srv_ = create_service<Enable>(
      enable_service_,
      [this](Enable::Request::SharedPtr req, Enable::Response::SharedPtr res) {
        if (!req->data) {
          const bool released = disable();
          res->success = released;
          res->message = released ? "速度输出已关闭" : "速度输出已关闭，控制权交还未确认";
          return;
        }
        if (estop_) {
          res->success = false;
          res->message = "急停锁定中：先把 /estop 置 false 复位";
          return;
        }
        if (enabled_ && !authority_lost_) {
          res->success = true;
          res->message = "已使能";
          return;
        }
        if (enabled_) {
          disable();
        }
        const uint16_t sport_status = AstrallGetSportStatus();
        if (sport_status != ASTRALL_SPORT_STATUS_MOVE) {
          char status_text[16];
          std::snprintf(status_text, sizeof(status_text), "0x%04X", sport_status);
          res->message = std::string("未处于行走模式（当前状态 ") + status_text +
            "）：先用遥控器让机器狗站立并进入行走模式（三档开关拨到 3），再拨回 1 后点使能";
          RCLCPP_WARN(
            get_logger(), "底盘未处于行走模式: sport_status=%s (MOVE=0xB104)", status_text);
          return;
        }
        authority_lost_ = false;
        uint16_t auth_code = ASTRALL_RES_SUCCESSED;
        if (sdk_authority_.load() != 1) {
          auth_code = requestSdkAuthority();
          if (auth_code != ASTRALL_RES_SUCCESSED) {
            // 底盘链路较慢/丢包时，授权请求实际已生效但应答会丢；
            // 以 SDK 状态回调里的 authority 位为准，宽限等待。
            const auto deadline = Clock::now() + std::chrono::milliseconds(2500);
            while (Clock::now() < deadline && sdk_authority_.load() != 1) {
              std::this_thread::sleep_for(std::chrono::milliseconds(50));
            }
            if (sdk_authority_.load() == 1) {
              auth_code = ASTRALL_RES_SUCCESSED;
              RCLCPP_INFO(get_logger(), "控制权应答丢失，但 SDK 状态已确认获得控制权");
            }
          }
        }
        if (auth_code != ASTRALL_RES_SUCCESSED) {
          char code_text[16];
          std::snprintf(code_text, sizeof(code_text), "0x%04X", auth_code);
          res->message = std::string("底盘未授予 SDK 控制权（") + code_text + "）：" +
            authFailureHint(auth_code);
          RCLCPP_WARN(
            get_logger(), "申请 SDK 控制权失败: code=%s (%s)", code_text,
            authFailureHint(auth_code));
          return;
        }
        command_ = Twist{};
        release_pending_ = true;
        enabled_ = true;
        const uint16_t zero_rc = AstrallMove(0, 0, 0, 500);
        if (zero_rc != ASTRALL_RES_SUCCESSED && zero_rc != ASTRALL_RES_TIMEOUT) {
          disable();
          res->message = "底盘未确认零速度指令";
          return;
        }
        res->success = true;
        res->message = "底盘已使能";
        RCLCPP_INFO(get_logger(), "底盘已使能（SDK 控制权已获取）");
        publish_status();
      });

    timer_ = create_wall_timer(20ms, [this]() {tick();});
    config_.heartbeatCb = [](void *, uint16_t) {};
    config_.sdkStatusCb = [this](void * data, uint16_t length) {
      if (!data || length != sizeof(AstrallSdkStatus)) {
        return;
      }
      const auto status = *static_cast<const AstrallSdkStatus *>(data);
      if (status.link != sdk_link_ || status.ctrlAuthority != sdk_authority_) {
        sdk_link_ = status.link;
        sdk_authority_ = status.ctrlAuthority;
        RCLCPP_INFO(
          get_logger(), "SDK 状态变化: link=%d authority=%d", sdk_link_.load(),
          sdk_authority_.load());
      }
      if (!status.link || !status.ctrlAuthority) {
        authority_lost_ = true;
      }
    };
    if (AstrallSdkInit(config_, static_cast<uint32_t>(sdk_init_timeout_ms_)) !=
      ASTRALL_RES_SUCCESSED)
    {
      throw std::runtime_error("ASTRALL SDK 初始化失败，请检查底盘网卡、端口及固件");
    }
    RCLCPP_INFO(
      get_logger(), "astrall_bridge 就绪: cmd=%s estop=%s enable=%s（速度上限 %.2f m/s, %.2f rad/s）",
      command_topic_.c_str(), estop_topic_.c_str(), enable_service_.c_str(), max_linear_, max_yaw_);
  }

  ~AstrallBridge() override
  {
    disable();
    AstrallSdkDeinit();
  }

private:
  double limit_parameter(const std::string & name, double value)
  {
    double limit = declare_parameter(name, value);
    if (!std::isfinite(limit) || limit <= 0 || limit > 1) {
      throw std::invalid_argument(name + " must be in (0, 1]");
    }
    return limit;
  }

  /** 申请 SDK 控制权；遥控器释放可能有延迟，失败时重试几次。 */
  uint16_t requestSdkAuthority()
  {
    uint16_t code = ASTRALL_RES_FAILED;
    for (int attempt = 0; attempt < 3; ++attempt) {
      const auto started = Clock::now();
      code = AstrallAuthControl(ASTRALL_AUTH_SDK, 2000);
      const double ms = std::chrono::duration<double, std::milli>(Clock::now() - started).count();
      RCLCPP_INFO(
        get_logger(), "AstrallAuthControl 第 %d 次: rc=0x%04X 耗时 %.0f ms", attempt + 1,
        code, ms);
      if (code == ASTRALL_RES_SUCCESSED) {
        return code;
      }
    }
    last_auth_code_ = code;
    return code;
  }

  /** 把 SDK 返回码翻译成可操作的中文提示。 */
  static const char * authFailureHint(uint16_t code)
  {
    switch (code) {
      case ASTRALL_RES_RC_NORELEASE:
        return "遥控器仍持有控制权：确认遥控器三档开关在 1 档、遥控器有电且已连接，再点一次使能";
      case ASTRALL_RES_BEEN_OBTAINED:
        return "已有其他设备持有控制权未释放（可能是上次 SDK 会话残留或 Daedalus 还连着）：等几秒或重启机器狗控制器后再试";
      case ASTRALL_RES_WITHOUT_AUTH:
        return "底盘当前没有控制权：先用遥控器进入行走模式（拨到 3），再拨回 1 释放，然后点使能";
      case ASTRALL_RES_TIMEOUT:
        return "申请控制权超时：检查底盘网线和网络连接";
      case ASTRALL_RES_NOT_INIT:
        return "SDK 未初始化：重启导航栈";
      case ASTRALL_RES_INVALID_PARAM:
        return "控制权申请参数无效";
      default:
        return "底盘拒绝授予 SDK 控制权";
    }
  }

  void onCommand(const Twist & msg)
  {
    if (!enabled_ || estop_) {
      return;
    }
    const auto shaped =
      astrall_hardware::clampBodyTwist(
      msg.linear.x, msg.linear.y, msg.angular.z, max_linear_, max_yaw_);
    if (!shaped.finite) {
      command_ = Twist{};
      return;
    }
    command_.linear.x = shaped.vx;
    command_.linear.y = shaped.vy;
    command_.angular.z = shaped.wz;
    received_ = Clock::now();
  }

  bool disable()
  {
    command_ = Twist{};
    if (enabled_) {
      AstrallMove(0, 0, 0, 500);
    }
    enabled_ = false;
    if (release_pending_) {
      release_pending_ = AstrallAuthControl(ASTRALL_AUTH_JOYSTICK, 2000) != ASTRALL_RES_SUCCESSED;
    }
    return !release_pending_;
  }

  void tick()
  {
    const auto now = Clock::now();
    if (now >= next_heartbeat_) {
      next_heartbeat_ = now + std::chrono::milliseconds(std::max(20, heartbeat_period_ms_));
      const uint16_t hb_rc = AstrallHeartbeat(50);
      if (hb_rc != ASTRALL_RES_SUCCESSED && hb_rc != ASTRALL_RES_TIMEOUT && enabled_) {
        disable();
      }
      publish_status();
      publish_estop();
    }
    if (!enabled_) {
      return;
    }
    if (authority_lost_ || AstrallGetSportStatus() != ASTRALL_SPORT_STATUS_MOVE) {
      disable();
      return;
    }
    if (now - received_ >= std::chrono::duration<double>(command_timeout_)) {
      command_ = Twist{};
    }
    const uint16_t move_rc =
      AstrallMove(
      static_cast<float>(command_.linear.x), static_cast<float>(command_.linear.y),
      static_cast<float>(command_.angular.z), 500);
    if (move_rc != ASTRALL_RES_SUCCESSED && move_rc != ASTRALL_RES_TIMEOUT) {
      RCLCPP_WARN(get_logger(), "底盘未确认速度指令 rc=0x%04X，已关闭速度输出", move_rc);
      disable();
    } else if (move_rc == ASTRALL_RES_TIMEOUT) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "底盘速度指令应答超时（链路慢/丢包），继续重发");
    }
  }

  void publish_status()
  {
    status_msg_.data = enabled_ && !authority_lost_ && !estop_;
    status_pub_->publish(status_msg_);
  }

  void publish_estop()
  {
    estop_msg_.data = estop_;
    estop_pub_->publish(estop_msg_);
  }

  std::string command_topic_;
  std::string estop_topic_;
  std::string enabled_topic_;
  std::string estop_active_topic_;
  std::string enable_service_;
  AstrallConfig config_{};
  std::atomic<bool> authority_lost_{false};
  std::atomic<uint16_t> last_auth_code_{0};
  std::atomic<int> sdk_link_{-1};
  std::atomic<int> sdk_authority_{-1};
  std::atomic<bool> estop_{false};
  bool enabled_{false};
  bool release_pending_{false};
  double max_linear_ = 1.0;
  double max_yaw_ = 1.0;
  double command_timeout_ = 0.25;
  int heartbeat_period_ms_ = 100;
  int sdk_init_timeout_ms_ = 3000;
  Clock::time_point received_{};
  Clock::time_point next_heartbeat_{};
  Twist command_;
  std_msgs::msg::Bool status_msg_;
  std_msgs::msg::Bool estop_msg_;
  rclcpp::Subscription<Twist>::SharedPtr command_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Service<Enable>::SharedPtr enable_srv_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<AstrallBridge>();
    // 多线程执行器：SDK 调用（心跳/使能/速度）会阻塞，避免服务回调被 20ms 定时器饿死。
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("astrall_bridge"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
