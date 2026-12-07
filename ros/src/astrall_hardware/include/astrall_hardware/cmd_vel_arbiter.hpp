// 速度指令仲裁：nav2 MPPI 的导航速度、操作员遥控速度、急停/导航使能三者只允许一个生效。
//
// 独立成纯逻辑(不依赖 ROS 类型)便于 gtest 覆盖:节点只负责把消息搬进 CmdVelArbiter,
// 每周期 select() 一次再以 TwistStamped 发给 omni_wheel_drive_controller。
#pragma once

#include <algorithm>
#include <cmath>

namespace astrall_hardware
{

struct TwistCommand
{
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
};

struct ArbiterConfig
{
  // 遥控输入超过该时长未更新即失效 [s]。
  double manual_timeout = 0.35;
  // 导航输入超过该时长未更新即失效 [s]；略大于 MPPI 的 50 ms 周期和控制器 0.5 s 超时。
  double nav_timeout = 0.5;
};

class CmdVelArbiter
{
public:
  enum class Source
  {
    kNone = 0,        ///< 输出零速（急停 / 无有效输入 / 导航未使能）
    kManual = 1,      ///< 操作员遥控（优先级高于导航）
    kNavigation = 2,  ///< MPPI 导航速度
  };

  explicit CmdVelArbiter(const ArbiterConfig & config = ArbiterConfig{})
  : config_(config) {}

  // 急停优先于一切：为 true 时 select() 恒为零速。
  void setEstop(bool on) {estop_ = on;}

  // 导航使能（nav_web 在“建图模式”下会发 false）。默认 true，避免无 nav_web 的
  // 部署里导航速度被意外屏蔽。
  void setNavigationEnabled(bool on) {navigation_enabled_ = on;}

  void updateManual(const TwistCommand & command, double now_sec)
  {
    manual_ = command;
    manual_stamp_ = now_sec;
    have_manual_ = true;
  }

  void updateNavigation(const TwistCommand & command, double now_sec)
  {
    navigation_ = command;
    navigation_stamp_ = now_sec;
    have_navigation_ = true;
  }

  // 返回当前生效的速度来源并写入命令；无有效来源时写出零速并返回 kNone。
  Source select(double now_sec, TwistCommand * output) const
  {
    TwistCommand command;
    Source source = Source::kNone;
    if (estop_ || output == nullptr)
    {
      *output = command;
      return Source::kNone;
    }

    const bool manual_fresh =
      have_manual_ && std::isfinite(manual_stamp_) &&
      (now_sec - manual_stamp_) <= config_.manual_timeout;
    const bool nav_fresh =
      have_navigation_ && std::isfinite(navigation_stamp_) &&
      (now_sec - navigation_stamp_) <= config_.nav_timeout;

    // 遥控优先级高于导航：操作员动一下摇杆必须立刻接管，避免和自动规划抢底盘。
    if (manual_fresh && finite(manual_))
    {
      command = manual_;
      source = Source::kManual;
    } else if (navigation_enabled_ && nav_fresh && finite(navigation_))
    {
      command = navigation_;
      source = Source::kNavigation;
    }

    *output = command;
    return source;
  }

  const ArbiterConfig & config() const {return config_;}

private:
  static bool finite(const TwistCommand & command)
  {
    return std::isfinite(command.vx) && std::isfinite(command.vy) &&
           std::isfinite(command.wz);
  }

  ArbiterConfig config_;
  bool estop_ = false;
  bool navigation_enabled_ = true;
  bool have_manual_ = false;
  bool have_navigation_ = false;
  TwistCommand manual_;
  TwistCommand navigation_;
  double manual_stamp_ = 0.0;
  double navigation_stamp_ = 0.0;
};

}  // namespace astrall_hardware
