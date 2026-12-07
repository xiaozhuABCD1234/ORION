// 机身速度限幅的纯逻辑（便于单测，不依赖 ROS）。
//
// Astrall Hypertron 是轮足四足机器狗：SDK 只暴露机体系速度 AstrallMove(vx, vy, vyaw)，
// 没有轮关节/轮式运动学；因此这里只做"机体系速度"的安全限幅，不再有任何轮半径/
// 轮距/安装角概念（旧的四轮全向模型已删除，见 README）。
#pragma once

#include <algorithm>
#include <cmath>

namespace astrall_hardware
{

struct Twist2d
{
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  bool finite = true;
};

// 平移速度按模长限幅（斜向/横移指令不会因为单轴限幅而失真），偏航单独限幅。
// 非有限输入返回全零并置 finite=false。
inline Twist2d clampBodyTwist(double vx, double vy, double wz, double max_linear, double max_yaw)
{
  Twist2d out;
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz))
  {
    out.finite = false;
    return out;
  }
  const double max_xy = std::max(0.0, max_linear);
  const double max_w = std::max(0.0, max_yaw);
  out.vx = vx;
  out.vy = vy;
  const double magnitude = std::hypot(vx, vy);
  if (max_xy > 0.0 && magnitude > max_xy)
  {
    out.vx = vx * max_xy / magnitude;
    out.vy = vy * max_xy / magnitude;
  }
  else if (max_xy <= 0.0)
  {
    out.vx = 0.0;
    out.vy = 0.0;
  }
  out.wz = std::clamp(wz, -max_w, max_w);
  return out;
}

}  // namespace astrall_hardware
