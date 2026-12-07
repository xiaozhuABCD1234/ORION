#pragma once

#include <algorithm>
#include <cmath>

namespace planner {

// nav2 costmap cost scale: 0..252 traversable, 254 lethal, 255 unknown.
constexpr int kNavCostLethal = 254;
constexpr int kNavCostUnknown = 255;
constexpr int kNavCostMaxTraversable = 252;

// ESDF 距离 -> nav2 代价:
//   clearance < inscribed_radius            -> 254 (致命)
//   inscribed_radius .. inflation_radius    -> 252 .. 1 线性衰减(可通行但被罚)
//   >= inflation_radius                     -> 0
// 门洞中心因此不再是二值膨胀下的“死格”: 0.9 m 门缝、inscribed 0.34 m、
// inflation 0.55 m 时中心 cost 约 120, 可通行但有代价。
inline int costFromClearance(double clearance, double inscribed_radius, double inflation_radius) {
  const double inscribed = std::max(0.01, inscribed_radius);
  const double inflation = std::max(inflation_radius, inscribed + 1e-3);
  if (!(clearance >= inscribed)) return kNavCostLethal;  // 含 NaN
  if (clearance >= inflation) return 0;
  const double ratio = (inflation - clearance) / (inflation - inscribed);
  const int cost = static_cast<int>(std::lround(1.0 + ratio * 251.0));
  return std::clamp(cost, 1, kNavCostMaxTraversable);
}

}  // namespace planner
