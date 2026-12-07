#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "geometry/cost_field.hpp"

// 门洞口径: AGV 轮廓 0.50x0.44 + 0.02 padding -> 内切半径约 0.24 m,
// collision.min_clearance=0.10 -> inscribed_radius=0.34 m;
// collision.inflation_radius=0.55 m; 0.9 m 门缝半宽 0.45 m。
namespace {
constexpr double kInscribed = 0.34;
constexpr double kInflation = 0.55;
}

TEST(CostField, ClearanceInsideInscribedIsLethal) {
  EXPECT_EQ(planner::costFromClearance(0.0, kInscribed, kInflation), planner::kNavCostLethal);
  EXPECT_EQ(planner::costFromClearance(0.20, kInscribed, kInflation), planner::kNavCostLethal);
  EXPECT_EQ(planner::costFromClearance(0.339, kInscribed, kInflation), planner::kNavCostLethal);
}

TEST(CostField, InscribedBoundaryIsMaxTraversableCost) {
  EXPECT_EQ(planner::costFromClearance(kInscribed, kInscribed, kInflation),
            planner::kNavCostMaxTraversable);
  const int just_above = planner::costFromClearance(kInscribed + 0.01, kInscribed, kInflation);
  EXPECT_LT(just_above, planner::kNavCostMaxTraversable);
  EXPECT_GT(just_above, 0);
}

// 回归: 旧实现把 d < inflation_radius(0.55) 的整片区域二值化置 blocked,
// 0.9 m 门缝(半宽 0.45 m)中心被判死, 门洞不可通行。
TEST(CostField, DoorCentreIsTraversableButPenalised) {
  const double door_half_width = 0.45;
  const int cost = planner::costFromClearance(door_half_width, kInscribed, kInflation);
  EXPECT_LT(cost, planner::kNavCostLethal) << "门洞中心必须可通行(不是致命格)";
  EXPECT_LE(cost, planner::kNavCostMaxTraversable);
  EXPECT_GT(cost, 0) << "门洞中心必须被罚, 不能与自由空间等价";
  // 0.45 位于 [0.34, 0.55] 的中段, 代价应大约在 100~160。
  EXPECT_GT(cost, 80);
  EXPECT_LT(cost, 180);
}

TEST(CostField, BeyondInflationIsFree) {
  EXPECT_EQ(planner::costFromClearance(kInflation, kInscribed, kInflation), 0);
  EXPECT_EQ(planner::costFromClearance(2.0, kInscribed, kInflation), 0);
}

TEST(CostField, CostIsMonotonicInClearance) {
  int previous = planner::kNavCostLethal;
  for (double clearance = 0.0; clearance <= 0.8; clearance += 0.01) {
    const int cost = planner::costFromClearance(clearance, kInscribed, kInflation);
    EXPECT_LE(cost, previous);
    previous = cost;
  }
}

TEST(CostField, DegenerateInflationStillWorks) {
  // inflation_radius <= inscribed_radius 时不能除零, 只保留致死/自由两档。
  EXPECT_EQ(planner::costFromClearance(0.2, 0.5, 0.5), planner::kNavCostLethal);
  EXPECT_EQ(planner::costFromClearance(0.6, 0.5, 0.5), 0);
  const int edge = planner::costFromClearance(0.5005, 0.5, 0.5);
  EXPECT_GE(edge, 0);
  EXPECT_LE(edge, planner::kNavCostMaxTraversable);
}

TEST(CostField, InvalidClearanceIsLethal) {
  EXPECT_EQ(planner::costFromClearance(std::numeric_limits<double>::quiet_NaN(), kInscribed,
                                       kInflation),
            planner::kNavCostLethal);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
