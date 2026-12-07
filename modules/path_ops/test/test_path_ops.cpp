#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "path_ops/path_ops.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

std::vector<path_ops::Pose2d> straightPath(int count, double step) {
  std::vector<path_ops::Pose2d> path;
  for (int i = 0; i < count; ++i) {
    path.push_back({step * static_cast<double>(i), 0.0, 0.0});
  }
  return path;
}

}  // namespace

TEST(PathOps, NormalizeAngleWrapsAndHandlesNan) {
  EXPECT_NEAR(path_ops::normalizeAngle(0.0), 0.0, 1e-12);
  EXPECT_NEAR(path_ops::normalizeAngle(kPi + 0.1), -kPi + 0.1, 1e-9);
  EXPECT_NEAR(path_ops::normalizeAngle(-kPi - 0.1), kPi - 0.1, 1e-9);
  EXPECT_NEAR(std::fabs(path_ops::normalizeAngle(3.0 * kPi)), kPi, 1e-9);
  EXPECT_TRUE(std::isfinite(path_ops::normalizeAngle(std::nan(""))));
}

TEST(PathOps, ShortestAngularDistance) {
  EXPECT_NEAR(path_ops::shortestAngularDistance(0.0, kPi / 2.0), kPi / 2.0, 1e-12);
  EXPECT_NEAR(path_ops::shortestAngularDistance(kPi / 2.0, 0.0), -kPi / 2.0, 1e-12);
  EXPECT_NEAR(path_ops::shortestAngularDistance(3.0, -3.0), 2.0 * kPi - 6.0, 1e-9);
}

TEST(PathOps, PathLengthSumsSegments) {
  const auto path = straightPath(5, 0.5);
  EXPECT_NEAR(path_ops::pathLength(path), 2.0, 1e-12);
  EXPECT_NEAR(path_ops::pathLength({}), 0.0, 1e-12);
}

TEST(PathOps, SelectWindowBacktracksAndCapsTail) {
  const auto path = straightPath(10, 0.5);
  const path_ops::Pose2d robot{2.0, 0.0, 0.0};
  const auto window = path_ops::selectWindow(path, robot, 1, 1.5);
  // nearest = 4, backtrack 1 -> begin 3; 1.5 m tail reaches point 6.
  EXPECT_EQ(window.begin, 3u);
  EXPECT_EQ(window.end, 7u);
}

TEST(PathOps, SelectWindowHandlesEmptyAndShortPaths) {
  const path_ops::Pose2d robot{0.0, 0.0, 0.0};
  auto window = path_ops::selectWindow({}, robot, 3, 8.0);
  EXPECT_EQ(window.begin, 0u);
  EXPECT_EQ(window.end, 0u);

  window = path_ops::selectWindow(straightPath(1, 0.5), robot, 3, 8.0);
  EXPECT_EQ(window.begin, 0u);
  EXPECT_EQ(window.end, 1u);
}

TEST(PathOps, ReachedGoalChecksXyAndOptionalYaw) {
  const path_ops::Pose2d goal{1.0, 2.0, 0.5};
  EXPECT_TRUE(path_ops::reachedGoal({1.05, 2.0, 0.5}, goal, 0.1, 0.1));
  EXPECT_FALSE(path_ops::reachedGoal({1.2, 2.0, 0.5}, goal, 0.1, 0.1));
  EXPECT_FALSE(path_ops::reachedGoal({1.0, 2.0, 0.8}, goal, 0.1, 0.1));
  // yaw_tolerance <= 0 disables the heading check.
  EXPECT_TRUE(path_ops::reachedGoal({1.0, 2.0, 3.0}, goal, 0.1, 0.0));
}
