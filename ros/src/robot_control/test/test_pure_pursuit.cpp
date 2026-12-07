#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "robot_control/pure_pursuit.hpp"

namespace {

robot_control::Path2D straightPath(double length) {
  std::vector<robot_control::Point> points;
  for (int i = 0; i <= static_cast<int>(length * 20.0); ++i) {
    robot_control::Point point;
    point.x = 0.5 + static_cast<double>(i) * 0.05;
    point.y = 0.0;
    points.push_back(point);
  }
  return robot_control::makePath(points);
}

robot_control::Path2D offsetPath(double offset) {
  std::vector<robot_control::Point> points;
  for (int i = 0; i <= 100; ++i) {
    robot_control::Point point;
    point.x = 0.0 + static_cast<double>(i) * 0.05;
    point.y = offset;
    points.push_back(point);
  }
  return robot_control::makePath(points);
}

}

TEST(PurePursuit, EmptyPathStops) {
  const robot_control::Path2D path;
  const robot_control::PurePursuitOutput output =
      robot_control::purePursuit(path, robot_control::Pose2D{}, 0.6, 1.0, robot_control::PurePursuitParams{});
  EXPECT_DOUBLE_EQ(output.command.linear, 0.0);
  EXPECT_DOUBLE_EQ(output.command.angular, 0.0);
  EXPECT_FALSE(output.reached);
}

TEST(PurePursuit, DrivesStraightAlongPath) {
  const robot_control::Path2D path = straightPath(6.0);
  robot_control::Pose2D pose;
  pose.x = 0.4;
  pose.y = 0.0;
  pose.yaw = 0.0;
  robot_control::PurePursuitParams params;
  const robot_control::PurePursuitOutput output =
      robot_control::purePursuit(path, pose, 0.6, 1.0, params);
  EXPECT_GT(output.command.linear, 0.3);
  EXPECT_NEAR(output.command.angular, 0.0, 0.05);
  EXPECT_FALSE(output.rotating);
  EXPECT_FALSE(output.reached);
}

TEST(PurePursuit, TurnsTowardOffsetPath) {
  const robot_control::Path2D path = offsetPath(0.8);
  robot_control::Pose2D pose;
  robot_control::PurePursuitParams params;
  const robot_control::PurePursuitOutput output =
      robot_control::purePursuit(path, pose, 0.6, 1.0, params);
  EXPECT_GT(output.command.angular, 0.0);
  EXPECT_GT(output.command.linear, 0.0);
}

TEST(PurePursuit, LookaheadScalesWithSpeedAndClamps) {
  const robot_control::Path2D path = straightPath(8.0);
  robot_control::Pose2D pose;
  robot_control::PurePursuitParams params;
  const robot_control::PurePursuitOutput slow =
      robot_control::purePursuit(path, pose, 0.05, 1.0, params);
  const robot_control::PurePursuitOutput medium =
      robot_control::purePursuit(path, pose, 0.6, 1.0, params);
  const robot_control::PurePursuitOutput fast =
      robot_control::purePursuit(path, pose, 5.0, 1.0, params);
  EXPECT_NEAR(slow.lookahead, params.min_lookahead, 1e-9);
  EXPECT_NEAR(medium.lookahead, 0.6 * params.lookahead_time, 1e-9);
  EXPECT_NEAR(fast.lookahead, params.max_lookahead, 1e-9);
}

TEST(PurePursuit, RotatesInPlaceWhenTargetBehind) {
  std::vector<robot_control::Point> points;
  for (int i = 0; i <= 40; ++i) {
    robot_control::Point point;
    point.x = -1.0 - static_cast<double>(i) * 0.05;
    point.y = 0.0;
    points.push_back(point);
  }
  const robot_control::Path2D path = robot_control::makePath(points);
  robot_control::Pose2D pose;
  const robot_control::PurePursuitOutput output =
      robot_control::purePursuit(path, pose, 0.3, 1.0, robot_control::PurePursuitParams{});
  EXPECT_TRUE(output.rotating);
  EXPECT_DOUBLE_EQ(output.command.linear, 0.0);
  EXPECT_GT(std::fabs(output.command.angular), 1e-6);
}

TEST(PurePursuit, StopsWithinGoalTolerance) {
  const robot_control::Path2D path = straightPath(1.0);
  robot_control::Pose2D pose;
  pose.x = path.points.back().x - 0.05;
  pose.y = 0.0;
  robot_control::PurePursuitParams params;
  params.goal_tolerance = 0.20;
  const robot_control::PurePursuitOutput output =
      robot_control::purePursuit(path, pose, 0.6, 1.0, params);
  EXPECT_TRUE(output.reached);
  EXPECT_DOUBLE_EQ(output.command.linear, 0.0);
  EXPECT_DOUBLE_EQ(output.command.angular, 0.0);
}

TEST(PurePursuit, SlowsDownNearGoal) {
  const robot_control::Path2D path = straightPath(1.0);
  robot_control::Pose2D pose;
  pose.x = 1.0;
  robot_control::PurePursuitParams params;
  const robot_control::PurePursuitOutput output =
      robot_control::purePursuit(path, pose, 0.6, 1.0, params);
  EXPECT_LT(output.command.linear, params.desired_linear);
  EXPECT_GT(output.command.linear, 0.0);
}

TEST(PurePursuit, SpeedScaleReducesVelocity) {
  const robot_control::Path2D path = straightPath(6.0);
  robot_control::Pose2D pose;
  robot_control::PurePursuitParams params;
  const robot_control::PurePursuitOutput full =
      robot_control::purePursuit(path, pose, 0.6, 1.0, params);
  const robot_control::PurePursuitOutput scaled =
      robot_control::purePursuit(path, pose, 0.6, 0.2, params);
  EXPECT_LT(scaled.command.linear, full.command.linear);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
