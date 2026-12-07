// Copyright (c) 2026 ORION / nav2_mppi_planner authors.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <memory>

#include "geometry_msgs/msg/pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "nav2_mppi_planner/goal_checker.hpp"

namespace nav2_mppi_planner
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

geometry_msgs::msg::Pose makePose(const double x, const double y, const double yaw)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.orientation.z = std::sin(0.5 * yaw);
  pose.orientation.w = std::cos(0.5 * yaw);
  return pose;
}

}  // namespace

class GoalCheckerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (std::getenv("ROS_LOG_DIR") == nullptr) {
      // rclcpp::init() writes a log file; keep it inside the (writable) working directory so
      // the test also runs outside of ctest's configured environment.
      const std::filesystem::path log_dir =
        std::filesystem::current_path() / "test_ros_log";
      std::filesystem::create_directories(log_dir);
      setenv("ROS_LOG_DIR", log_dir.c_str(), 1);
    }
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void SetUp() override
  {
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_goal_checker");
  }

  void TearDown() override
  {
    node_.reset();
  }

  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
};

TEST_F(GoalCheckerTest, DefaultToleranceMatchesLegacyPlanner)
{
  GoalChecker checker;
  checker.initialize(node_, "goal_checker", nullptr);

  EXPECT_DOUBLE_EQ(checker.xyTolerance(), 0.20);
  EXPECT_DOUBLE_EQ(checker.yawTolerance(), 0.0);

  const auto goal = makePose(1.0, 2.0, 0.0);
  EXPECT_TRUE(checker.isGoalReached(makePose(1.19, 2.0, kPi), goal, geometry_msgs::msg::Twist{}));
  EXPECT_FALSE(
    checker.isGoalReached(makePose(1.21, 2.0, 0.0), goal, geometry_msgs::msg::Twist{}));
}

TEST_F(GoalCheckerTest, RespectsConfiguredTolerances)
{
  node_->declare_parameter("goal_checker.xy_goal_tolerance", 0.05);
  node_->declare_parameter("goal_checker.yaw_goal_tolerance", 0.20);

  GoalChecker checker;
  checker.initialize(node_, "goal_checker", nullptr);
  EXPECT_DOUBLE_EQ(checker.xyTolerance(), 0.05);
  EXPECT_DOUBLE_EQ(checker.yawTolerance(), 0.20);

  const auto goal = makePose(0.0, 0.0, 0.0);
  const geometry_msgs::msg::Twist still;
  EXPECT_TRUE(checker.isGoalReached(makePose(0.04, 0.0, 0.1), goal, still));
  EXPECT_FALSE(checker.isGoalReached(makePose(0.06, 0.0, 0.0), goal, still));
  EXPECT_FALSE(checker.isGoalReached(makePose(0.0, 0.0, 0.5), goal, still));
  EXPECT_TRUE(checker.isGoalReached(makePose(0.0, 0.0, 0.15), goal, still));
  // Shortest angular distance wraps around +/- pi.
  EXPECT_TRUE(checker.isGoalReached(makePose(0.0, 0.0, kPi), makePose(0.0, 0.0, -kPi), still));
}

TEST_F(GoalCheckerTest, StatefulLatchesUntilReset)
{
  node_->declare_parameter("goal_checker.stateful", true);
  GoalChecker checker;
  checker.initialize(node_, "goal_checker", nullptr);
  EXPECT_TRUE(checker.stateful());

  const auto goal = makePose(0.0, 0.0, 0.0);
  EXPECT_TRUE(
    checker.isGoalReached(makePose(0.1, 0.0, 0.0), goal, geometry_msgs::msg::Twist{}));
  // Once latched, a far away pose still reports "reached" until reset().
  EXPECT_TRUE(
    checker.isGoalReached(makePose(5.0, 5.0, 0.0), goal, geometry_msgs::msg::Twist{}));
  checker.reset();
  EXPECT_FALSE(
    checker.isGoalReached(makePose(5.0, 5.0, 0.0), goal, geometry_msgs::msg::Twist{}));
}

TEST_F(GoalCheckerTest, ReportsTolerances)
{
  GoalChecker checker;
  checker.setTolerances(0.3, 0.4);
  geometry_msgs::msg::Pose pose_tolerance;
  geometry_msgs::msg::Twist vel_tolerance;
  ASSERT_TRUE(checker.getTolerances(pose_tolerance, vel_tolerance));

  EXPECT_DOUBLE_EQ(pose_tolerance.position.x, 0.3);
  EXPECT_DOUBLE_EQ(pose_tolerance.position.y, 0.3);
  EXPECT_DOUBLE_EQ(pose_tolerance.orientation.z, 0.4);
  EXPECT_DOUBLE_EQ(vel_tolerance.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(vel_tolerance.angular.z, 0.0);
}

TEST_F(GoalCheckerTest, NegativeTolerancesAreClamped)
{
  GoalChecker checker;
  checker.setTolerances(-1.0, -2.0);
  EXPECT_DOUBLE_EQ(checker.xyTolerance(), 0.0);
  EXPECT_DOUBLE_EQ(checker.yawTolerance(), 0.0);
  // With zero position tolerance, only the exact goal is accepted.
  EXPECT_TRUE(
    checker.isGoalReached(makePose(0.0, 0.0, 0.0), makePose(0.0, 0.0, 0.0),
    geometry_msgs::msg::Twist{}));
  EXPECT_FALSE(
    checker.isGoalReached(makePose(0.001, 0.0, 0.0), makePose(0.0, 0.0, 0.0),
    geometry_msgs::msg::Twist{}));
}

}  // namespace nav2_mppi_planner
