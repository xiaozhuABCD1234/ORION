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
#include <vector>

#include "mppi_core/trajectory_utils.hpp"

namespace nav2_mppi_planner
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

std_msgs::msg::Header makeHeader()
{
  std_msgs::msg::Header header;
  header.frame_id = "map";
  header.stamp.sec = 12;
  header.stamp.nanosec = 34;
  return header;
}

nav_msgs::msg::Path makePath(const std::vector<std::pair<double, double>> & points)
{
  nav_msgs::msg::Path path;
  path.header = makeHeader();
  for (const auto & point : points) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = point.first;
    pose.pose.position.y = point.second;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  return path;
}

double yawOf(const nav_msgs::msg::Path & path, const std::size_t index)
{
  const auto & q = path.poses[index].pose.orientation;
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

TEST(TrajectoryUtils, NormalizesAngles)
{
  EXPECT_NEAR(normalizeAngle(0.0), 0.0, 1e-12);
  EXPECT_NEAR(normalizeAngle(kPi + 0.1), -kPi + 0.1, 1e-9);
  EXPECT_NEAR(normalizeAngle(-kPi - 0.1), kPi - 0.1, 1e-9);
  // atan2(sin, cos) maps odd multiples of pi to +pi; the sign is not observable for
  // angular distances, so only the magnitude is checked here.
  EXPECT_NEAR(std::fabs(normalizeAngle(3.0 * kPi)), kPi, 1e-9);
  EXPECT_TRUE(std::isfinite(normalizeAngle(std::nan(""))));

  EXPECT_NEAR(shortestAngularDistance(0.0, kPi / 2.0), kPi / 2.0, 1e-12);
  EXPECT_NEAR(shortestAngularDistance(kPi / 2.0, 0.0), -kPi / 2.0, 1e-12);
  EXPECT_NEAR(shortestAngularDistance(3.0, -3.0), 2.0 * kPi - 6.0, 1e-9);
}

TEST(TrajectoryUtils, FillsPathYawsFromGeometry)
{
  auto path = makePath({{0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0}});
  fillPathYaws(path);
  for (std::size_t i = 0; i < path.poses.size(); ++i) {
    EXPECT_NEAR(yawOf(path, i), 0.0, 1e-9) << "index " << i;
  }

  path = makePath({{0.0, 0.0}, {0.0, 1.0}, {0.0, 2.0}});
  fillPathYaws(path);
  EXPECT_NEAR(yawOf(path, 0), kPi / 2.0, 1e-9);
  EXPECT_NEAR(yawOf(path, 2), kPi / 2.0, 1e-9);

  // The terminal point must carry the last segment direction (GoalAngleCritic input).
  path = makePath({{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}});
  fillPathYaws(path);
  EXPECT_NEAR(yawOf(path, 0), 0.0, 1e-9);
  EXPECT_NEAR(yawOf(path, 1), kPi / 2.0, 1e-9);
  EXPECT_NEAR(yawOf(path, 2), kPi / 2.0, 1e-9);
}

TEST(TrajectoryUtils, FillsPathYawsWithDuplicatePoints)
{
  auto path = makePath({{0.0, 0.0}, {0.0, 0.0}, {1.0, 0.0}, {1.0, 0.0}});
  fillPathYaws(path);
  for (std::size_t i = 0; i < path.poses.size(); ++i) {
    EXPECT_TRUE(std::isfinite(yawOf(path, i)));
  }
  EXPECT_NEAR(yawOf(path, 3), 0.0, 1e-9);

  auto single = makePath({{0.0, 0.0}});
  fillPathYaws(single);
  EXPECT_NEAR(yawOf(single, 0), 0.0, 1e-9);

  nav_msgs::msg::Path empty;
  fillPathYaws(empty);
  EXPECT_TRUE(empty.poses.empty());
}

TEST(TrajectoryUtils, BuildsLocalTrajectory)
{
  const auto header = makeHeader();
  const std::vector<TrajectoryPoint> points = {
    {0.00, 0.0, 0.0},
    {0.05, 0.0, 0.0},
    {0.10, 0.0, 0.0},
  };
  const auto message = makeLocalTrajectory(points, 0.05, header);

  ASSERT_EQ(message.poses.size(), points.size());
  ASSERT_EQ(message.linear_velocity.size(), points.size());
  ASSERT_EQ(message.angular_velocity.size(), points.size());
  EXPECT_EQ(message.header.frame_id, "map");
  EXPECT_EQ(message.header.stamp.sec, 12);
  for (std::size_t i = 0; i < points.size(); ++i) {
    EXPECT_DOUBLE_EQ(message.poses[i].x, points[i].x);
    EXPECT_DOUBLE_EQ(message.poses[i].y, points[i].y);
    EXPECT_DOUBLE_EQ(message.poses[i].theta, points[i].yaw);
    EXPECT_NEAR(message.linear_velocity[i], 1.0, 1e-9);
    EXPECT_NEAR(message.angular_velocity[i], 0.0, 1e-9);
  }
}

TEST(TrajectoryUtils, BuildsAngularVelocityFromYaw)
{
  const std::vector<TrajectoryPoint> points = {
    {0.0, 0.0, 0.0},
    {0.0, 0.0, 0.1},
    {0.0, 0.0, 0.2},
  };
  const auto message = makeLocalTrajectory(points, 0.05, makeHeader());
  ASSERT_EQ(message.angular_velocity.size(), points.size());
  for (const double angular : message.angular_velocity) {
    EXPECT_NEAR(angular, 2.0, 1e-9);
  }
  for (const double linear : message.linear_velocity) {
    EXPECT_NEAR(linear, 0.0, 1e-9);
  }
}

TEST(TrajectoryUtils, EmptyAndDegenerateTrajectories)
{
  const auto empty = makeLocalTrajectory({}, 0.05, makeHeader());
  EXPECT_TRUE(empty.poses.empty());
  EXPECT_TRUE(empty.linear_velocity.empty());
  EXPECT_TRUE(empty.angular_velocity.empty());
  EXPECT_EQ(empty.header.frame_id, "map");

  // A zero model_dt must not produce inf/NaN velocities.
  const std::vector<TrajectoryPoint> points = {{0.0, 0.0, 0.0}, {0.05, 0.0, 0.0}};
  const auto degenerate = makeLocalTrajectory(points, 0.0, makeHeader());
  for (const double value : degenerate.linear_velocity) {
    EXPECT_TRUE(std::isfinite(value));
  }
  for (const double value : degenerate.angular_velocity) {
    EXPECT_TRUE(std::isfinite(value));
  }
}

TEST(TrajectoryUtils, TwistHelpers)
{
  const auto twist = makeTwistStamped(1.0, -2.0, 3.0, "base_footprint", makeHeader().stamp);
  EXPECT_EQ(twist.header.frame_id, "base_footprint");
  EXPECT_DOUBLE_EQ(twist.twist.linear.x, 1.0);
  EXPECT_DOUBLE_EQ(twist.twist.linear.y, -2.0);
  EXPECT_DOUBLE_EQ(twist.twist.angular.z, 3.0);

  const auto sanitized =
    makeTwistStamped(std::nan(""), std::nan(""), std::nan(""), "base_footprint",
                     makeHeader().stamp);
  EXPECT_DOUBLE_EQ(sanitized.twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(sanitized.twist.linear.y, 0.0);
  EXPECT_DOUBLE_EQ(sanitized.twist.angular.z, 0.0);

  geometry_msgs::msg::Twist raw;
  raw.linear.x = 5.0;
  raw.linear.y = -5.0;
  raw.angular.z = 5.0;
  clampTwist(raw, 0.8, 0.5, 1.2);
  EXPECT_DOUBLE_EQ(raw.linear.x, 0.8);
  EXPECT_DOUBLE_EQ(raw.linear.y, -0.5);
  EXPECT_DOUBLE_EQ(raw.angular.z, 1.2);
}

}  // namespace nav2_mppi_planner
