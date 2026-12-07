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

#include "mppi_core/trajectory_utils.hpp"

#include <algorithm>
#include <cmath>

namespace nav2_mppi_planner
{

namespace
{
constexpr double kPointEpsilon = 1e-6;
constexpr double kPi = 3.14159265358979323846;
}  // namespace

void fillPathYaws(nav_msgs::msg::Path & path)
{
  auto & poses = path.poses;
  const std::size_t count = poses.size();
  if (count == 0) {
    return;
  }

  // yaw[i] = direction towards the next distinct point; trailing points (and paths made of
  // duplicated points) reuse the last valid segment direction. The final path point therefore
  // carries the heading of the last segment, which is what GoalAngleCritic needs.
  double last_yaw = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    for (std::size_t j = i + 1; j < count; ++j) {
      const double dx = poses[j].pose.position.x - poses[i].pose.position.x;
      const double dy = poses[j].pose.position.y - poses[i].pose.position.y;
      if (std::hypot(dx, dy) > kPointEpsilon) {
        last_yaw = std::atan2(dy, dx);
        break;
      }
    }
    poses[i].pose.orientation.x = 0.0;
    poses[i].pose.orientation.y = 0.0;
    poses[i].pose.orientation.z = std::sin(0.5 * last_yaw);
    poses[i].pose.orientation.w = std::cos(0.5 * last_yaw);
  }
}

robot_control::msg::LocalTrajectory makeLocalTrajectory(
  const std::vector<TrajectoryPoint> & points, const double model_dt,
  const std_msgs::msg::Header & header)
{
  robot_control::msg::LocalTrajectory message;
  message.header = header;

  if (points.size() < 2) {
    return message;
  }

  const double dt = model_dt > 1e-6 ? model_dt : 0.05;
  const std::size_t count = points.size();
  message.poses.resize(count);
  message.linear_velocity.resize(count);
  message.angular_velocity.resize(count);

  for (std::size_t i = 0; i < count; ++i) {
    std::size_t from = i;
    std::size_t to = i + 1;
    if (to >= count) {
      from = count - 2;
      to = count - 1;
    }
    const double dx = points[to].x - points[from].x;
    const double dy = points[to].y - points[from].y;
    const double dyaw = shortestAngularDistance(points[from].yaw, points[to].yaw);

    double linear = std::hypot(dx, dy) / dt;
    double angular = dyaw / dt;
    if (!std::isfinite(linear)) {
      linear = 0.0;
    }
    if (!std::isfinite(angular)) {
      angular = 0.0;
    }

    message.poses[i].x = points[i].x;
    message.poses[i].y = points[i].y;
    message.poses[i].theta = points[i].yaw;
    message.linear_velocity[i] = linear;
    message.angular_velocity[i] = angular;
  }

  return message;
}

geometry_msgs::msg::TwistStamped makeTwistStamped(
  const double vx, const double vy, const double wz, const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp)
{
  geometry_msgs::msg::TwistStamped message;
  message.header.stamp = stamp;
  message.header.frame_id = frame_id;
  message.twist.linear.x = std::isfinite(vx) ? vx : 0.0;
  message.twist.linear.y = std::isfinite(vy) ? vy : 0.0;
  message.twist.angular.z = std::isfinite(wz) ? wz : 0.0;
  return message;
}

void clampTwist(
  geometry_msgs::msg::Twist & twist, const double max_vx, const double max_vy,
  const double max_wz)
{
  const double vx = std::isfinite(twist.linear.x) ? twist.linear.x : 0.0;
  const double vy = std::isfinite(twist.linear.y) ? twist.linear.y : 0.0;
  const double wz = std::isfinite(twist.angular.z) ? twist.angular.z : 0.0;

  twist.linear.x = std::clamp(vx, -std::fabs(max_vx), std::fabs(max_vx));
  twist.linear.y = std::clamp(vy, -std::fabs(max_vy), std::fabs(max_vy));
  twist.angular.z = std::clamp(wz, -std::fabs(max_wz), std::fabs(max_wz));
}

}  // namespace nav2_mppi_planner
