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

#include "nav2_mppi_planner/goal_checker.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "nav2_util/node_utils.hpp"
#include "tf2/utils.h"

#include "mppi_core/trajectory_utils.hpp"
#include "path_ops/path_ops.hpp"

namespace nav2_mppi_planner
{

void GoalChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & plugin_name,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> /*costmap_ros*/)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("GoalChecker: parent node expired during initialize");
  }

  const std::string prefix = plugin_name.empty() ? "" : plugin_name + ".";
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "xy_goal_tolerance", rclcpp::ParameterValue(0.20));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "yaw_goal_tolerance", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(
    node, prefix + "stateful", rclcpp::ParameterValue(false));

  node->get_parameter(prefix + "xy_goal_tolerance", xy_tolerance_);
  node->get_parameter(prefix + "yaw_goal_tolerance", yaw_tolerance_);
  node->get_parameter(prefix + "stateful", stateful_);

  if (xy_tolerance_ < 0.0) {
    RCLCPP_WARN(
      node->get_logger(), "GoalChecker: negative xy_goal_tolerance %.3f, clamping to 0",
      xy_tolerance_);
    xy_tolerance_ = 0.0;
  }
  if (yaw_tolerance_ < 0.0) {
    RCLCPP_WARN(
      node->get_logger(), "GoalChecker: negative yaw_goal_tolerance %.3f, clamping to 0",
      yaw_tolerance_);
    yaw_tolerance_ = 0.0;
  }

  reached_ = false;
  RCLCPP_INFO(
    node->get_logger(), "GoalChecker[%s]: xy=%.3f m yaw=%.3f rad stateful=%s",
    plugin_name.c_str(), xy_tolerance_, yaw_tolerance_, stateful_ ? "true" : "false");
}

void GoalChecker::reset()
{
  reached_ = false;
}

void GoalChecker::setTolerances(const double xy_tolerance, const double yaw_tolerance)
{
  xy_tolerance_ = std::max(0.0, xy_tolerance);
  yaw_tolerance_ = std::max(0.0, yaw_tolerance);
  reached_ = false;
}

bool GoalChecker::isGoalReached(
  const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
  const geometry_msgs::msg::Twist & /*velocity*/)
{
  if (stateful_ && reached_) {
    return true;
  }

  const path_ops::Pose2d query{
    query_pose.position.x, query_pose.position.y, tf2::getYaw(query_pose.orientation)};
  const path_ops::Pose2d goal{
    goal_pose.position.x, goal_pose.position.y, tf2::getYaw(goal_pose.orientation)};
  if (!path_ops::reachedGoal(query, goal, xy_tolerance_, yaw_tolerance_)) {
    return false;
  }

  if (stateful_) {
    reached_ = true;
  }
  return true;
}

bool GoalChecker::getTolerances(
  geometry_msgs::msg::Pose & pose_tolerance, geometry_msgs::msg::Twist & vel_tolerance)
{
  pose_tolerance = geometry_msgs::msg::Pose{};
  pose_tolerance.position.x = xy_tolerance_;
  pose_tolerance.position.y = xy_tolerance_;
  pose_tolerance.orientation.z = yaw_tolerance_;

  vel_tolerance = geometry_msgs::msg::Twist{};
  return true;
}

}  // namespace nav2_mppi_planner
