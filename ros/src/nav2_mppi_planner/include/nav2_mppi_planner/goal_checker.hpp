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

#ifndef NAV2_MPPI_PLANNER__GOAL_CHECKER_HPP_
#define NAV2_MPPI_PLANNER__GOAL_CHECKER_HPP_

#include <memory>
#include <string>

#include "nav2_core/goal_checker.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace nav2_mppi_planner
{

/**
 * @brief Minimal nav2_core::GoalChecker implementation for the MPPI local planner.
 *
 * nav2_mppi_controller's critics accept a GoalChecker pointer and use getTolerances() for
 * "close to the goal" gating; local_planner_nav2 additionally uses isGoalReached() to stop
 * the base. Position tolerance is the primary criterion (matches the legacy planner's
 * `local_planner.goal_tolerance: 0.20`); the yaw check is opt-in via a positive
 * yaw_goal_tolerance so the legacy position-only stop behaviour is preserved by default.
 *
 * Parameters (under the plugin name, e.g. `goal_checker.xy_goal_tolerance`):
 *   - xy_goal_tolerance  [m] default 0.20
 *   - yaw_goal_tolerance [rad] default 0.0 (disabled)
 *   - stateful           bool default false; when true the reached state latches until reset()
 */
class GoalChecker : public nav2_core::GoalChecker
{
public:
  GoalChecker() = default;
  ~GoalChecker() override = default;

  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & plugin_name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void reset() override;

  bool isGoalReached(
    const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity) override;

  bool getTolerances(
    geometry_msgs::msg::Pose & pose_tolerance,
    geometry_msgs::msg::Twist & vel_tolerance) override;

  double xyTolerance() const {return xy_tolerance_;}
  double yawTolerance() const {return yaw_tolerance_;}
  bool stateful() const {return stateful_;}

  /// Test / robot-profile helper: change tolerances without going through ROS params.
  void setTolerances(double xy_tolerance, double yaw_tolerance);

private:
  double xy_tolerance_{0.20};
  double yaw_tolerance_{0.0};
  bool stateful_{false};
  bool reached_{false};
};

}  // namespace nav2_mppi_planner

#endif  // NAV2_MPPI_PLANNER__GOAL_CHECKER_HPP_
