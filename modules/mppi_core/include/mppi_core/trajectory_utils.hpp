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

#ifndef NAV2_MPPI_PLANNER__TRAJECTORY_UTILS_HPP_
#define NAV2_MPPI_PLANNER__TRAJECTORY_UTILS_HPP_

#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "robot_control/msg/local_trajectory.hpp"
#include "std_msgs/msg/header.hpp"

#include "path_ops/path_ops.hpp"

namespace nav2_mppi_planner
{

/// One point of the map-frame trajectory returned by mppi::Optimizer::getOptimizedTrajectory().
struct TrajectoryPoint
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

/// Normalise an angle to (-pi, pi].
inline double normalizeAngle(double angle)
{
  return path_ops::normalizeAngle(angle);
}

/// Shortest signed angular distance from `from` to `to`, normalised to (-pi, pi].
inline double shortestAngularDistance(double from, double to)
{
  return path_ops::shortestAngularDistance(from, to);
}

/**
 * @brief Fill every pose orientation of a path from its geometry.
 *
 * The global planner publishes orientation.w = 1 for all poses (yaw 0), which would make
 * nav2_mppi_controller's GoalAngleCritic / PathAngleCritic see a bogus constant path
 * orientation. For every point except the last, yaw is the direction towards the next
 * distinct point; the last point reuses the final segment direction so the terminal goal
 * heading points along the path. Consecutive duplicate points are skipped.
 */
void fillPathYaws(nav_msgs::msg::Path & path);

/**
 * @brief Convert an optimiser trajectory into robot_control/LocalTrajectory.
 *
 * Per-point linear velocity is |p[i+1] - p[i]| / model_dt (the last point reuses the final
 * segment), per-point angular velocity is the shortest yaw difference / model_dt. The
 * result is finite even for degenerate (duplicate) trajectories. Empty input yields a
 * message with the header set and empty arrays, which downstream consumers interpret as
 * "stop / trajectory invalid" while keeping the header contract.
 */
robot_control::msg::LocalTrajectory makeLocalTrajectory(
  const std::vector<TrajectoryPoint> & points, double model_dt,
  const std_msgs::msg::Header & header);

/// Build a TwistStamped with the given frame id / stamp.
geometry_msgs::msg::TwistStamped makeTwistStamped(
  double vx, double vy, double wz, const std::string & frame_id,
  const builtin_interfaces::msg::Time & stamp);

/// Clamp each axis independently and zero any non-finite component.
void clampTwist(
  geometry_msgs::msg::Twist & twist, double max_vx, double max_vy, double max_wz);

}  // namespace nav2_mppi_planner

#endif  // NAV2_MPPI_PLANNER__TRAJECTORY_UTILS_HPP_
