#pragma once

#include <cstddef>
#include <vector>

namespace path_ops {

struct Pose2d {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

// Normalize to (-pi, pi]; non-finite input yields 0.
double normalizeAngle(double angle);

// Shortest signed angular distance from `from` to `to`.
double shortestAngularDistance(double from, double to);

double pathLength(const std::vector<Pose2d>& path);

// Half-open index range [begin, end) after selecting a lookahead window.
struct PathWindow {
  std::size_t begin = 0;
  std::size_t end = 0;
};

// Pick the nearest path point, back off by `backtrack` points, then extend the
// window by arc length until `tail_length` metres (minimum 1 m) is reached.
// The result is suitable for a local controller that only needs the next few
// metres of a global path.
PathWindow selectWindow(const std::vector<Pose2d>& path, const Pose2d& robot,
                        std::size_t backtrack, double tail_length);

// XY tolerance always applies; yaw_tolerance <= 0 disables the heading check.
bool reachedGoal(const Pose2d& query, const Pose2d& goal, double xy_tolerance,
                 double yaw_tolerance);

}  // namespace path_ops
