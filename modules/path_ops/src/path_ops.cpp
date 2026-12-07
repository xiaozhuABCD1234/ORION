#include "path_ops/path_ops.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace path_ops {

double normalizeAngle(const double angle) {
  if (!std::isfinite(angle)) return 0.0;
  return std::atan2(std::sin(angle), std::cos(angle));
}

double shortestAngularDistance(const double from, const double to) {
  return normalizeAngle(to - from);
}

double pathLength(const std::vector<Pose2d>& path) {
  double length = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    length += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
  }
  return length;
}

PathWindow selectWindow(const std::vector<Pose2d>& path, const Pose2d& robot,
                        const std::size_t backtrack, const double tail_length) {
  if (path.empty()) return PathWindow{};

  std::size_t nearest = 0;
  double best = std::numeric_limits<double>::max();
  for (std::size_t i = 0; i < path.size(); ++i) {
    const double dx = path[i].x - robot.x;
    const double dy = path[i].y - robot.y;
    const double squared = dx * dx + dy * dy;
    if (squared < best) {
      best = squared;
      nearest = i;
    }
  }

  const std::size_t max_start = path.size() >= 2 ? path.size() - 2 : 0;
  std::size_t begin = nearest > backtrack ? nearest - backtrack : 0;
  begin = std::min(begin, max_start);
  std::size_t end = begin + 1;
  double accumulated = 0.0;
  const double minimum_tail = std::max(1.0, tail_length);
  for (std::size_t i = begin + 1; i < path.size(); ++i) {
    accumulated += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
    end = i + 1;
    if (accumulated >= minimum_tail && i + 1 < path.size()) break;
  }
  return PathWindow{begin, end};
}

bool reachedGoal(const Pose2d& query, const Pose2d& goal, const double xy_tolerance,
                 const double yaw_tolerance) {
  if (std::hypot(query.x - goal.x, query.y - goal.y) > std::max(0.0, xy_tolerance)) {
    return false;
  }
  if (yaw_tolerance > 0.0 &&
      std::fabs(shortestAngularDistance(query.yaw, goal.yaw)) > yaw_tolerance) {
    return false;
  }
  return true;
}

}  // namespace path_ops
