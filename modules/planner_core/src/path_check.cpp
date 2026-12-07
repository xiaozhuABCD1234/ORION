#include "planner_core/path_check.hpp"

#include <algorithm>
#include <cmath>

namespace planner {

namespace {

Point2d pointAtArc(const std::vector<Point2d>& path, const std::vector<double>& arc, double s) {
  if (path.empty()) return Point2d{};
  if (s <= 0.0) return path.front();
  if (s >= arc.back()) return path.back();
  const auto iterator = std::lower_bound(arc.begin(), arc.end(), s);
  const std::size_t high = static_cast<std::size_t>(iterator - arc.begin());
  if (high == 0 || high >= path.size()) return path.back();
  const std::size_t low = high - 1;
  const double span = arc[high] - arc[low];
  const double ratio = span > 1e-9 ? (s - arc[low]) / span : 0.0;
  Point2d point;
  point.x = path[low].x + ratio * (path[high].x - path[low].x);
  point.y = path[low].y + ratio * (path[high].y - path[low].y);
  return point;
}

}

bool validatePath(const std::vector<Point2d>& path, const EsdfField& field,
                  const FootprintChecker& checker, double sample_step, PathCheckStats* stats) {
  PathCheckStats local;
  const double requested_step = sample_step > 1e-3 ? sample_step : 0.05;
  const double step = std::max(0.02, std::min(requested_step, 0.10));

  if (path.size() < 2 || field.empty() || !checker.valid()) {
    local.valid = false;
    if (stats != nullptr) *stats = local;
    return false;
  }

  std::vector<double> arc(path.size(), 0.0);
  for (std::size_t i = 1; i < path.size(); ++i) {
    arc[i] = arc[i - 1] + pointDistance(path[i - 1], path[i]);
  }
  // 姿态用 0.2 m 窗口的切线,而不是单段方向:短段(尤其平滑后端点附近)
  // 的方向抖动会把机器人轮廓“甩”进旁边的墙里,产生误判。
  const double yaw_window = 0.10;

  bool valid = true;
  double worst = std::numeric_limits<double>::infinity();
  Point2d worst_point = path.front();
  std::size_t worst_segment = 0;
  std::size_t samples = 0;
  std::size_t violations = 0;

  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    const double dx = path[i + 1].x - path[i].x;
    const double dy = path[i + 1].y - path[i].y;
    const double length = std::hypot(dx, dy);
    if (length < 1e-9) continue;
    const int count = std::max(1, static_cast<int>(std::ceil(length / step)));
    for (int k = 0; k <= count; ++k) {
      const double t = static_cast<double>(k) / static_cast<double>(count);
      const double s = arc[i] + t * length;
      const double x = path[i].x + t * dx;
      const double y = path[i].y + t * dy;
      const Point2d behind = pointAtArc(path, arc, s - yaw_window);
      const Point2d ahead = pointAtArc(path, arc, s + yaw_window);
      const double tangent = std::atan2(ahead.y - behind.y, ahead.x - behind.x);
      const double clearance = static_cast<double>(field.at(x, y));
      ++samples;
      if (clearance < worst) {
        worst = clearance;
        worst_point.x = x;
        worst_point.y = y;
        worst_segment = i;
      }
      if (!checker.freeAt(field, x, y, tangent)) {
        ++violations;
        valid = false;
      }
    }
  }

  local.valid = valid;
  local.min_clearance = samples > 0 ? worst : 0.0;
  local.worst = worst_point;
  local.worst_segment = worst_segment;
  local.samples = samples;
  local.violations = violations;
  if (stats != nullptr) *stats = local;
  return valid;
}

}
