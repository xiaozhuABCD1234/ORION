#include "robot_model/footprint.hpp"

#include <boost/geometry.hpp>
#include <boost/geometry/geometries/geometries.hpp>
#include <boost/geometry/strategies/buffer.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace robot_model {
namespace {

namespace bg = boost::geometry;

// 外环统一用 CCW(clockwise=false)+ closed 的多边形模型,与接口约定(CCW、首尾不重复)一致。
using BgPoint = bg::model::d2::point_xy<double>;
using BgPolygon = bg::model::polygon<BgPoint, false, true>;
using BgMultiPolygon = bg::model::multi_polygon<BgPolygon>;

double norm(double x, double y) { return std::hypot(x, y); }

double segmentDistance(double ax, double ay, double bx, double by) {
  const double dx = bx - ax;
  const double dy = by - ay;
  const double length2 = dx * dx + dy * dy;
  if (length2 <= 1e-12) return norm(ax, ay);
  double t = -(ax * dx + ay * dy) / length2;
  t = std::min(1.0, std::max(0.0, t));
  return norm(ax + t * dx, ay + t * dy);
}

// 有符号面积(shoelace):>0 为 CCW。polygonArea() 改由 bg::area 提供(恒非负),
// 因此环方向归一化还需要这个局部 helper。
double signedArea(const std::vector<Point2>& points) {
  if (points.size() < 3) return 0.0;
  double sum = 0.0;
  for (size_t i = 0; i < points.size(); ++i) {
    const Point2& a = points[i];
    const Point2& b = points[(i + 1) % points.size()];
    sum += a[0] * b[1] - b[0] * a[1];
  }
  return 0.5 * sum;
}

BgPolygon toBoostPolygon(const std::vector<Point2>& points) {
  BgPolygon polygon;
  for (const Point2& point : points) {
    bg::append(polygon.outer(), BgPoint(point[0], point[1]));
  }
  // 闭合外环并把方向纠正为 CCW;空环/不足 3 点时 corrections 无意义。
  if (polygon.outer().size() >= 3) bg::correct(polygon);
  return polygon;
}

// BG 的 buffer 输出会保留每条 buffer 片段的端点,直边/尖角处因此出现共线冗余点。
// 删掉严格共线的中间点,让输出顶点序列更接近旧实现的“角点序列”。
std::vector<Point2> removeCollinear(const std::vector<Point2>& points) {
  if (points.size() < 3) return points;
  std::vector<Point2> result;
  result.reserve(points.size());
  const size_t count = points.size();
  for (size_t i = 0; i < count; ++i) {
    const Point2& previous = points[(i + count - 1) % count];
    const Point2& current = points[i];
    const Point2& next = points[(i + 1) % count];
    const double dx = next[0] - previous[0];
    const double dy = next[1] - previous[1];
    const double baseline = norm(dx, dy);
    if (baseline < 1e-12) continue;  // 重复点
    const double cross = (current[0] - previous[0]) * dy - (current[1] - previous[1]) * dx;
    const double dot = (current[0] - previous[0]) * (next[0] - current[0]) +
                       (current[1] - previous[1]) * (next[1] - current[1]);
    if (dot > 0.0 && std::abs(cross) / baseline <= 1e-9) continue;  // 共线中间点
    result.push_back(current);
  }
  return result.size() >= 3 ? result : points;
}

std::vector<Point2> fromBoostRing(const BgPolygon::ring_type& ring) {
  std::vector<Point2> points;
  points.reserve(ring.size());
  for (const BgPoint& point : ring) {
    points.push_back({bg::get<0>(point), bg::get<1>(point)});
  }
  // BG 的 closed ring 首尾重复,接口约定首尾不重复。
  if (points.size() >= 2 && points.front()[0] == points.back()[0] &&
      points.front()[1] == points.back()[1]) {
    points.pop_back();
  }
  return points;
}

// 用 Boost.Geometry 的 symmetric buffer + miter join 做多边形外扩:
// 矩形/直角保持尖角(与旧版“相邻平移边求交”一致),凹多边形也能正确处理。
std::vector<Point2> offsetPolygon(const std::vector<Point2>& points, double padding) {
  if (points.size() < 3) return points;
  const BgPolygon input = toBoostPolygon(points);
  BgMultiPolygon output;
  const bg::strategy::buffer::distance_symmetric<double> distance_strategy(padding);
  const bg::strategy::buffer::side_straight side_strategy;
  const bg::strategy::buffer::join_miter join_strategy;
  const bg::strategy::buffer::end_flat end_strategy;
  const bg::strategy::buffer::point_circle point_strategy;
  bg::buffer(input, output, distance_strategy, side_strategy, join_strategy, end_strategy,
             point_strategy);
  if (output.empty()) return {};

  // 正常情况下外扩仍是单个多边形;若出现碎片,取面积最大的一个。
  size_t best = 0;
  double best_area = -1.0;
  for (size_t index = 0; index < output.size(); ++index) {
    const double area = std::abs(bg::area(output[index]));
    if (area > best_area) {
      best_area = area;
      best = index;
    }
  }
  std::vector<Point2> result = fromBoostRing(output[best].outer());
  result = removeCollinear(result);
  if (signedArea(result) < 0.0) std::reverse(result.begin(), result.end());
  return result;
}

}  // namespace

double polygonArea(const std::vector<Point2>& polygon) {
  if (polygon.size() < 3) return 0.0;
  return std::abs(bg::area(toBoostPolygon(polygon)));
}

Footprint makeFootprint(const FootprintParams& params) {
  Footprint footprint;
  if (params.points.size() < 3) return footprint;
  for (const Point2& point : params.points) {
    if (!std::isfinite(point[0]) || !std::isfinite(point[1])) return footprint;
  }

  std::vector<Point2> points = params.points;
  if (signedArea(points) < 0.0) std::reverse(points.begin(), points.end());
  // 退化(面积为 0)的多边形不做外扩:buffer 会把点/线膨胀成有效多边形,
  // 而旧实现下这类 footprint 应保持 invalid。
  if (params.padding > 0.0 && std::isfinite(params.padding) &&
      std::abs(signedArea(points)) > 1e-6) {
    points = offsetPolygon(points, params.padding);
    if (points.size() < 3) return footprint;
  }
  for (const Point2& point : points) {
    if (!std::isfinite(point[0]) || !std::isfinite(point[1])) return footprint;
  }

  footprint.points = points;
  footprint.circumscribed_radius = 0.0;
  footprint.inscribed_radius = std::numeric_limits<double>::max();
  bool has_segment = false;
  for (size_t i = 0; i < points.size(); ++i) {
    const Point2& a = points[i];
    const Point2& b = points[(i + 1) % points.size()];
    footprint.circumscribed_radius = std::max(footprint.circumscribed_radius, norm(a[0], a[1]));
    footprint.circumscribed_radius = std::max(footprint.circumscribed_radius, norm(b[0], b[1]));
    if (norm(b[0] - a[0], b[1] - a[1]) <= 1e-9) continue;
    footprint.inscribed_radius =
        std::min(footprint.inscribed_radius, segmentDistance(a[0], a[1], b[0], b[1]));
    has_segment = true;
  }
  if (!has_segment) footprint.inscribed_radius = 0.0;
  footprint.inscribed_radius = std::max(0.0, footprint.inscribed_radius);
  footprint.valid = has_segment && polygonArea(points) > 1e-6 &&
                    std::isfinite(footprint.inscribed_radius) &&
                    std::isfinite(footprint.circumscribed_radius);
  return footprint;
}

std::vector<Point2> transformPolygon(const std::vector<Point2>& points, double x, double y,
                                     double yaw) {
  const double cosine = std::cos(yaw);
  const double sine = std::sin(yaw);
  std::vector<Point2> result;
  result.reserve(points.size());
  for (const Point2& point : points) {
    result.push_back({x + cosine * point[0] - sine * point[1],
                      y + sine * point[0] + cosine * point[1]});
  }
  return result;
}

bool pointInPolygon(const std::vector<Point2>& polygon, double x, double y) {
  if (polygon.size() < 3) return false;
  return bg::within(BgPoint(x, y), toBoostPolygon(polygon));
}

std::vector<Point2> sampleFootprint(const Footprint& footprint, double x, double y, double yaw,
                                    double step) {
  std::vector<Point2> samples;
  if (!footprint.valid) return samples;
  const double spacing = std::max(0.01, step);
  const std::vector<Point2> world = transformPolygon(footprint.points, x, y, yaw);
  samples = world;

  for (size_t i = 0; i < world.size(); ++i) {
    const Point2& a = world[i];
    const Point2& b = world[(i + 1) % world.size()];
    const double length = norm(b[0] - a[0], b[1] - a[1]);
    const int count = static_cast<int>(std::ceil(length / spacing));
    for (int k = 1; k < count; ++k) {
      const double t = static_cast<double>(k) / static_cast<double>(count);
      samples.push_back({a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])});
    }
  }

  double min_x = footprint.points[0][0];
  double max_x = footprint.points[0][0];
  double min_y = footprint.points[0][1];
  double max_y = footprint.points[0][1];
  for (const Point2& point : footprint.points) {
    min_x = std::min(min_x, point[0]);
    max_x = std::max(max_x, point[0]);
    min_y = std::min(min_y, point[1]);
    max_y = std::max(max_y, point[1]);
  }

  const double cosine = std::cos(yaw);
  const double sine = std::sin(yaw);
  for (double bx = min_x; bx <= max_x + 1e-9; bx += spacing) {
    for (double by = min_y; by <= max_y + 1e-9; by += spacing) {
      if (norm(bx, by) <= footprint.inscribed_radius) continue;
      if (!pointInPolygon(footprint.points, bx, by)) continue;
      samples.push_back({x + cosine * bx - sine * by, y + sine * bx + cosine * by});
    }
  }
  return samples;
}

}
