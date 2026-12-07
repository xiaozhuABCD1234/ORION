#include "geometry/path2d.hpp"

#include "geometry/types.hpp"

#include <cmath>

namespace planner {

void resamplePath(const std::vector<Point2d>& input, double step, std::vector<Point2d>* output) {
  if (output == nullptr) return;
  output->clear();
  if (input.empty()) return;
  if (input.size() == 1 || step <= 1e-6) {
    *output = input;
    return;
  }

  std::vector<double> arc(input.size(), 0.0);
  for (std::size_t i = 1; i < input.size(); ++i) {
    arc[i] = arc[i - 1] + pointDistance(input[i - 1], input[i]);
  }
  const double total = arc.back();
  output->push_back(input.front());
  if (total <= 1e-9) return;

  std::size_t segment = 1;
  for (double s = step; s < total; s += step) {
    while (segment + 1 < input.size() && arc[segment] < s) ++segment;
    const double span = arc[segment] - arc[segment - 1];
    const double ratio = span > 1e-9 ? (s - arc[segment - 1]) / span : 0.0;
    Point2d point;
    point.x = input[segment - 1].x + ratio * (input[segment].x - input[segment - 1].x);
    point.y = input[segment - 1].y + ratio * (input[segment].y - input[segment - 1].y);
    if (pointDistance(point, output->back()) > 1e-6) output->push_back(point);
  }
  if (pointDistance(input.back(), output->back()) > 1e-6) output->push_back(input.back());
}

}
