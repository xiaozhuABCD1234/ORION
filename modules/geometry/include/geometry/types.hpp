#pragma once

#include <cmath>

#include "geometry/grid.hpp"

namespace planner {

inline double pointDistance(const Point2d& a, const Point2d& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

}
