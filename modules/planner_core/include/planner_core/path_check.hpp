#pragma once

#include <cstddef>
#include <limits>
#include <vector>

#include "planner_core/footprint_checker.hpp"
#include "geometry/grid.hpp"
#include "geometry/types.hpp"

namespace planner {

struct PathCheckStats {
  bool valid = true;
  double min_clearance = std::numeric_limits<double>::infinity();
  Point2d worst{0.0, 0.0};
  std::size_t worst_segment = 0;
  std::size_t samples = 0;
  std::size_t violations = 0;
};

// 沿折线按 sample_step 加密采样，逐点用 FootprintChecker 校验机器人轮廓是否无碰，
// 并统计整条路径（含线段中间，而不是只统计顶点）的最小 ESDF 余量。
// field 为空或 checker 未配置时返回 false（无法证明安全，调用方应当回退）。
bool validatePath(const std::vector<Point2d>& path, const EsdfField& field,
                  const FootprintChecker& checker, double sample_step, PathCheckStats* stats);

}
