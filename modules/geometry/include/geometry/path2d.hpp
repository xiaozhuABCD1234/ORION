#pragma once

#include <vector>

#include "geometry/grid.hpp"

namespace planner {

// 把任意折线按弧长等距重采样，供平滑器/逐段足迹校验使用（planner_node 用）。
void resamplePath(const std::vector<Point2d>& input, double step, std::vector<Point2d>* output);

}
