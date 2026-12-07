#pragma once

#include <vector>

#include "planner_core/distance_field.hpp"
#include "geometry/types.hpp"

namespace planner {

// Ceres 最小二乘平滑参数。残差项与旧梯度下降实现一一对应:
//   数据项   sqrt(w_data)   * (P_i - input_i)
//   平滑项   sqrt(w_smooth) * (P_{i-1} - 2 P_i + P_{i+1})
//   障碍项   sqrt(w_obstacle) * max(0, repulsion_distance - d(P_i))
// 其中 repulsion_distance = min_clearance + obstacle_margin, d 为 ESDF 距离。
// alpha / max_step 保留用于配置兼容:它们只影响旧版逐次迭代的步长,不影响
// 最小二乘问题的最优解本身(三个权重同时缩放不改变解)。
struct SmootherParams {
  int iterations = 600;
  double tolerance = 5.0e-4;
  double w_data = 0.25;
  double w_smooth = 0.40;
  double w_obstacle = 0.60;
  double alpha = 0.60;
  double max_step = 0.05;
  double min_clearance = 0.22;
  double obstacle_margin = 0.15;
  double time_budget_ms = 100.0;
  int refinement = 1;
};

struct SmootherStats {
  int iterations = 0;
  double max_deviation = 0.0;
  double min_clearance = 0.0;
  // 逐段采样得到的真实最小余量(含端点附近)。min_clearance 只统计可移动的顶点,
  // 会漏掉“顶点都在安全距离外、线段中间却穿墙”的情况。
  double min_segment_clearance = 0.0;
  bool limited_by_time = false;
  bool limited_by_collision = false;
  bool used_field = false;
};

// 输入/输出长度一致且首尾点固定;count < 3 时返回 false 且 output = input。
// time_budget_ms <= 0 时保留旧语义:只跑一轮迭代即停止并置 limited_by_time。
bool smoothPath(const std::vector<Point2d>& input, const DistanceField& field,
                const SmootherParams& params, std::vector<Point2d>* output, SmootherStats* stats);

}
