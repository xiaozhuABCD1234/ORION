#include "planner_core/smoother.hpp"

#include <ceres/ceres.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace planner {

namespace {

using SteadyClock = std::chrono::steady_clock;

// 数据项: sqrt(w) * (P - input), 2 维残差, 1 个 2 维参数块。
class DataCost : public ceres::CostFunction {
 public:
  DataCost(double input_x, double input_y, double sqrt_weight)
      : input_x_(input_x), input_y_(input_y), sqrt_weight_(sqrt_weight) {
    set_num_residuals(2);
    mutable_parameter_block_sizes()->push_back(2);
  }

  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override {
    const double dx = parameters[0][0] - input_x_;
    const double dy = parameters[0][1] - input_y_;
    residuals[0] = sqrt_weight_ * dx;
    residuals[1] = sqrt_weight_ * dy;
    if (jacobians != nullptr && jacobians[0] != nullptr) {
      jacobians[0][0] = sqrt_weight_;
      jacobians[0][1] = 0.0;
      jacobians[0][2] = 0.0;
      jacobians[0][3] = sqrt_weight_;
    }
    return true;
  }

 private:
  double input_x_ = 0.0;
  double input_y_ = 0.0;
  double sqrt_weight_ = 0.0;
};

// 平滑项: sqrt(w) * (P_{i-1} - 2 P_i + P_{i+1}), 2 维残差, 3 个 2 维参数块。
class SmoothCost : public ceres::CostFunction {
 public:
  explicit SmoothCost(double sqrt_weight) : sqrt_weight_(sqrt_weight) {
    set_num_residuals(2);
    for (int i = 0; i < 3; ++i) mutable_parameter_block_sizes()->push_back(2);
  }

  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override {
    residuals[0] = sqrt_weight_ *
                   (parameters[0][0] - 2.0 * parameters[1][0] + parameters[2][0]);
    residuals[1] = sqrt_weight_ *
                   (parameters[0][1] - 2.0 * parameters[1][1] + parameters[2][1]);
    if (jacobians != nullptr) {
      if (jacobians[0] != nullptr) {
        jacobians[0][0] = sqrt_weight_;
        jacobians[0][1] = 0.0;
        jacobians[0][2] = 0.0;
        jacobians[0][3] = sqrt_weight_;
      }
      if (jacobians[1] != nullptr) {
        jacobians[1][0] = -2.0 * sqrt_weight_;
        jacobians[1][1] = 0.0;
        jacobians[1][2] = 0.0;
        jacobians[1][3] = -2.0 * sqrt_weight_;
      }
      if (jacobians[2] != nullptr) {
        jacobians[2][0] = sqrt_weight_;
        jacobians[2][1] = 0.0;
        jacobians[2][2] = 0.0;
        jacobians[2][3] = sqrt_weight_;
      }
    }
    return true;
  }

 private:
  double sqrt_weight_ = 0.0;
};

// 障碍项: sqrt(w) * max(0, target_clearance - d(P)), 1 维残差, 1 个 2 维参数块。
// ESDF 距离是离散场的双线性插值,没有解析的自动微分通道,因此用 ESDF 梯度解析给出
// 雅可比 (d/dP)(target - d) = -grad(d)。
class ObstacleCost : public ceres::CostFunction {
 public:
  ObstacleCost(const DistanceField* field, double target_clearance, double sqrt_weight)
      : field_(field), target_clearance_(target_clearance), sqrt_weight_(sqrt_weight) {
    set_num_residuals(1);
    mutable_parameter_block_sizes()->push_back(2);
  }

  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override {
    const double x = parameters[0][0];
    const double y = parameters[0][1];
    double clearance = target_clearance_;
    if (field_ != nullptr && !field_->empty()) clearance = field_->distance(x, y);
    const double gap = target_clearance_ - clearance;
    if (gap <= 0.0) {
      residuals[0] = 0.0;
      if (jacobians != nullptr && jacobians[0] != nullptr) {
        jacobians[0][0] = 0.0;
        jacobians[0][1] = 0.0;
      }
      return true;
    }
    residuals[0] = sqrt_weight_ * gap;
    if (jacobians != nullptr && jacobians[0] != nullptr) {
      double gradient_x = 0.0;
      double gradient_y = 0.0;
      if (field_ != nullptr) field_->gradient(x, y, &gradient_x, &gradient_y);
      jacobians[0][0] = -sqrt_weight_ * gradient_x;
      jacobians[0][1] = -sqrt_weight_ * gradient_y;
    }
    return true;
  }

 private:
  const DistanceField* field_ = nullptr;
  double target_clearance_ = 0.0;
  double sqrt_weight_ = 0.0;
};

// 时间预算终止: Ceres 的 max_solver_time_in_seconds 只在迭代间粗略生效, 且
// budget<=0 时需要“跑一轮即停”的旧语义, 用迭代回调精确实现。
class TimeLimitCallback : public ceres::IterationCallback {
 public:
  TimeLimitCallback(SteadyClock::time_point begin, double budget_ms, bool* limited_by_time)
      : begin_(begin), budget_ms_(budget_ms), limited_by_time_(limited_by_time) {}

  ceres::CallbackReturnType operator()(const ceres::IterationSummary&) override {
    if (budget_ms_ <= 0.0) {
      *limited_by_time_ = true;
      return ceres::SOLVER_TERMINATE_SUCCESSFULLY;
    }
    const double elapsed_ms =
        std::chrono::duration<double, std::milli>(SteadyClock::now() - begin_).count();
    if (elapsed_ms >= budget_ms_) {
      *limited_by_time_ = true;
      return ceres::SOLVER_TERMINATE_SUCCESSFULLY;
    }
    return ceres::SOLVER_CONTINUE;
  }

 private:
  SteadyClock::time_point begin_;
  double budget_ms_ = 0.0;
  bool* limited_by_time_ = nullptr;
};


}  // namespace

bool smoothPath(const std::vector<Point2d>& input, const DistanceField& field,
                const SmootherParams& params, std::vector<Point2d>* output,
                SmootherStats* stats) {
  if (output == nullptr) return false;
  SmootherStats local_stats;
  local_stats.used_field = !field.empty();
  const std::size_t count = input.size();
  if (count < 3) {
    *output = input;
    if (stats != nullptr) *stats = local_stats;
    return false;
  }

  const auto begin = SteadyClock::now();
  const bool use_field = !field.empty();
  const double obstacle_target = params.min_clearance + std::max(0.0, params.obstacle_margin);
  const double sqrt_w_data = std::sqrt(std::max(0.0, params.w_data));
  const double sqrt_w_smooth = std::sqrt(std::max(0.0, params.w_smooth));
  const double sqrt_w_obstacle = std::sqrt(std::max(0.0, params.w_obstacle));
  const int max_iterations =
      std::max(1, params.iterations) * std::max(1, params.refinement);

  std::vector<double> state(count * 2);
  for (std::size_t i = 0; i < count; ++i) {
    state[2 * i] = input[i].x;
    state[2 * i + 1] = input[i].y;
  }

  ceres::Problem problem;
  problem.AddParameterBlock(&state[0], 2);
  problem.SetParameterBlockConstant(&state[0]);
  problem.AddParameterBlock(&state[2 * (count - 1)], 2);
  problem.SetParameterBlockConstant(&state[2 * (count - 1)]);
  // 数据项对端点也加(参数被固定,不产生额外自由度),保持三项残差结构与旧实现一致。
  problem.AddResidualBlock(new DataCost(input.front().x, input.front().y, sqrt_w_data), nullptr,
                           &state[0]);
  problem.AddResidualBlock(
      new DataCost(input.back().x, input.back().y, sqrt_w_data), nullptr,
      &state[2 * (count - 1)]);

  for (std::size_t i = 1; i + 1 < count; ++i) {
    problem.AddParameterBlock(&state[2 * i], 2);
    problem.AddResidualBlock(new DataCost(input[i].x, input[i].y, sqrt_w_data), nullptr,
                             &state[2 * i]);
    problem.AddResidualBlock(new SmoothCost(sqrt_w_smooth), nullptr, &state[2 * (i - 1)],
                             &state[2 * i], &state[2 * (i + 1)]);
    if (use_field) {
      problem.AddResidualBlock(
          new ObstacleCost(&field, obstacle_target, sqrt_w_obstacle), nullptr, &state[2 * i]);
    }
  }

  ceres::Solver::Options options;
  options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  options.sparse_linear_algebra_library_type = ceres::SUITE_SPARSE;
  options.max_num_iterations = max_iterations;
  options.function_tolerance = std::max(1e-12, params.tolerance);
  options.gradient_tolerance = 1e-12;
  options.parameter_tolerance = 1e-12;
  options.minimizer_progress_to_stdout = false;
  options.logging_type = ceres::SILENT;
  options.num_threads = 1;
  options.max_num_consecutive_invalid_steps = 10;
  const double budget_ms = std::max(0.0, params.time_budget_ms);
  // 旧实现里 time_budget_ms 是“下界”语义: budget<=0 也要先跑一轮再停,不能直接跳过求解。
  if (budget_ms > 0.0) options.max_solver_time_in_seconds = budget_ms / 1000.0;
  TimeLimitCallback time_limit(begin, budget_ms, &local_stats.limited_by_time);
  options.callbacks.push_back(&time_limit);
  options.update_state_every_iteration = false;

  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);

  bool solution_usable = summary.IsSolutionUsable();
  for (std::size_t i = 0; i < count && solution_usable; ++i) {
    if (!std::isfinite(state[2 * i]) || !std::isfinite(state[2 * i + 1])) solution_usable = false;
  }

  std::vector<Point2d> work = input;
  if (solution_usable) {
    for (std::size_t i = 0; i < count; ++i) {
      work[i].x = state[2 * i];
      work[i].y = state[2 * i + 1];
    }
  }
  // 端点不动(固定参数块理论上保证,防御性再写一次)。
  work.front() = input.front();
  work.back() = input.back();
  local_stats.iterations = static_cast<int>(summary.iterations.size());

  double max_deviation = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    max_deviation = std::max(max_deviation, pointDistance(work[i], input[i]));
  }
  double min_clearance = std::numeric_limits<double>::infinity();
  if (use_field) {
    for (std::size_t i = 1; i + 1 < count; ++i) {
      min_clearance = std::min(min_clearance, field.distance(work[i].x, work[i].y));
    }
    if (!std::isfinite(min_clearance)) min_clearance = 0.0;
  }

  // 段级余量:顶点都在安全距离外、中间线段却贴墙/穿墙的情况只有按段采样才能发现
  // (实测穿墙路径的顶点余量报 0.500 m,极具误导性)。
  double min_segment_clearance = std::numeric_limits<double>::infinity();
  if (use_field) {
    const double spacing = std::max(0.02, 0.5 * field.resolution());
    for (std::size_t i = 0; i + 1 < count; ++i) {
      const double dx = work[i + 1].x - work[i].x;
      const double dy = work[i + 1].y - work[i].y;
      const double length = std::hypot(dx, dy);
      const int steps = std::max(1, static_cast<int>(std::ceil(length / spacing)));
      for (int k = 0; k <= steps; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(steps);
        min_segment_clearance =
            std::min(min_segment_clearance,
                     field.distance(work[i].x + t * dx, work[i].y + t * dy));
      }
    }
    if (!std::isfinite(min_segment_clearance)) min_segment_clearance = 0.0;
  }
  local_stats.max_deviation = max_deviation;
  local_stats.min_clearance = use_field ? min_clearance : 0.0;
  local_stats.min_segment_clearance = use_field ? min_segment_clearance : 0.0;
  // 障碍项是软约束:最终仍没达到 min_clearance 说明优化被障碍“顶住”了。
  local_stats.limited_by_collision =
      use_field && min_clearance + 1e-6 < std::max(0.0, params.min_clearance);

  *output = std::move(work);
  if (stats != nullptr) *stats = local_stats;
  return true;
}

}  // namespace planner
