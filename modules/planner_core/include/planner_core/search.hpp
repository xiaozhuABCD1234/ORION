#pragma once

#include "geometry/cost_field.hpp"
#include "geometry/grid.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace planner {

// Optional environment cost source used to build the search window costmap.
// Returns 0..252 for traversable cells, 254 for lethal and 255 for unknown,
// or a negative value when no environment data is available for that point
// (the grid occupancy cost is used as fallback).
using CostAtFn = std::function<int(double x, double y)>;

// Reusable search scratch memory: the last window costmap is cached here so a
// 1 Hz replan over (nearly) the same start/goal does not rebuild it. The cache
// is invalidated by environment_version (bumped by the node whenever the cost
// grid, ESDF or footprint configuration changes).
struct SearchCache;

std::shared_ptr<SearchCache> makeSearchCache();

struct SearchOptions {
  // Kept for config compatibility. Both planAStar() and planThetaStar() run the
  // same nav2 Theta* implementation; this flag is accepted but not used.
  bool angle_search = true;
  bool allow_unknown = true;
  // Scales the Theta* traversal-cost weight (nav2 default w_traversal_cost=2.0
  // is used at cost_weight == 1.0).
  double cost_weight = 1.0;
  int max_expansions = 300000;
  // Kept for config compatibility; window costmap resolution is the grid
  // resolution, so this no longer controls path sampling.
  double sample_step = 0.0;
  double time_budget_ms = 500.0;
  // Half-width (m) of the sub-window around start/goal. Cells outside the
  // window are treated as unreachable ("out of window == failure").
  double region_margin = 15.0;
  // Upper bound on the window size; pathological long-range goals get a reduced
  // margin (bounded memory for the Theta* node arrays).
  int max_window_cells = 1500000;
  // nav2 Theta* 的 losCheck 对擦角/单格漏检,输出路径会擦进 ESDF 致命带,随后被
  // validatePath 拒绝。置 true 时把窗口代价地图的致命区再膨胀一圈(1 格),用于
  // “首次搜索成功但轮廓校验失败”后的保守重搜;不改变常规搜索行为。
  bool dilate_lethal = false;
  CostAtFn cost_at;
  std::shared_ptr<SearchCache> cache;
  uint64_t environment_version = 0;
};

struct SearchResult {
  bool success = false;
  bool timed_out = false;
  double cost = 0.0;
  size_t expanded = 0;
  std::vector<Point2d> path;
};

using FreeFn = std::function<bool(double, double, double)>;

// Theta* (nav2_theta_star_planner) over a margin-limited sub-window of `grid`.
// `is_free` is accepted for API compatibility with the previous octile A*/
// Theta* implementation; footprint safety is enforced by the ESDF-derived
// costmap (collision.* parameters) plus the caller's path validation.
SearchResult planAStar(const GridMap& grid, const Point2d& start, const Point2d& goal,
                       const SearchOptions& options, const FreeFn& is_free);

SearchResult planThetaStar(const GridMap& grid, const Point2d& start, const Point2d& goal,
                           const SearchOptions& options, const FreeFn& is_free);

SearchResult plan(const GridMap& grid, const Point2d& start, const Point2d& goal,
                  const SearchOptions& options, const FreeFn& is_free);

}
