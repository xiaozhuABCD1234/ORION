#include "planner_core/search.hpp"

// nav2 Theta* core (directly instantiable, no lifecycle/plugin needed).
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_theta_star_planner/theta_star.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

namespace planner {

// Window costmap cache. Defined here (opaque in the header) so nav2 headers do
// not leak into every translation unit that includes search.hpp.
struct SearchCache {
  uint64_t version = 0;
  int grid_width = 0;
  int grid_height = 0;
  double resolution = 0.0;
  double origin_x = 0.0;
  double origin_y = 0.0;
  int min_cx = 0;
  int min_cy = 0;
  int max_cx = -1;
  int max_cy = -1;
  bool allow_unknown = true;
  bool dilate_lethal = false;
  std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap;
};

std::shared_ptr<SearchCache> makeSearchCache() { return std::make_shared<SearchCache>(); }

namespace {

constexpr double kTraversalScale = 2.0;  // nav2 default w_traversal_cost

constexpr int kTerminalCheckingInterval = 64;

struct Window {
  int min_cx = 0;
  int min_cy = 0;
  int max_cx = -1;
  int max_cy = -1;

  bool valid() const { return max_cx >= min_cx && max_cy >= min_cy; }
};

long long windowCells(const Window& window) {
  if (!window.valid()) return 0;
  return static_cast<long long>(window.max_cx - window.min_cx + 1) *
         static_cast<long long>(window.max_cy - window.min_cy + 1);
}

// Sub-window around start/goal, clamped to the map. Cells outside stay
// unreachable, which reproduces the previous "out of window == failure"
// semantics. The window extent is capped because nav2 Theta* allocates ~48 B
// of node data per window cell.
bool makeWindow(const GridMap& grid, int sx, int sy, int gx, int gy,
                const SearchOptions& options, Window* window) {
  if (grid.resolution <= 0.0) return false;
  const int max_margin =
      options.region_margin > 0.0
          ? static_cast<int>(std::ceil(options.region_margin / grid.resolution))
          : 0;
  const long long max_cells =
      options.max_window_cells > 0 ? static_cast<long long>(options.max_window_cells)
                                   : std::numeric_limits<long long>::max();
  for (int margin = max_margin; margin >= 0; --margin) {
    Window candidate;
    candidate.min_cx = std::max(0, std::min(sx, gx) - margin);
    candidate.min_cy = std::max(0, std::min(sy, gy) - margin);
    candidate.max_cx = std::min(grid.width - 1, std::max(sx, gx) + margin);
    candidate.max_cy = std::min(grid.height - 1, std::max(sy, gy) + margin);
    if (!candidate.valid()) continue;
    if (windowCells(candidate) <= max_cells || margin == 0) {
      *window = candidate;
      return windowCells(candidate) <= max_cells;
    }
  }
  return false;
}

// Fallback mapping for grids without an environment cost callback: grid.cost is
// a multiplier with 1.0 = free (planner_node encodes occupancy as
// 1 + cost_weight * occupancy / 100).
unsigned char gridCostToNav(const GridMap& grid, int cx, int cy) {
  const float value = grid.costAt(cx, cy);
  if (!(value > 1.0f)) return 0;
  const double scaled = (static_cast<double>(value) - 1.0) * 252.0;
  const int cost = static_cast<int>(std::lround(scaled));
  return static_cast<unsigned char>(std::clamp(cost, 0, kNavCostMaxTraversable));
}

std::shared_ptr<nav2_costmap_2d::Costmap2D> buildWindowCostmap(const GridMap& grid,
                                                               const Window& window,
                                                               const SearchOptions& options) {
  const int width = window.max_cx - window.min_cx + 1;
  const int height = window.max_cy - window.min_cy + 1;
  const double origin_x = grid.origin_x + static_cast<double>(window.min_cx) * grid.resolution;
  const double origin_y = grid.origin_y + static_cast<double>(window.min_cy) * grid.resolution;
  auto costmap = std::make_shared<nav2_costmap_2d::Costmap2D>(
      static_cast<unsigned int>(width), static_cast<unsigned int>(height), grid.resolution,
      origin_x, origin_y, static_cast<unsigned char>(kNavCostLethal));

  for (int cy = window.min_cy; cy <= window.max_cy; ++cy) {
    const int local_y = cy - window.min_cy;
    for (int cx = window.min_cx; cx <= window.max_cx; ++cx) {
      const int local_x = cx - window.min_cx;
      unsigned char cost = kNavCostLethal;
      // nav2 Theta* 的 losCheck 有一个已知缺陷: 水平/垂直视线只要相邻行(列)有一格
      // 空闲, 就允许“擦着”单格障碍穿过。致命区在这里预先膨胀一格, 既是安全裕度,
      // 也避免 Theta* 输出穿墙捷径。生产上 ESDF 的致死带(内切半径)本就远超一格,
      // 因此该膨胀只对纯 occupancy 回退场景生效。
      bool hard_blocked = grid.blockedAt(cx, cy);
      if (!hard_blocked) {
        for (int dy = -1; dy <= 1 && !hard_blocked; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (grid.blockedAt(cx + dx, cy + dy)) {
              hard_blocked = true;
              break;
            }
          }
        }
      }
      if (hard_blocked) {
        cost = static_cast<unsigned char>(kNavCostLethal);
      } else if (grid.unknownAt(cx, cy)) {
        cost = options.allow_unknown ? static_cast<unsigned char>(kNavCostUnknown)
                                     : static_cast<unsigned char>(kNavCostLethal);
      } else {
        int environment_cost = -1;
        if (options.cost_at) {
          double world_x = 0.0;
          double world_y = 0.0;
          grid.cellToWorld(cx, cy, &world_x, &world_y);
          environment_cost = options.cost_at(world_x, world_y);
        }
        if (environment_cost >= 0) {
          // 环境代价与 nav2 同量纲: 254 致命, 255 未知(受 allow_unknown 控制),
          // 0..252 为通行代价。不能把 254/255 截断成 252, 否则 ESDF 的致死带
          // 会退化成“高代价可通行”, Theta* 会贴着/穿过膨胀区取捷径。
          if (environment_cost == kNavCostUnknown) {
            cost = options.allow_unknown ? static_cast<unsigned char>(kNavCostUnknown)
                                         : static_cast<unsigned char>(kNavCostLethal);
          } else if (environment_cost >= kNavCostLethal) {
            cost = static_cast<unsigned char>(kNavCostLethal);
          } else {
            cost = static_cast<unsigned char>(
                std::clamp(environment_cost, 0, kNavCostMaxTraversable));
          }
        } else {
          cost = gridCostToNav(grid, cx, cy);
        }
      }
      costmap->setCost(static_cast<unsigned int>(local_x), static_cast<unsigned int>(local_y),
                       cost);
    }
  }
  if (options.dilate_lethal) {
    // 把致命区按 8 邻域再膨胀一格:nav2 Theta* 的 losCheck 在斜穿/擦角时会漏检
    // 单个栅格,这一圈能挡住“贴着膨胀带走”的捷径,代价是窄缝场景更保守。
    std::vector<unsigned char> lethal(static_cast<size_t>(width) * static_cast<size_t>(height), 0);
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        lethal[static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)] =
            costmap->getCost(static_cast<unsigned int>(x), static_cast<unsigned int>(y)) >=
                    kNavCostLethal ? 1 : 0;
      }
    }
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        if (lethal[static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)] == 0) {
          continue;
        }
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const int nx = x + dx;
            const int ny = y + dy;
            if (nx < 0 || ny < 0 || nx >= width || ny >= height) {
              continue;
            }
            costmap->setCost(static_cast<unsigned int>(nx), static_cast<unsigned int>(ny),
                             static_cast<unsigned char>(kNavCostLethal));
          }
        }
      }
    }
  }
  return costmap;
}

std::shared_ptr<nav2_costmap_2d::Costmap2D> obtainWindowCostmap(const GridMap& grid,
                                                                const Window& window,
                                                                const SearchOptions& options) {
  if (!options.cache) return buildWindowCostmap(grid, window, options);
  SearchCache& cache = *options.cache;
  const bool reusable = cache.costmap && cache.version == options.environment_version &&
                        cache.grid_width == grid.width && cache.grid_height == grid.height &&
                        cache.resolution == grid.resolution &&
                        cache.origin_x == grid.origin_x && cache.origin_y == grid.origin_y &&
                        cache.min_cx == window.min_cx && cache.min_cy == window.min_cy &&
                        cache.max_cx == window.max_cx && cache.max_cy == window.max_cy &&
                        cache.allow_unknown == options.allow_unknown &&
                        cache.dilate_lethal == options.dilate_lethal;
  if (reusable) return cache.costmap;

  cache.costmap = buildWindowCostmap(grid, window, options);
  cache.version = options.environment_version;
  cache.grid_width = grid.width;
  cache.grid_height = grid.height;
  cache.resolution = grid.resolution;
  cache.origin_x = grid.origin_x;
  cache.origin_y = grid.origin_y;
  cache.min_cx = window.min_cx;
  cache.min_cy = window.min_cy;
  cache.max_cx = window.max_cx;
  cache.max_cy = window.max_cy;
  cache.allow_unknown = options.allow_unknown;
  cache.dilate_lethal = options.dilate_lethal;
  return cache.costmap;
}

double polylineLength(const std::vector<Point2d>& points) {
  double total = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) {
    total += std::hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
  }
  return total;
}

SearchResult runThetaStar(const GridMap& grid, const Point2d& start, const Point2d& goal,
                          const SearchOptions& options, const FreeFn& is_free) {
  // The footprint-aware free callback is retained for API compatibility: the
  // environment cost callback used to build the window already encodes the
  // inscribed/inflation radii, and the caller still validates the final path.
  (void)is_free;

  SearchResult result;
  if (grid.empty() || grid.resolution <= 0.0) return result;

  int sx = 0;
  int sy = 0;
  int gx = 0;
  int gy = 0;
  if (!grid.worldToCell(start.x, start.y, &sx, &sy)) return result;
  if (!grid.worldToCell(goal.x, goal.y, &gx, &gy)) return result;

  Window window;
  if (!makeWindow(grid, sx, sy, gx, gy, options, &window)) return result;

  const std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap =
      obtainWindowCostmap(grid, window, options);
  if (!costmap) return result;

  unsigned int window_sx = 0;
  unsigned int window_sy = 0;
  unsigned int window_gx = 0;
  unsigned int window_gy = 0;
  if (!costmap->worldToMap(start.x, start.y, window_sx, window_sy)) return result;
  if (!costmap->worldToMap(goal.x, goal.y, window_gx, window_gy)) return result;

  theta_star::ThetaStar theta;
  theta.costmap_ = costmap.get();
  // setStartAndGoal() uses costmap_->worldToMap(); start/goal are validated
  // above because the library ignores worldToMap() failures.
  theta.w_traversal_cost_ = std::max(0.0, options.cost_weight) * kTraversalScale;
  theta.w_euc_cost_ = 1.0;
  theta.w_heuristic_cost_ = 1.0;
  theta.how_many_corners_ = 8;
  theta.allow_unknown_ = options.allow_unknown;
  theta.terminal_checking_interval_ = kTerminalCheckingInterval;

  geometry_msgs::msg::PoseStamped start_pose;
  start_pose.pose.position.x = start.x;
  start_pose.pose.position.y = start.y;
  start_pose.pose.position.z = 0.0;
  start_pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::PoseStamped goal_pose;
  goal_pose.pose.position.x = goal.x;
  goal_pose.pose.position.y = goal.y;
  goal_pose.pose.position.z = 0.0;
  goal_pose.pose.orientation.w = 1.0;
  theta.setStartAndGoal(start_pose, goal_pose);

  // generatePath() itself does not reject unsafe start/goal cells.
  if (theta.isUnsafeToPlan()) return result;

  const bool has_time_budget = options.time_budget_ms > 0.0;
  const auto begin = std::chrono::steady_clock::now();
  bool time_exceeded = false;
  const auto cancel_checker = [&]() -> bool {
    if (options.max_expansions > 0 && theta.nodes_opened >= options.max_expansions) {
      return true;
    }
    if (has_time_budget) {
      const double elapsed_ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin)
              .count();
      if (elapsed_ms >= options.time_budget_ms) {
        time_exceeded = true;
        return true;
      }
    }
    return false;
  };

  std::vector<coordsW> raw_path;
  bool found = false;
  try {
    found = theta.generatePath(raw_path, cancel_checker);
  } catch (const nav2_core::PlannerCancelled&) {
    found = false;
  } catch (const std::exception&) {
    found = false;
  }
  result.expanded = static_cast<size_t>(std::max(0, theta.nodes_opened));
  result.timed_out = time_exceeded;
  if (!found) return result;

  std::vector<Point2d> path;
  path.reserve(raw_path.size());
  for (const coordsW& point : raw_path) {
    // Theta* often appends the goal twice (last interpolation step); drop
    // consecutive duplicates so the path is a proper polyline.
    if (!path.empty() && std::hypot(point.x - path.back().x, point.y - path.back().y) < 1e-9) {
      continue;
    }
    path.push_back(Point2d{point.x, point.y});
  }
  if (path.empty()) return result;

  result.success = true;
  result.path = std::move(path);
  result.cost = polylineLength(result.path);
  return result;
}

}  // namespace

SearchResult planAStar(const GridMap& grid, const Point2d& start, const Point2d& goal,
                       const SearchOptions& options, const FreeFn& is_free) {
  // nav2 Theta* is the only global search backend now; A* is kept as an alias so
  // existing call sites/config keep working.
  return runThetaStar(grid, start, goal, options, is_free);
}

SearchResult planThetaStar(const GridMap& grid, const Point2d& start, const Point2d& goal,
                           const SearchOptions& options, const FreeFn& is_free) {
  return runThetaStar(grid, start, goal, options, is_free);
}

SearchResult plan(const GridMap& grid, const Point2d& start, const Point2d& goal,
                  const SearchOptions& options, const FreeFn& is_free) {
  return planThetaStar(grid, start, goal, options, is_free);
}

}  // namespace planner
