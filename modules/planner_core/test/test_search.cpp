#include "planner_core/search.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <vector>

using planner::GridMap;
using planner::Point2d;
using planner::SearchOptions;

namespace {

GridMap makeGrid(int width, int height, double resolution = 0.1, double origin_x = 0.0,
                 double origin_y = 0.0) {
  GridMap grid;
  grid.width = width;
  grid.height = height;
  grid.resolution = resolution;
  grid.origin_x = origin_x;
  grid.origin_y = origin_y;
  const size_t total = static_cast<size_t>(width) * static_cast<size_t>(height);
  grid.cost.assign(total, 1.0f);
  grid.blocked.assign(total, 0);
  grid.unknown.assign(total, 0);
  return grid;
}

void blockRect(GridMap* grid, int x0, int y0, int x1, int y1) {
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      if (grid->inside(x, y)) grid->blocked[grid->index(x, y)] = 1;
    }
  }
}

Point2d cellCenter(const GridMap& grid, int cx, int cy) {
  Point2d point;
  grid.cellToWorld(cx, cy, &point.x, &point.y);
  return point;
}

planner::FreeFn alwaysFree() {
  return [](double, double, double) { return true; };
}

SearchOptions defaultOptions() {
  SearchOptions options;
  options.cost_weight = 1.0;
  options.max_expansions = 300000;
  options.time_budget_ms = 1000.0;
  options.region_margin = 15.0;
  return options;
}

double pathLength(const std::vector<Point2d>& path) {
  double length = 0.0;
  for (size_t i = 1; i < path.size(); ++i) {
    length += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
  }
  return length;
}

// 与旧实现的 bresenham 同样的格点连通性检查: 路径线段落进任何 blocked 格即视为穿过障碍。
bool lineOfSightCells(const GridMap& grid, const Point2d& from, const Point2d& to) {
  int x0 = 0;
  int y0 = 0;
  int x1 = 0;
  int y1 = 0;
  if (!grid.worldToCell(from.x, from.y, &x0, &y0)) return false;
  if (!grid.worldToCell(to.x, to.y, &x1, &y1)) return false;
  int dx = std::abs(x1 - x0);
  int dy = std::abs(y1 - y0);
  const int sx = x0 < x1 ? 1 : -1;
  const int sy = y0 < y1 ? 1 : -1;
  int error = dx - dy;
  int guard = 0;
  while (guard++ < 100000) {
    if (grid.blockedAt(x0, y0)) return false;
    if (x0 == x1 && y0 == y1) return true;
    const int doubled = 2 * error;
    if (doubled > -dy) {
      error -= dy;
      x0 += sx;
    }
    if (doubled < dx) {
      error += dx;
      y0 += sy;
    }
  }
  return false;
}

bool pathClear(const GridMap& grid, const std::vector<Point2d>& path) {
  for (size_t i = 0; i < path.size(); ++i) {
    int cx = 0;
    int cy = 0;
    if (!grid.worldToCell(path[i].x, path[i].y, &cx, &cy) || grid.blockedAt(cx, cy)) return false;
    if (i + 1 < path.size() && !lineOfSightCells(grid, path[i], path[i + 1])) return false;
  }
  return true;
}

// 竖直墙, 中间留 y 方向的门缝(门缝可通行); 用来验证绕墙与门洞语义。
void addDoorWall(GridMap* grid, int wall_x, int gap_y0, int gap_y1) {
  for (int y = 0; y < grid->height; ++y) {
    if (y >= gap_y0 && y <= gap_y1) continue;
    blockRect(grid, wall_x, y, wall_x, y);
  }
}

}  // namespace

TEST(SearchTest, PlansAroundWall) {
  GridMap grid = makeGrid(60, 60);
  // 墙从 y=0.5 m 到 y=5.5 m, 上下各留 0.5 m 的通道。
  blockRect(&grid, 30, 5, 30, 55);
  const Point2d start = cellCenter(grid, 5, 5);
  const Point2d goal = cellCenter(grid, 50, 5);
  const planner::SearchResult result =
      planner::planThetaStar(grid, start, goal, defaultOptions(), alwaysFree());

  ASSERT_TRUE(result.success);
  EXPECT_FALSE(result.timed_out);
  EXPECT_GT(result.expanded, 0u);
  ASSERT_GE(result.path.size(), 2u);
  EXPECT_LT(std::hypot(result.path.front().x - start.x, result.path.front().y - start.y), 0.08);
  EXPECT_LT(std::hypot(result.path.back().x - goal.x, result.path.back().y - goal.y), 0.08);
  EXPECT_TRUE(pathClear(grid, result.path));
  // 必须绕行,不能是直线。
  EXPECT_GT(pathLength(result.path), 2.0 + std::hypot(goal.x - start.x, goal.y - start.y) * 0.2);
  EXPECT_NEAR(result.cost, pathLength(result.path), 1e-9);
}

TEST(SearchTest, FailsWhenWallFullyBlocks) {
  GridMap grid = makeGrid(60, 60);
  blockRect(&grid, 30, 0, 30, 59);
  const planner::SearchResult result =
      planner::plan(grid, cellCenter(grid, 5, 30), cellCenter(grid, 50, 30), defaultOptions(),
                    alwaysFree());
  EXPECT_FALSE(result.success);
  EXPECT_FALSE(result.timed_out);
}

TEST(SearchTest, FailsWhenGoalEnclosed) {
  GridMap grid = makeGrid(80, 80);
  blockRect(&grid, 40, 40, 44, 44);
  blockRect(&grid, 40, 40, 40, 44);
  blockRect(&grid, 44, 40, 44, 44);
  blockRect(&grid, 40, 40, 44, 40);
  blockRect(&grid, 40, 44, 44, 44);
  const planner::SearchResult result =
      planner::plan(grid, cellCenter(grid, 5, 5), cellCenter(grid, 42, 42), defaultOptions(),
                    alwaysFree());
  EXPECT_FALSE(result.success);
}

TEST(SearchTest, FailsWhenStartInObstacle) {
  GridMap grid = makeGrid(40, 40);
  blockRect(&grid, 5, 5, 5, 5);
  const planner::SearchResult result =
      planner::planThetaStar(grid, cellCenter(grid, 5, 5), cellCenter(grid, 30, 30),
                             defaultOptions(), alwaysFree());
  EXPECT_FALSE(result.success);
}

TEST(SearchTest, FailsWhenGoalInObstacle) {
  GridMap grid = makeGrid(40, 40);
  blockRect(&grid, 30, 30, 30, 30);
  const planner::SearchResult result =
      planner::planThetaStar(grid, cellCenter(grid, 5, 5), cellCenter(grid, 30, 30),
                             defaultOptions(), alwaysFree());
  EXPECT_FALSE(result.success);
}

TEST(SearchTest, TimeoutIsReportedWithoutCrash) {
  GridMap grid = makeGrid(400, 400, 0.05);
  SearchOptions options = defaultOptions();
  options.time_budget_ms = 1e-9;
  const planner::SearchResult result =
      planner::planThetaStar(grid, cellCenter(grid, 2, 2), cellCenter(grid, 397, 397), options,
                             alwaysFree());
  EXPECT_FALSE(result.success);
  EXPECT_TRUE(result.timed_out);
}

TEST(SearchTest, ExpansionLimitStopsSearch) {
  GridMap grid = makeGrid(400, 400, 0.05);
  SearchOptions options = defaultOptions();
  options.max_expansions = 16;
  options.time_budget_ms = 1000.0;
  const planner::SearchResult result =
      planner::planThetaStar(grid, cellCenter(grid, 2, 2), cellCenter(grid, 397, 397), options,
                             alwaysFree());
  EXPECT_FALSE(result.success);
  EXPECT_FALSE(result.timed_out);
}

TEST(SearchTest, DoorGapWithFiniteCostIsPassable) {
  GridMap grid = makeGrid(60, 60);
  addDoorWall(&grid, 30, 27, 32);
  // 门缝中心代价 120: 可通行但被罚(线性衰减区中段)。
  for (int y = 27; y <= 32; ++y) {
    grid.cost[grid.index(30, y)] = 1.0f + 120.0f / 252.0f;
  }
  SearchOptions options = defaultOptions();
  options.cost_weight = 2.0;
  const planner::SearchResult result =
      planner::plan(grid, cellCenter(grid, 5, 30), cellCenter(grid, 50, 30), options,
                    alwaysFree());
  ASSERT_TRUE(result.success);
  EXPECT_TRUE(pathClear(grid, result.path));
  // 只能从门缝过: 路径必须在 x=3.0 m 附近穿越。
  bool crosses_door = false;
  for (const Point2d& point : result.path) {
    if (std::abs(point.x - 3.05) < 0.2 && point.y > 2.6 && point.y < 3.4) crosses_door = true;
  }
  EXPECT_TRUE(crosses_door);
}

// 环境代价回调(生产上就是 planner_node 的 ESDF->nav2 cost 映射)必须按量纲生效:
// 254 是致命, 不能被截断成 252, 否则 ESDF 致死带会退化为“可通行的高代价”。
TEST(SearchTest, EnvironmentCostLethalBlocksDoor) {
  GridMap grid = makeGrid(60, 60);
  addDoorWall(&grid, 30, 27, 32);  // 门缝在 occupancy 上是空闲的
  SearchOptions options = defaultOptions();
  options.cost_at = [](double, double) { return planner::kNavCostLethal; };
  const planner::SearchResult result =
      planner::plan(grid, cellCenter(grid, 5, 30), cellCenter(grid, 50, 30), options,
                    alwaysFree());
  EXPECT_FALSE(result.success);
}

TEST(SearchTest, EnvironmentCostFiniteCostAllowsDoor) {
  GridMap grid = makeGrid(60, 60);
  addDoorWall(&grid, 30, 27, 32);
  SearchOptions options = defaultOptions();
  // 门缝中心 0.45 m 余量 -> 约 120 (见 test_cost_field)。
  options.cost_at = [](double, double) { return 120; };
  const planner::SearchResult result =
      planner::plan(grid, cellCenter(grid, 5, 30), cellCenter(grid, 50, 30), options,
                    alwaysFree());
  ASSERT_TRUE(result.success);
  EXPECT_TRUE(pathClear(grid, result.path));
  bool crosses_door = false;
  for (const Point2d& point : result.path) {
    if (std::abs(point.x - 3.05) < 0.2 && point.y > 2.6 && point.y < 3.4) crosses_door = true;
  }
  EXPECT_TRUE(crosses_door);
}

TEST(SearchTest, EnvironmentCostUnknownRespectsAllowUnknown) {
  GridMap grid = makeGrid(40, 40);
  const Point2d start = cellCenter(grid, 2, 2);
  const Point2d goal = cellCenter(grid, 35, 35);

  SearchOptions allow = defaultOptions();
  allow.allow_unknown = true;
  allow.cost_at = [](double, double) { return planner::kNavCostUnknown; };
  EXPECT_TRUE(planner::plan(grid, start, goal, allow, alwaysFree()).success);

  SearchOptions forbid = defaultOptions();
  forbid.allow_unknown = false;
  forbid.cost_at = [](double, double) { return planner::kNavCostUnknown; };
  EXPECT_FALSE(planner::plan(grid, start, goal, forbid, alwaysFree()).success);
}

TEST(SearchTest, DoorGapLethalIsBlocked) {
  GridMap grid = makeGrid(60, 60);
  addDoorWall(&grid, 30, 27, 32);
  for (int y = 27; y <= 32; ++y) grid.blocked[grid.index(30, y)] = 1;
  const planner::SearchResult result =
      planner::plan(grid, cellCenter(grid, 5, 30), cellCenter(grid, 50, 30), defaultOptions(),
                    alwaysFree());
  EXPECT_FALSE(result.success);
}

TEST(SearchTest, CostFieldMakesDetourCheaper) {
  GridMap grid = makeGrid(120, 80);
  // 高代价带(252): 上下不接边,可以绕行。
  for (int x = 55; x <= 64; ++x) {
    for (int y = 10; y <= 69; ++y) {
      grid.cost[grid.index(x, y)] = 1.0f + 252.0f / 252.0f;
    }
  }
  SearchOptions options = defaultOptions();
  options.cost_weight = 5.0;
  const planner::SearchResult result =
      planner::plan(grid, cellCenter(grid, 5, 40), cellCenter(grid, 115, 40), options,
                    alwaysFree());
  ASSERT_TRUE(result.success);
  EXPECT_TRUE(pathClear(grid, result.path));
  // 直穿 10 m; 绕行必须付出额外距离,但回避了 10 格 x 高代价。
  EXPECT_GT(pathLength(result.path), 12.0);
}

TEST(SearchTest, UnknownCellsRespectAllowUnknown) {
  GridMap grid = makeGrid(40, 40);
  for (size_t i = 0; i < grid.unknown.size(); ++i) grid.unknown[i] = 1;
  const Point2d start = cellCenter(grid, 2, 2);
  const Point2d goal = cellCenter(grid, 35, 35);

  SearchOptions allow = defaultOptions();
  allow.allow_unknown = true;
  EXPECT_TRUE(planner::plan(grid, start, goal, allow, alwaysFree()).success);

  SearchOptions forbid = defaultOptions();
  forbid.allow_unknown = false;
  const planner::SearchResult blocked = planner::plan(grid, start, goal, forbid, alwaysFree());
  EXPECT_FALSE(blocked.success);
}

TEST(SearchTest, NegativeMapOriginUsesWorldCoordinates) {
  GridMap grid = makeGrid(80, 60, 0.1, -3.0, -4.0);
  const Point2d start = cellCenter(grid, 5, 5);
  const Point2d goal = cellCenter(grid, 70, 50);
  const planner::SearchResult result =
      planner::planThetaStar(grid, start, goal, defaultOptions(), alwaysFree());
  ASSERT_TRUE(result.success);
  EXPECT_LT(std::hypot(result.path.front().x - start.x, result.path.front().y - start.y), 0.08);
  EXPECT_LT(std::hypot(result.path.back().x - goal.x, result.path.back().y - goal.y), 0.08);
  for (const Point2d& point : result.path) {
    int cx = 0;
    int cy = 0;
    EXPECT_TRUE(grid.worldToCell(point.x, point.y, &cx, &cy));
  }
}

TEST(SearchTest, StartEqualsGoal) {
  GridMap grid = makeGrid(20, 20);
  const Point2d point = cellCenter(grid, 10, 10);
  const planner::SearchResult result =
      planner::planThetaStar(grid, point, point, defaultOptions(), alwaysFree());
  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.path.size(), 1u);
  EXPECT_NEAR(result.cost, 0.0, 1e-9);
}

TEST(SearchTest, WindowCacheReusesCostmap) {
  GridMap grid = makeGrid(80, 80);
  blockRect(&grid, 40, 0, 40, 30);
  std::shared_ptr<planner::SearchCache> cache = planner::makeSearchCache();
  SearchOptions options = defaultOptions();
  options.cache = cache;
  options.environment_version = 7;
  const planner::SearchResult first =
      planner::plan(grid, cellCenter(grid, 5, 5), cellCenter(grid, 75, 5), options, alwaysFree());
  const planner::SearchResult second =
      planner::plan(grid, cellCenter(grid, 5, 5), cellCenter(grid, 75, 5), options, alwaysFree());
  ASSERT_TRUE(first.success);
  ASSERT_TRUE(second.success);
  EXPECT_EQ(first.path.size(), second.path.size());
  EXPECT_NEAR(first.cost, second.cost, 1e-9);

  // 环境版本变化必须重建缓存,但结果仍应正确。
  options.environment_version = 8;
  const planner::SearchResult third =
      planner::plan(grid, cellCenter(grid, 5, 5), cellCenter(grid, 75, 5), options, alwaysFree());
  ASSERT_TRUE(third.success);
}

TEST(SearchTest, PlanAStarAliasBehavesLikeThetaStar) {
  GridMap grid = makeGrid(40, 40);
  const Point2d start = cellCenter(grid, 2, 2);
  const Point2d goal = cellCenter(grid, 35, 30);
  const planner::SearchResult theta =
      planner::planThetaStar(grid, start, goal, defaultOptions(), alwaysFree());
  const planner::SearchResult astar =
      planner::planAStar(grid, start, goal, defaultOptions(), alwaysFree());
  ASSERT_TRUE(theta.success);
  ASSERT_TRUE(astar.success);
  EXPECT_NEAR(theta.cost, astar.cost, 1e-9);
}

// “致命区再膨胀一圈”的保守重搜:只有 1 格宽的可通行缝隙,膨胀后应判定不可达。
// 同时覆盖 SearchCache 的 dilate_lethal 复用条件(不同模式不能复用同一份窗口代价地图)。
TEST(SearchTest, DilateLethalClosesSingleCellCorridorAndInvalidatesCache) {
  GridMap grid = makeGrid(50, 40);
  const planner::CostAtFn cost = [&grid](double x, double y) -> int {
    int cx = 0;
    int cy = 0;
    if (!grid.worldToCell(x, y, &cx, &cy)) return 254;
    // x >= 20 且不在 y=19 这一行的格子都是致命区,只留 1 格宽缝隙。
    if (cx >= 20 && cy != 19) return 254;
    return 0;
  };
  SearchOptions options = defaultOptions();
  options.cost_at = cost;
  options.cache = planner::makeSearchCache();
  options.environment_version = 11;

  const Point2d start = cellCenter(grid, 5, 19);
  const Point2d goal = cellCenter(grid, 45, 19);
  const planner::SearchResult normal = planner::plan(grid, start, goal, options, alwaysFree());
  ASSERT_TRUE(normal.success);

  options.dilate_lethal = true;
  const planner::SearchResult dilated = planner::plan(grid, start, goal, options, alwaysFree());
  EXPECT_FALSE(dilated.success);
}
