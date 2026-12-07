#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <vector>

#include "planner_core/distance_field.hpp"
#include "planner_core/footprint_checker.hpp"
#include "geometry/path2d.hpp"
#include "planner_core/path_check.hpp"
#include "planner_core/smoother.hpp"

namespace {

using planner::Point2d;

// 场景:一条 4 m 长的墙(x=0, y∈[-2,2]) + 北侧横墙(y=3.6),两墙之间是可通行的缝。
// 起点在墙东侧,终点在墙西侧,合法路径必须绕过墙的北端。
struct Scene {
  planner::EsdfField esdf;
  planner::DistanceField field;
  planner::FootprintChecker checker;
};

Scene makeScene() {
  const double resolution = 0.05;
  const int width = 160;
  const int height = 160;
  const double origin_x = -4.0;
  const double origin_y = -4.0;

  std::vector<Point2d> obstacles;
  for (double y = -2.0; y <= 2.0001; y += resolution) obstacles.push_back({0.0, y});
  for (double x = -3.0; x <= 3.0001; x += resolution) obstacles.push_back({x, 3.6});

  std::vector<float> data(static_cast<std::size_t>(width) * height, 5.0f);
  for (int cy = 0; cy < height; ++cy) {
    for (int cx = 0; cx < width; ++cx) {
      const double x = origin_x + (cx + 0.5) * resolution;
      const double y = origin_y + (cy + 0.5) * resolution;
      double best = 5.0;
      for (const Point2d& obstacle : obstacles) {
        best = std::min(best, std::hypot(obstacle.x - x, obstacle.y - y));
      }
      data[static_cast<std::size_t>(cy) * width + static_cast<std::size_t>(cx)] =
          static_cast<float>(best);
    }
  }

  Scene scene;
  scene.esdf.width = width;
  scene.esdf.height = height;
  scene.esdf.resolution = resolution;
  scene.esdf.origin_x = origin_x;
  scene.esdf.origin_y = origin_y;
  scene.esdf.max_distance = 5.0f;
  scene.esdf.data = data;
  scene.field.update(data, width, height, resolution, origin_x, origin_y, 5.0);

  // 与 robot.yaml 一致的 AGV 轮廓(0.50 x 0.44 + 0.02 padding)。
  robot_model::FootprintParams params;
  params.padding = 0.02;
  params.points = {{0.17, -0.22}, {0.17, 0.22}, {-0.33, 0.22}, {-0.33, -0.22}};
  scene.checker.configure(robot_model::makeFootprint(params), 0.05, 0.05);
  return scene;
}

// Theta* 的真实输出:只有 4 个拐点,相邻点距离 1~2 m。
std::vector<Point2d> sparseThetaPath() {
  return {{1.5, 1.5}, {0.9, 2.8}, {-0.9, 2.8}, {-1.5, -0.5}};
}

planner::SmootherParams tighterParams() {
  planner::SmootherParams params;
  params.iterations = 600;
  params.tolerance = 0.0005;
  params.w_data = 0.25;
  params.w_smooth = 0.40;
  params.w_obstacle = 0.60;
  params.alpha = 0.60;
  params.max_step = 0.05;
  params.min_clearance = 0.30;
  params.obstacle_margin = 0.05;
  params.time_budget_ms = 200.0;
  params.refinement = 1;
  return params;
}

}

TEST(PathCheck, AcceptsRawThetaPath) {
  const Scene scene = makeScene();
  planner::PathCheckStats stats;
  ASSERT_TRUE(planner::validatePath(sparseThetaPath(), scene.esdf, scene.checker, 0.05, &stats));
  EXPECT_EQ(stats.violations, 0u);
  EXPECT_GT(stats.min_clearance, 0.5);
}

TEST(PathCheck, RejectsStraightLineThroughWall) {
  const Scene scene = makeScene();
  const std::vector<Point2d> through_wall{{1.5, 1.5}, {-1.5, -0.5}};
  planner::PathCheckStats stats;
  EXPECT_FALSE(planner::validatePath(through_wall, scene.esdf, scene.checker, 0.05, &stats));
  EXPECT_GT(stats.violations, 0u);
  EXPECT_LT(stats.min_clearance, 0.2);
}

// 回归:直接把稀疏 Theta* 路径交给 smoothPath,Laplacian 项会把绕行抹成穿墙捷径。
// 这是 2026-11-28 实车/仿真“顶墙”事故的直接原因,必须在平滑前加密。
TEST(PathCheck, SparsePathSmoothingCrossesTheWall) {
  const Scene scene = makeScene();
  std::vector<Point2d> smoothed;
  planner::SmootherStats stats;
  ASSERT_TRUE(
      planner::smoothPath(sparseThetaPath(), scene.field, tighterParams(), &smoothed, &stats));
  planner::PathCheckStats check;
  EXPECT_FALSE(planner::validatePath(smoothed, scene.esdf, scene.checker, 0.05, &check))
      << "稀疏路径直接平滑应当穿墙;若这里通过,说明回归场景已失效";
  EXPECT_GT(check.violations, 0u);
  EXPECT_LT(check.min_clearance, 0.2);
  // 段级余量统计必须能暴露问题(只统计顶点会误报 0.5 m 安全)。
  EXPECT_LT(stats.min_segment_clearance, 0.2);
}

// 修复后的流程:先按 step 加密,再平滑,最后逐段轮廓校验。
TEST(PathCheck, DensifyThenSmoothStaysClear) {
  const Scene scene = makeScene();
  std::vector<Point2d> dense;
  planner::resamplePath(sparseThetaPath(), 0.05, &dense);
  ASSERT_GT(dense.size(), 100u);

  std::vector<Point2d> smoothed;
  planner::SmootherStats stats;
  ASSERT_TRUE(planner::smoothPath(dense, scene.field, tighterParams(), &smoothed, &stats));

  planner::PathCheckStats check;
  EXPECT_TRUE(planner::validatePath(smoothed, scene.esdf, scene.checker, 0.05, &check));
  EXPECT_EQ(check.violations, 0u);
  EXPECT_GT(check.min_clearance, 0.5);
  EXPECT_LT(stats.max_deviation, 0.10);
  // 平滑后仍应绕行(长度不能短于穿墙直线太多)
  double length = 0.0;
  for (std::size_t i = 0; i + 1 < smoothed.size(); ++i) {
    length += std::hypot(smoothed[i + 1].x - smoothed[i].x, smoothed[i + 1].y - smoothed[i].y);
  }
  EXPECT_GT(length, 5.0);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
