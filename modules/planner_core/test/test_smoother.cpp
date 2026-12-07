#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <limits>
#include <vector>

#include "planner_core/smoother.hpp"

namespace {

// 生产端约定: 数据下标 i 对应世界坐标 origin + (i + 0.5) * resolution(单元格中心)。
planner::DistanceField makeField(double origin_x, double origin_y, int width, int height,
                                 double resolution, double max_distance,
                                 const std::function<double(double, double)>& value) {
  std::vector<float> cells(static_cast<std::size_t>(width) * static_cast<std::size_t>(height));
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const double world_x = origin_x + (static_cast<double>(x) + 0.5) * resolution;
      const double world_y = origin_y + (static_cast<double>(y) + 0.5) * resolution;
      cells[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) +
            static_cast<std::size_t>(x)] = static_cast<float>(value(world_x, world_y));
    }
  }
  planner::DistanceField field;
  field.update(cells, width, height, resolution, origin_x, origin_y, max_distance);
  return field;
}

double curvatureSum(const std::vector<planner::Point2d>& points) {
  double sum = 0.0;
  for (std::size_t i = 1; i + 1 < points.size(); ++i) {
    const double x = points[i - 1].x - 2.0 * points[i].x + points[i + 1].x;
    const double y = points[i - 1].y - 2.0 * points[i].y + points[i + 1].y;
    sum += std::hypot(x, y);
  }
  return sum;
}

std::vector<planner::Point2d> zigzag() {
  std::vector<planner::Point2d> points;
  for (int i = 0; i <= 60; ++i) {
    planner::Point2d point;
    point.x = static_cast<double>(i) * 0.05;
    point.y = (i % 2 == 0) ? 0.10 : -0.10;
    points.push_back(point);
  }
  return points;
}

}

TEST(Smoother, RejectsShortInput) {
  const std::vector<planner::Point2d> input{{0.0, 0.0}, {1.0, 0.0}};
  std::vector<planner::Point2d> output;
  planner::SmootherStats stats;
  EXPECT_FALSE(planner::smoothPath(input, planner::DistanceField{},
                                   planner::SmootherParams{}, &output, &stats));
  ASSERT_EQ(output.size(), input.size());
}

TEST(Smoother, StraightensZigZagAndKeepsEndpoints) {
  const std::vector<planner::Point2d> input = zigzag();
  planner::SmootherParams params;
  params.min_clearance = 0.0;
  std::vector<planner::Point2d> output;
  planner::SmootherStats stats;
  ASSERT_TRUE(planner::smoothPath(input, planner::DistanceField{}, params, &output, &stats));
  ASSERT_EQ(output.size(), input.size());
  EXPECT_FALSE(stats.used_field);
  EXPECT_LT(curvatureSum(output), 0.25 * curvatureSum(input));
  EXPECT_NEAR(output.front().x, input.front().x, 1e-12);
  EXPECT_NEAR(output.front().y, input.front().y, 1e-12);
  EXPECT_NEAR(output.back().x, input.back().x, 1e-12);
  EXPECT_NEAR(output.back().y, input.back().y, 1e-12);
  EXPECT_GT(stats.iterations, 0);
  EXPECT_LT(stats.max_deviation, 0.15);
}

TEST(Smoother, ProjectsAwayFromObstacle) {
  // 半格约定修正后, 场的 y 值就是世界 y 坐标(单元格中心采样)。
  const planner::DistanceField field = makeField(
      0.0, 0.0, 120, 120, 0.05, 10.0, [](double, double y) { return y; });

  std::vector<planner::Point2d> input;
  for (int i = 0; i <= 40; ++i) {
    planner::Point2d point;
    point.x = 0.5 + static_cast<double>(i) * 0.05;
    point.y = 0.08;
    input.push_back(point);
  }

  planner::SmootherParams params;
  params.min_clearance = 0.22;
  std::vector<planner::Point2d> output;
  planner::SmootherStats stats;
  ASSERT_TRUE(planner::smoothPath(input, field, params, &output, &stats));
  EXPECT_TRUE(stats.used_field);
  double minimum = std::numeric_limits<double>::infinity();
  for (std::size_t i = 1; i + 1 < output.size(); ++i) {
    minimum = std::min(minimum, field.distance(output[i].x, output[i].y));
  }
  EXPECT_GE(minimum, 0.20);
  EXPECT_GE(stats.min_clearance, 0.20);
  EXPECT_NEAR(output.front().y, 0.08, 1e-12);
  EXPECT_NEAR(output.back().y, 0.08, 1e-12);
}

TEST(Smoother, RespectsTimeBudget) {
  const std::vector<planner::Point2d> input = zigzag();
  planner::SmootherParams params;
  params.time_budget_ms = 0.0;
  params.iterations = 100000;
  std::vector<planner::Point2d> output;
  planner::SmootherStats stats;
  ASSERT_TRUE(planner::smoothPath(input, planner::DistanceField{}, params, &output, &stats));
  EXPECT_TRUE(stats.limited_by_time);
  EXPECT_EQ(stats.iterations, 1);
}

TEST(Smoother, ConvergesWithoutFieldOnSmoothPath) {
  std::vector<planner::Point2d> input;
  for (int i = 0; i <= 50; ++i) {
    planner::Point2d point;
    point.x = static_cast<double>(i) * 0.05;
    point.y = 0.0;
    input.push_back(point);
  }
  planner::SmootherParams params;
  std::vector<planner::Point2d> output;
  planner::SmootherStats stats;
  ASSERT_TRUE(planner::smoothPath(input, planner::DistanceField{}, params, &output, &stats));
  EXPECT_FALSE(stats.limited_by_time);
  EXPECT_LT(stats.max_deviation, 1e-3);
}

TEST(Smoother, EndpointsFixedWithField) {
  const planner::DistanceField field = makeField(
      0.0, 0.0, 120, 120, 0.05, 10.0, [](double, double y) { return y; });
  std::vector<planner::Point2d> input;
  for (int i = 0; i <= 30; ++i) {
    input.push_back({0.5 + static_cast<double>(i) * 0.05, 0.05});
  }
  planner::SmootherParams params;
  params.min_clearance = 0.30;
  std::vector<planner::Point2d> output;
  planner::SmootherStats stats;
  ASSERT_TRUE(planner::smoothPath(input, field, params, &output, &stats));
  EXPECT_NEAR(output.front().x, input.front().x, 1e-12);
  EXPECT_NEAR(output.front().y, input.front().y, 1e-12);
  EXPECT_NEAR(output.back().x, input.back().x, 1e-12);
  EXPECT_NEAR(output.back().y, input.back().y, 1e-12);
  // 端点固定在 y=0.05(离障碍 0.05 m), 所以段级最小余量由端点段决定, 不设下限;
  // 这里只验证端点未被障碍项推走。
  EXPECT_GE(stats.min_clearance, 0.05);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
