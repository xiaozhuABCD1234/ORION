#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <vector>

#include "planner_core/distance_field.hpp"

namespace {

// 生产端(esdf_node)约定: data[cy * width + cx] 是单元格中心
// (origin + (cx + 0.5) * resolution) 处的距离值。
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

}

TEST(Grid, EmptyByDefault) {
  planner::DistanceField field;
  EXPECT_TRUE(field.empty());
  EXPECT_DOUBLE_EQ(field.distance(1.0, 2.0), 3.0);
  double gradient_x = 1.0;
  double gradient_y = 1.0;
  EXPECT_FALSE(field.gradient(1.0, 2.0, &gradient_x, &gradient_y));
  EXPECT_DOUBLE_EQ(gradient_x, 0.0);
  EXPECT_DOUBLE_EQ(gradient_y, 0.0);
}

// 回归: 旧实现用 (x-origin)/res 直接查表, 与生产端的“单元格中心”约定差半格,
// 所有查询整体偏移 0.025 m(0.05 分辨率)。这里用逐格线性场验证中心约定。
TEST(Grid, UsesCellCenterConvention) {
  const planner::DistanceField field = makeField(
      0.0, 0.0, 100, 100, 0.1, 50.0, [](double x, double) { return x; });
  ASSERT_FALSE(field.empty());
  // 单元格 35 的中心是 3.55, 数据值即 3.55; 查询该点必须精确命中该格。
  EXPECT_NEAR(field.distance(3.55, 4.111), 3.55, 1e-4);
  EXPECT_NEAR(field.distance(3.55, 0.05), 3.55, 1e-4);
  // 单元格 0 中心 0.05, 数据值 0.05(不是 0.0: 旧实现会返回 0.0)。
  EXPECT_NEAR(field.distance(0.05, 0.05), 0.05, 1e-4);
  // 半格偏移会引入 0.05 m 误差: 两格中心中间 (3.60) 应插值到 3.60 附近,
  // 且与相邻中心点查询结果不同。
  const double at_center = field.distance(3.55, 1.0);
  const double between = field.distance(3.60, 1.0);
  EXPECT_GT(std::abs(between - at_center), 0.03);
}

TEST(Grid, BilinearMatchesLinearField) {
  const planner::DistanceField field = makeField(
      0.0, 0.0, 100, 100, 0.1, 50.0, [](double x, double) { return x; });
  EXPECT_FALSE(field.empty());
  EXPECT_EQ(field.width(), 100);
  EXPECT_EQ(field.height(), 100);
  EXPECT_NEAR(field.distance(3.55, 4.111), 3.55, 1e-3);
  EXPECT_NEAR(field.distance(1.05, 2.05), 1.05, 1e-3);
}

TEST(Grid, GradientPoint2dsAwayFromObstacle) {
  const planner::DistanceField field_x = makeField(
      0.0, 0.0, 120, 120, 0.05, 50.0, [](double x, double) { return x; });
  double gradient_x = 0.0;
  double gradient_y = 0.0;
  ASSERT_TRUE(field_x.gradient(2.0, 1.0, &gradient_x, &gradient_y));
  EXPECT_NEAR(gradient_x, 1.0, 0.02);
  EXPECT_NEAR(gradient_y, 0.0, 0.02);

  const planner::DistanceField field_y = makeField(
      0.0, 0.0, 120, 120, 0.05, 50.0, [](double, double y) { return y; });
  ASSERT_TRUE(field_y.gradient(2.0, 1.0, &gradient_x, &gradient_y));
  EXPECT_NEAR(gradient_x, 0.0, 0.02);
  EXPECT_NEAR(gradient_y, 1.0, 0.02);
}

TEST(Grid, OutsideReturnsMaxDistance) {
  const planner::DistanceField field = makeField(
      0.0, 0.0, 40, 40, 0.1, 4.0, [](double x, double y) { return std::hypot(x, y); });
  EXPECT_FALSE(field.inside(-1.0, 1.0));
  EXPECT_DOUBLE_EQ(field.distance(-1.0, 1.0), 4.0);
  EXPECT_DOUBLE_EQ(field.distance(10.0, 1.0), 4.0);
  EXPECT_TRUE(field.inside(1.0, 1.0));
  // 最外一格的中心仍在场内(中心约定下边界是 origin-0.5*res .. origin+(w-0.5)*res)。
  EXPECT_TRUE(field.inside(0.0, 0.0));
  EXPECT_TRUE(field.inside(3.95, 3.95));
}

TEST(Grid, ClearUsesDistance) {
  const planner::DistanceField field = makeField(
      0.0, 0.0, 60, 60, 0.05, 10.0, [](double, double y) { return y; });
  EXPECT_TRUE(field.clear(1.0, 0.55, 0.3));
  EXPECT_FALSE(field.clear(1.0, 0.25, 0.3));
}

TEST(Grid, ResetClearsField) {
  planner::DistanceField field = makeField(
      0.0, 0.0, 20, 20, 0.1, 5.0, [](double, double y) { return y; });
  ASSERT_FALSE(field.empty());
  field.reset();
  EXPECT_TRUE(field.empty());
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
