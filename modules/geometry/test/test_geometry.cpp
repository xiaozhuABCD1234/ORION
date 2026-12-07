#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "geometry/grid.hpp"
#include "geometry/path2d.hpp"
#include "geometry/types.hpp"

namespace {

TEST(GeometryGrid, IndexAndBlockedBounds) {
  planner::GridMap grid;
  grid.width = 4;
  grid.height = 3;
  grid.resolution = 0.1;
  grid.blocked.assign(12, 0);
  grid.unknown.assign(12, 0);

  EXPECT_FALSE(grid.empty());
  EXPECT_TRUE(grid.inside(0, 0));
  EXPECT_TRUE(grid.inside(3, 2));
  EXPECT_FALSE(grid.inside(4, 0));
  EXPECT_FALSE(grid.inside(0, 3));
  EXPECT_EQ(grid.index(2, 1), 6u);
  EXPECT_FALSE(grid.blockedAt(2, 1));
  grid.blocked[6] = 1;
  EXPECT_TRUE(grid.blockedAt(2, 1));
  // Outside the map is treated as blocked.
  EXPECT_TRUE(grid.blockedAt(-1, 0));
  EXPECT_TRUE(grid.blockedAt(0, 3));
}

TEST(GeometryPath, ResampleKeepsEndpointsAndSpacing) {
  const std::vector<planner::Point2d> input = {{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}};
  std::vector<planner::Point2d> output;
  planner::resamplePath(input, 0.25, &output);

  ASSERT_GE(output.size(), 3u);
  EXPECT_DOUBLE_EQ(output.front().x, 0.0);
  EXPECT_DOUBLE_EQ(output.front().y, 0.0);
  EXPECT_DOUBLE_EQ(output.back().x, 1.0);
  EXPECT_DOUBLE_EQ(output.back().y, 1.0);
  for (std::size_t i = 1; i < output.size(); ++i) {
    const double step = planner::pointDistance(output[i - 1], output[i]);
    EXPECT_NEAR(step, 0.25, 1e-9);
  }
}

TEST(GeometryPath, ResampleHandlesDegenerateInput) {
  std::vector<planner::Point2d> output;
  planner::resamplePath({}, 0.1, &output);
  EXPECT_TRUE(output.empty());

  planner::resamplePath({{2.0, 3.0}}, 0.1, &output);
  ASSERT_EQ(output.size(), 1u);
  EXPECT_DOUBLE_EQ(output[0].x, 2.0);
  EXPECT_DOUBLE_EQ(output[0].y, 3.0);
}

}  // namespace
