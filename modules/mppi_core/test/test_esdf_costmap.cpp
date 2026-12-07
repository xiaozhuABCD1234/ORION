// Copyright (c) 2026 ORION / nav2_mppi_planner authors.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "mppi_core/esdf_costmap.hpp"

namespace nav2_mppi_planner
{
namespace
{

EsdfGrid makeGrid(
  const int width, const int height, const double resolution, const double origin_x,
  const double origin_y, const float fill_value)
{
  EsdfGrid grid;
  grid.width = width;
  grid.height = height;
  grid.resolution = resolution;
  grid.origin_x = origin_x;
  grid.origin_y = origin_y;
  grid.distance.assign(
    static_cast<std::size_t>(width) * static_cast<std::size_t>(height), fill_value);
  return grid;
}

}  // namespace

TEST(EsdfCostmap, ParsesPolicyStrings)
{
  EXPECT_EQ(parseOutsideWindowPolicy("free"), OutsideWindowPolicy::kFree);
  EXPECT_EQ(parseOutsideWindowPolicy("lethal"), OutsideWindowPolicy::kLethal);
  EXPECT_EQ(parseOutsideWindowPolicy("LETHAL"), OutsideWindowPolicy::kLethal);
  EXPECT_EQ(parseOutsideWindowPolicy("Unknown"), OutsideWindowPolicy::kUnknown);
  EXPECT_EQ(parseOutsideWindowPolicy("nonsense"), OutsideWindowPolicy::kFree);
  EXPECT_STREQ(toString(OutsideWindowPolicy::kFree), "free");
  EXPECT_STREQ(toString(OutsideWindowPolicy::kUnknown), "unknown");
  EXPECT_STREQ(toString(OutsideWindowPolicy::kLethal), "lethal");
}

TEST(EsdfCostmap, MapsWorldPointsToCells)
{
  EsdfGrid grid = makeGrid(4, 4, 0.1, 0.0, 0.0, 1.0f);
  grid.distance[1 * 4 + 1] = 0.05f;

  // Cell (1, 1) covers [0.10, 0.20) x [0.10, 0.20).
  auto query = queryEsdf(grid, 0.15, 0.15);
  EXPECT_TRUE(query.inside);
  EXPECT_TRUE(query.valid);
  EXPECT_FLOAT_EQ(query.distance, 0.05f);

  // Lower border belongs to cell (0, 0); upper border is outside (half-open cells).
  query = queryEsdf(grid, 0.0, 0.0);
  ASSERT_TRUE(query.inside);
  EXPECT_FLOAT_EQ(query.distance, 1.0f);

  query = queryEsdf(grid, 0.3999, 0.3999);
  ASSERT_TRUE(query.inside);
  query = queryEsdf(grid, 0.4, 0.1);
  EXPECT_FALSE(query.inside);
  query = queryEsdf(grid, -0.01, 0.0);
  EXPECT_FALSE(query.inside);
}

TEST(EsdfCostmap, EmptyAndInvalidGrids)
{
  EsdfGrid grid;
  EXPECT_TRUE(grid.empty());
  EXPECT_FALSE(queryEsdf(grid, 0.0, 0.0).inside);
  EXPECT_EQ(
    esdfCostAt(grid, 0.0, 0.0, 0.1f, OutsideWindowPolicy::kFree),
    nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(
    esdfCostAt(grid, 0.0, 0.0, 0.1f, OutsideWindowPolicy::kLethal),
    nav2_costmap_2d::LETHAL_OBSTACLE);

  // Wrong data size -> treated as empty (protects the costmap update loop).
  EsdfGrid broken = makeGrid(2, 2, 0.1, 0.0, 0.0, 1.0f);
  broken.distance.pop_back();
  EXPECT_TRUE(broken.empty());
}

TEST(EsdfCostmap, ThresholdsAndOutsidePolicy)
{
  EsdfGrid grid = makeGrid(4, 4, 0.1, 0.0, 0.0, 1.0f);
  grid.distance[1 * 4 + 1] = 0.05f;
  grid.distance[2 * 4 + 2] = 0.10f;   // exactly on the threshold -> lethal
  grid.distance[0 * 4 + 3] = 0.101f;  // just above -> free
  grid.distance[3 * 4 + 0] = std::numeric_limits<float>::quiet_NaN();

  EXPECT_EQ(
    esdfCostAt(grid, 0.15, 0.15, 0.10f, OutsideWindowPolicy::kFree),
    nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(
    esdfCostAt(grid, 0.25, 0.25, 0.10f, OutsideWindowPolicy::kFree),
    nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(
    esdfCostAt(grid, 0.35, 0.05, 0.10f, OutsideWindowPolicy::kFree),
    nav2_costmap_2d::FREE_SPACE);
  // Non-finite samples are not trusted and must not create phantom obstacles.
  EXPECT_EQ(
    esdfCostAt(grid, 0.05, 0.35, 0.10f, OutsideWindowPolicy::kFree),
    nav2_costmap_2d::FREE_SPACE);

  // Outside of the window: each policy maps to its documented cost value.
  EXPECT_EQ(
    esdfCostAt(grid, 5.0, 5.0, 0.10f, OutsideWindowPolicy::kFree),
    nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(
    esdfCostAt(grid, 5.0, 5.0, 0.10f, OutsideWindowPolicy::kLethal),
    nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_EQ(
    esdfCostAt(grid, 5.0, 5.0, 0.10f, OutsideWindowPolicy::kUnknown),
    nav2_costmap_2d::NO_INFORMATION);
}

TEST(EsdfCostmap, NegativeDistanceIsLethal)
{
  EsdfGrid grid = makeGrid(2, 2, 0.1, 0.0, 0.0, 1.0f);
  grid.distance[0] = -0.2f;  // inside an obstacle (should not happen, but be safe)
  EXPECT_EQ(
    esdfCostAt(grid, 0.05, 0.05, 0.10f, OutsideWindowPolicy::kFree),
    nav2_costmap_2d::LETHAL_OBSTACLE);
}

}  // namespace nav2_mppi_planner
