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

#ifndef NAV2_MPPI_PLANNER__ESDF_COSTMAP_HPP_
#define NAV2_MPPI_PLANNER__ESDF_COSTMAP_HPP_

#include <cctype>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"

namespace nav2_mppi_planner
{

/**
 * @brief Policy applied to costmap cells that fall outside of the received ESDF window.
 *
 * - kFree:    leave the cell as free space (behaviour of the legacy planner: beyond the
 *             local ESDF horizon the world was assumed free).
 * - kLethal:  mark the cell as LETHAL_OBSTACLE. Conservative; keeps the robot inside the
 *             sensed window but can box the robot in if the ESDF crop is smaller than the
 *             rolling costmap window.
 * - kUnknown: write NO_INFORMATION (255). With Costmap2DROS track_unknown_space: false the
 *             MPPI ObstaclesCritic treats unknown cells as collisions, i.e. effectively lethal.
 */
enum class OutsideWindowPolicy
{
  kFree = 0,
  kUnknown = 1,
  kLethal = 2,
};

/**
 * @brief Parse the "outside_window_policy" string parameter.
 *
 * Accepted values (case insensitive): "free", "unknown", "lethal". Anything else falls
 * back to kFree and the caller is expected to log a warning.
 */
inline OutsideWindowPolicy parseOutsideWindowPolicy(const std::string & value)
{
  std::string lower;
  lower.reserve(value.size());
  for (const char c : value) {
    lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
  }
  if (lower == "lethal") {
    return OutsideWindowPolicy::kLethal;
  }
  if (lower == "unknown") {
    return OutsideWindowPolicy::kUnknown;
  }
  return OutsideWindowPolicy::kFree;
}

inline const char * toString(const OutsideWindowPolicy policy)
{
  switch (policy) {
    case OutsideWindowPolicy::kLethal:
      return "lethal";
    case OutsideWindowPolicy::kUnknown:
      return "unknown";
    case OutsideWindowPolicy::kFree:
    default:
      return "free";
  }
}

/**
 * @brief In-memory copy of one local ESDF frame.
 *
 * Layout matches the producer (`esdf_node`): row-major, row 0 is the minimum-y row of the
 * window, cell (mx, my) covers world interval
 *   [origin + resolution * (mx, my), origin + resolution * (mx + 1, my + 1)).
 * The value is the unsigned distance to the nearest obstacle in metres, clamped to the
 * producer's max_distance; values are never negative.
 */
struct EsdfGrid
{
  std::vector<float> distance;
  int width{0};
  int height{0};
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};

  bool empty() const
  {
    return width <= 0 || height <= 0 || resolution <= 0.0 ||
           distance.size() != static_cast<std::size_t>(width) *
           static_cast<std::size_t>(height);
  }
};

/**
 * @brief Result of looking up one world point in the ESDF window.
 */
struct EsdfCellQuery
{
  bool inside{false};   ///< point falls inside the ESDF window
  bool valid{false};    ///< distance value is finite (bad samples are not trusted)
  float distance{0.0f};
};

/**
 * @brief Map a world point to the ESDF cell containing it.
 *
 * Uses the standard costmap convention: cell (mx, my) spans
 * [origin + res * m, origin + res * (m + 1)). Points exactly on the upper border of the
 * window are reported as outside.
 */
inline EsdfCellQuery queryEsdf(const EsdfGrid & grid, const double x, const double y)
{
  EsdfCellQuery query;
  if (grid.empty()) {
    return query;
  }
  const double gx = (x - grid.origin_x) / grid.resolution;
  const double gy = (y - grid.origin_y) / grid.resolution;
  if (gx < 0.0 || gy < 0.0) {
    return query;
  }
  const int mx = static_cast<int>(std::floor(gx));
  const int my = static_cast<int>(std::floor(gy));
  if (mx >= grid.width || my >= grid.height) {
    return query;
  }
  query.inside = true;
  const float value = grid.distance[static_cast<std::size_t>(my) *
      static_cast<std::size_t>(grid.width) + static_cast<std::size_t>(mx)];
  if (std::isfinite(value)) {
    query.valid = true;
    query.distance = value;
  }
  return query;
}

/**
 * @brief Costmap value for one world point given the ESDF and the configured thresholds.
 *
 * Returns LETHAL_OBSTACLE for known cells whose clearance is <= lethal_distance,
 * FREE_SPACE for known cells farther away or with a non-finite distance, and the
 * configured value for points outside of the window.
 */
inline unsigned char esdfCostAt(
  const EsdfGrid & grid, const double x, const double y, const float lethal_distance,
  const OutsideWindowPolicy outside_policy)
{
  const EsdfCellQuery query = queryEsdf(grid, x, y);
  if (!query.inside) {
    switch (outside_policy) {
      case OutsideWindowPolicy::kLethal:
        return nav2_costmap_2d::LETHAL_OBSTACLE;
      case OutsideWindowPolicy::kUnknown:
        return nav2_costmap_2d::NO_INFORMATION;
      case OutsideWindowPolicy::kFree:
      default:
        return nav2_costmap_2d::FREE_SPACE;
    }
  }
  if (!query.valid) {
    return nav2_costmap_2d::FREE_SPACE;
  }
  return query.distance <= lethal_distance ?
         nav2_costmap_2d::LETHAL_OBSTACLE : nav2_costmap_2d::FREE_SPACE;
}

}  // namespace nav2_mppi_planner

#endif  // NAV2_MPPI_PLANNER__ESDF_COSTMAP_HPP_
