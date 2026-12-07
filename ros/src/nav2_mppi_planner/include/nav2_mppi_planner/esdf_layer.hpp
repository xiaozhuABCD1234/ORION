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

#ifndef NAV2_MPPI_PLANNER__ESDF_LAYER_HPP_
#define NAV2_MPPI_PLANNER__ESDF_LAYER_HPP_

#include <memory>
#include <mutex>
#include <string>

#include "nav2_costmap_2d/layer.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/time.hpp"

#include "mppi_core/esdf_costmap.hpp"

namespace nav2_mppi_planner
{

/**
 * @brief Projects either a local ESDF or a binary obstacle grid into the costmap.
 *
 * local_planner_nav2 subscribes to the configured data source, checks receipt freshness
 * and passes frames to this layer. This layer writes lethal obstacles. Nav2's InflationLayer
 * then builds the band used by the MPPI critics for footprint collision checking.
 *
 * Parameters (under the layer name, e.g. `esdf_layer.lethal_distance`):
 *   - lethal_distance       [m] cells with ESDF distance <= this become LETHAL_OBSTACLE.
 *   - outside_window_policy "free" | "unknown" | "lethal", see esdf_costmap.hpp.
 *   - esdf_timeout          [s] frames older than this mark the layer as not current.
 */
class EsdfLayer : public nav2_costmap_2d::Layer
{
public:
  EsdfLayer() = default;
  ~EsdfLayer() override = default;

  void onInitialize() override;

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y,
    double * max_x, double * max_y) override;

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i,
    int max_j) override;

  void reset() override;

  bool isClearable() override {return true;}

  /**
   * @brief Push one ESDF frame from the planner node.
   *
   * `stamp` is the source observation time, compared against the costmap clock.
   */
  void setEsdf(std::shared_ptr<const EsdfGrid> grid, const rclcpp::Time & stamp);
  void setObstacleGrid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid);

  /**
   * @brief Whether the layer currently holds a fresh obstacle frame.
   *
   * Freshness is checked against this layer's clock, which is also used to interpret
   * incoming message stamps and by updateCosts().
   */
  bool hasFreshData() const;
  // The critic uses the same frame last rendered into the master costmap.
  std::shared_ptr<const EsdfGrid> appliedEsdf() const;

  float lethalDistance() const {return lethal_distance_;}
  OutsideWindowPolicy outsideWindowPolicy() const {return outside_window_policy_;}

private:
  mutable std::mutex data_mutex_;
  std::shared_ptr<const EsdfGrid> grid_;
  std::shared_ptr<const EsdfGrid> applied_esdf_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr obstacles_;
  rclcpp::Time stamp_{0, 0, RCL_ROS_TIME};
  float lethal_distance_{0.10f};
  OutsideWindowPolicy outside_window_policy_{OutsideWindowPolicy::kFree};
  double timeout_sec_{0.5};
};

}  // namespace nav2_mppi_planner

#endif  // NAV2_MPPI_PLANNER__ESDF_LAYER_HPP_
