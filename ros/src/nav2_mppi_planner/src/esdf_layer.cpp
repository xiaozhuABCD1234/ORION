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

#include "nav2_mppi_planner/esdf_layer.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace nav2_mppi_planner
{

void EsdfLayer::onInitialize()
{
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("lethal_distance", rclcpp::ParameterValue(0.10));
  declareParameter("outside_window_policy", rclcpp::ParameterValue(std::string("free")));
  declareParameter("esdf_timeout", rclcpp::ParameterValue(0.5));

  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("EsdfLayer: costmap node expired during initialize");
  }

  node->get_parameter(getFullName("enabled"), enabled_);
  double lethal_distance = static_cast<double>(lethal_distance_);
  node->get_parameter(getFullName("lethal_distance"), lethal_distance);
  lethal_distance_ = static_cast<float>(std::max(0.0, lethal_distance));

  std::string policy;
  node->get_parameter(getFullName("outside_window_policy"), policy);
  outside_window_policy_ = parseOutsideWindowPolicy(policy);
  if (outside_window_policy_ == OutsideWindowPolicy::kFree && policy != "free") {
    RCLCPP_WARN(
      logger_, "EsdfLayer: unknown outside_window_policy '%s', falling back to 'free'",
      policy.c_str());
  }

  node->get_parameter(getFullName("esdf_timeout"), timeout_sec_);
  timeout_sec_ = std::max(0.0, timeout_sec_);

  current_ = false;

  RCLCPP_INFO(
    logger_,
    "EsdfLayer: lethal_distance=%.3f m outside_window_policy=%s esdf_timeout=%.2f s",
    lethal_distance_, toString(outside_window_policy_), timeout_sec_);
}

void EsdfLayer::setEsdf(std::shared_ptr<const EsdfGrid> grid, const rclcpp::Time & stamp)
{
  if (!grid || grid->empty()) {
    return;
  }
  std::lock_guard<std::mutex> lock(data_mutex_);
  grid_ = std::move(grid);
  obstacles_.reset();
  stamp_ = stamp;
}

void EsdfLayer::setObstacleGrid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  stamp_ = rclcpp::Time(grid->header.stamp, clock_->get_clock_type());
  obstacles_ = std::move(grid);
  grid_.reset();
}

std::shared_ptr<const EsdfGrid> EsdfLayer::appliedEsdf() const
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  return applied_esdf_;
}

bool EsdfLayer::hasFreshData() const
{
  if (!clock_) {
    return false;
  }
  const rclcpp::Time layer_now = clock_->now();
  std::lock_guard<std::mutex> lock(data_mutex_);
  if (!grid_ && !obstacles_) {
    return false;
  }

  const double age = (layer_now - stamp_).seconds();
  if (std::abs(age) > timeout_sec_) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000,
      "EsdfLayer input is stale: source age %.3f s (timeout %.3f s)",
      age, timeout_sec_);
    return false;
  }
  return true;
}

void EsdfLayer::reset()
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  grid_.reset();
  applied_esdf_.reset();
  obstacles_.reset();
  current_ = false;
}

void EsdfLayer::updateBounds(
  double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/, double * min_x,
  double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }
  // The ESDF window may cover the whole rolling costmap, so always expose the full costmap
  // extent (only ever expand: LayeredCostmap warns if a plugin shrinks the update bounds).
  nav2_costmap_2d::Costmap2D * master = layered_costmap_->getCostmap();
  const double min_world_x = master->getOriginX();
  const double min_world_y = master->getOriginY();
  const double max_world_x = min_world_x + master->getSizeInMetersX();
  const double max_world_y = min_world_y + master->getSizeInMetersY();

  *min_x = std::min(*min_x, min_world_x);
  *min_y = std::min(*min_y, min_world_y);
  *max_x = std::max(*max_x, max_world_x);
  *max_y = std::max(*max_y, max_world_y);
}

void EsdfLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  using nav2_costmap_2d::LETHAL_OBSTACLE;
  using nav2_costmap_2d::NO_INFORMATION;

  if (!enabled_) {
    return;
  }

  const rclcpp::Time now = clock_->now();

  std::lock_guard<std::mutex> lock(data_mutex_);
  if ((!grid_ && !obstacles_) || std::abs((now - stamp_).seconds()) > timeout_sec_) {
    applied_esdf_.reset();
    current_ = false;
    return;
  }

  const double source_resolution = grid_ ? grid_->resolution : obstacles_->info.resolution;
  const double source_x = grid_ ? grid_->origin_x : obstacles_->info.origin.position.x;
  const double source_y = grid_ ? grid_->origin_y : obstacles_->info.origin.position.y;
  const auto width = grid_ ? static_cast<unsigned int>(grid_->width) : obstacles_->info.width;
  const auto height = grid_ ? static_cast<unsigned int>(grid_->height) : obstacles_->info.height;

  const double resolution = master_grid.getResolution();
  const double origin_x = master_grid.getOriginX();
  const double origin_y = master_grid.getOriginY();

  const bool outside_lethal = outside_window_policy_ == OutsideWindowPolicy::kLethal;
  const bool outside_unknown = outside_window_policy_ == OutsideWindowPolicy::kUnknown;

  for (int j = min_j; j < max_j; ++j) {
    const double world_y = origin_y + (static_cast<double>(j) + 0.5) * resolution;
    const double cell_y = (world_y - source_y) / source_resolution;
    const bool y_inside = cell_y >= 0.0 && cell_y < height;
    const auto row = y_inside ? static_cast<std::size_t>(cell_y) * width : 0;

    for (int i = min_i; i < max_i; ++i) {
      const double world_x = origin_x + (static_cast<double>(i) + 0.5) * resolution;
      const double cell_x = (world_x - source_x) / source_resolution;

      if (!y_inside || cell_x < 0.0 || cell_x >= width) {
        if (outside_lethal) {
          master_grid.setCost(static_cast<unsigned int>(i), static_cast<unsigned int>(j),
                              LETHAL_OBSTACLE);
        } else if (outside_unknown) {
          master_grid.setCost(static_cast<unsigned int>(i), static_cast<unsigned int>(j),
                              NO_INFORMATION);
        }
        continue;
      }

      const auto index = row + static_cast<std::size_t>(cell_x);
      const bool lethal = grid_ ?
        (std::isfinite(grid_->distance[index]) && grid_->distance[index] <= lethal_distance_) :
        obstacles_->data[index] >= 65;
      if (lethal) {
        master_grid.setCost(static_cast<unsigned int>(i), static_cast<unsigned int>(j),
                            LETHAL_OBSTACLE);
      }
    }
  }

  current_ = true;
  applied_esdf_ = grid_;
}

}  // namespace nav2_mppi_planner

PLUGINLIB_EXPORT_CLASS(nav2_mppi_planner::EsdfLayer, nav2_costmap_2d::Layer)
