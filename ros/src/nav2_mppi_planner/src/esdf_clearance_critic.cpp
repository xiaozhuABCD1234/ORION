#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

#include "nav2_mppi_controller/critics/obstacles_critic.hpp"
#include "pluginlib/class_list_macros.hpp"

#include "nav2_mppi_planner/esdf_layer.hpp"

namespace mppi::critics
{
namespace
{
// For the soft cost, interpolate between cell centers. Outside the distance field there
// is no clearance estimate; the Nav2 collision check still applies the configured policy.
float clearanceAt(const nav2_mppi_planner::EsdfGrid & grid, double x, double y)
{
  const double cell_x = (x - grid.origin_x) / grid.resolution;
  const double cell_y = (y - grid.origin_y) / grid.resolution;
  if (!(cell_x >= 0.0 && cell_x < grid.width && cell_y >= 0.0 && cell_y < grid.height)) {
    return std::numeric_limits<float>::infinity();
  }
  const double gx = std::clamp(cell_x - 0.5, 0.0, grid.width - 1.0);
  const double gy = std::clamp(cell_y - 0.5, 0.0, grid.height - 1.0);
  const int left = static_cast<int>(gx);
  const int bottom = static_cast<int>(gy);
  const int right = std::min(left + 1, grid.width - 1);
  const int top = std::min(bottom + 1, grid.height - 1);
  const auto lower = static_cast<std::size_t>(bottom) * grid.width;
  const auto upper = static_cast<std::size_t>(top) * grid.width;
  const float tx = static_cast<float>(gx - left);
  const float ty = static_cast<float>(gy - bottom);
  const float a = (1.0f - tx) * grid.distance[lower + left] + tx * grid.distance[lower + right];
  const float b = (1.0f - tx) * grid.distance[upper + left] + tx * grid.distance[upper + right];
  const float clearance = (1.0f - ty) * a + ty * b;
  return std::isfinite(clearance) ? clearance : std::numeric_limits<float>::infinity();
}
}  // namespace

class EsdfClearanceCritic : public ObstaclesCritic
{
public:
  void initialize() override
  {
    ObstaclesCritic::initialize();
    auto get_param = parameters_handler_->getParamGetter(name_);
    get_param(clearance_weight_, "clearance_weight", 8.0f, ParameterType::Static);
    get_param(target_clearance_, "target_clearance", 0.30f, ParameterType::Static);
    get_param(near_goal_scale_, "near_goal_scale", 0.25f, ParameterType::Static);
    if (!std::isfinite(clearance_weight_) || clearance_weight_ < 0.0f ||
      !std::isfinite(target_clearance_) || target_clearance_ <= 0.0f ||
      !std::isfinite(near_goal_scale_) || near_goal_scale_ < 0.0f || near_goal_scale_ > 1.0f)
    {
      throw std::invalid_argument("Invalid ESDF clearance critic parameters");
    }
    for (const auto & plugin : *costmap_ros_->getLayeredCostmap()->getPlugins()) {
      layer_ = std::dynamic_pointer_cast<nav2_mppi_planner::EsdfLayer>(plugin);
      if (layer_) {
        break;
      }
    }
    if (!layer_) {
      throw std::runtime_error("ESDF clearance critic requires the ESDF layer");
    }
  }

  void score(CriticData & data) override
  {
    if (!enabled_) {
      return;
    }
    const auto grid = layer_->appliedEsdf();
    if (!grid) {
      data.fail_flag = true;
      return;
    }

    // Retain Nav2's footprint collision and critical margin penalties. Only replace
    // the soft repulsion inferred from the inflation band with measured clearance.
    repulsion_weight_ = 0.0f;
    ObstaclesCritic::score(data);
    if (data.fail_flag || clearance_weight_ == 0.0f) {
      return;
    }

    const auto footprint = costmap_ros_->getRobotFootprint();
    if (footprint != footprint_ || grid->resolution != sample_spacing_) {
      footprint_ = footprint;
      sample_spacing_ = grid->resolution;
      samples_.clear();
      radius_ = 0.0;
      for (std::size_t i = 0; i < footprint_.size(); ++i) {
        const auto & a = footprint_[i];
        const auto & b = footprint_[(i + 1) % footprint_.size()];
        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        const auto steps = static_cast<int>(std::clamp(
          std::ceil(std::hypot(dx, dy) / sample_spacing_), 1.0, 128.0));
        for (int step = 0; step < steps; ++step) {
          const double t = static_cast<double>(step) / steps;
          auto & sample = samples_.emplace_back();
          sample.x = a.x + t * dx;
          sample.y = a.y + t * dy;
        }
        radius_ = std::max(radius_, std::hypot(a.x, a.y));
      }
    }

    const auto & trajectories = data.trajectories;
    const auto poses = trajectories.x.shape(1);
    if (poses == 0) {
      return;
    }
    const bool near_goal =
      utils::withinPositionGoalTolerance(near_goal_distance_, data.state.pose.pose, data.goal);
    const float weight_per_pose = clearance_weight_ * (near_goal ? near_goal_scale_ : 1.0f) / poses;
    const double skip_clearance = target_clearance_ + radius_ + 2.0 * grid->resolution;
    for (std::size_t i = 0; i < trajectories.x.shape(0); ++i) {
      float cost = 0.0f;
      for (std::size_t j = 0; j < poses; ++j) {
        const double x = trajectories.x(i, j);
        const double y = trajectories.y(i, j);
        float clearance = clearanceAt(*grid, x, y);
        if (std::isfinite(clearance) && clearance > skip_clearance) {
          continue;
        }
        const double yaw = trajectories.yaws(i, j);
        const double cos_yaw = std::cos(yaw);
        const double sin_yaw = std::sin(yaw);
        for (const auto & sample : samples_) {
          clearance = std::min(clearance, clearanceAt(
              *grid, x + cos_yaw * sample.x - sin_yaw * sample.y,
              y + sin_yaw * sample.x + cos_yaw * sample.y));
        }
        const float shortfall = std::clamp(1.0f - clearance / target_clearance_, 0.0f, 1.0f);
        cost += shortfall * shortfall;
      }
      data.costs(i) += weight_per_pose * cost;
    }
  }

private:
  std::shared_ptr<nav2_mppi_planner::EsdfLayer> layer_;
  std::vector<geometry_msgs::msg::Point> footprint_;
  std::vector<geometry_msgs::msg::Point> samples_;
  double sample_spacing_{0.0};
  double radius_{0.0};
  float clearance_weight_{8.0f};
  float target_clearance_{0.30f};
  float near_goal_scale_{0.25f};
};
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::EsdfClearanceCritic, mppi::critics::CriticFunction)
