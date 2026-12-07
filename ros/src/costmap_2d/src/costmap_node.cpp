#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "costmap_core/costmap.hpp"

namespace costmap_2d {
namespace {

using CloudMsg = sensor_msgs::msg::PointCloud2;

class CostmapNode : public rclcpp::Node {
 public:
  CostmapNode() : Node("costmap_2d"), tf_buffer_(get_clock()) {
    loadParameters();
    costmap_ = std::make_unique<RollingCostmap>(params_);
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);

    io_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    output_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = io_group_;
    // ground/nonground 由同一分割帧发布、header 时间戳完全相同,原“两回调互补 +
    // |Δstamp|<=runtime.stamp_tolerance 配对”改为 message_filters。
    // 用 ApproximateTime + max_interval=runtime.stamp_tolerance:正常帧 Δstamp=0,
    // 与 ExactTime 等价,但保留参数语义与单边丢帧后的自恢复(原实现即按容差配对)。
    // QoS 保持 SensorDataQoS(best effort)。
    ground_filter_ = std::make_shared<message_filters::Subscriber<CloudMsg>>(
        this, ground_topic_, rmw_qos_profile_sensor_data, sub_options);
    nonground_filter_ = std::make_shared<message_filters::Subscriber<CloudMsg>>(
        this, nonground_topic_, rmw_qos_profile_sensor_data, sub_options);
    // 10 帧:10 Hz 下 ≈1 s,覆盖单边丢帧后的重同步;原实现只保留最新一帧,
    // 不需要更大的积压。
    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
        SyncPolicy(kSyncQueueSize), *ground_filter_, *nonground_filter_);
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(stamp_tolerance_));
    sync_->registerCallback(&CostmapNode::syncCallback, this);

    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        map_topic_, rclcpp::QoS(1).transient_local().reliable());
    obstacle_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        obstacle_topic_, rclcpp::QoS(1).transient_local().reliable());
    clear_service_ = create_service<std_srvs::srv::Trigger>(
        "~/clear",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          {
            std::lock_guard<std::mutex> lock(costmap_mutex_);
            costmap_->reset(robot_x_, robot_y_);
          }
          publishMap(true);
          response->success = true;
          response->message = "costmap cleared";
        },
        rclcpp::ServicesQoS(), output_group_);
    publish_timer_ = create_wall_timer(
        std::chrono::milliseconds(publish_period_ms_), [this]() { publishMap(false); },
        output_group_);
    decay_timer_ = create_wall_timer(
        std::chrono::milliseconds(decay_period_ms_), [this]() { applyDecay(); },
        output_group_);
  }

 private:
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<CloudMsg, CloudMsg>;
  // ApproximateTime 每个输入各保留 10 帧(见构造函数里的容量说明)。
  static constexpr uint32_t kSyncQueueSize = 10;

  template <typename T>
  T param(const std::string& name, const T& default_value) {
    return declare_parameter<T>(name, default_value);
  }

  void loadParameters() {
    world_frame_ = param<std::string>("world_frame", world_frame_);
    ground_topic_ = param<std::string>("ground_topic", ground_topic_);
    nonground_topic_ = param<std::string>("nonground_topic", nonground_topic_);
    map_topic_ = param<std::string>("map_topic", map_topic_);
    stamp_tolerance_ = param<double>("runtime.stamp_tolerance", stamp_tolerance_);
    publish_period_ms_ = param<int>("runtime.publish_period_ms", publish_period_ms_);
    decay_period_ms_ = param<int>("runtime.decay_period_ms", decay_period_ms_);
    tf_timeout_ms_ = param<int>("runtime.tf_timeout_ms", tf_timeout_ms_);
    params_.resolution = param<double>("window.resolution", params_.resolution);
    params_.width = param<double>("window.width", params_.width);
    params_.height = param<double>("window.height", params_.height);
    params_.recenter_distance =
        param<double>("window.recenter_distance", params_.recenter_distance);
    params_.max_range = param<double>("window.max_range", params_.max_range);
    params_.clear_min_z = param<double>("z.clear_min", params_.clear_min_z);
    params_.clear_max_z = param<double>("z.clear_max", params_.clear_max_z);
    params_.obstacle_min_z = param<double>("z.obstacle_min", params_.obstacle_min_z);
    params_.obstacle_max_z = param<double>("z.obstacle_max", params_.obstacle_max_z);
    params_.obstacle_near_range =
        param<double>("z.obstacle_near_range", params_.obstacle_near_range);
    params_.obstacle_min_points_near =
        param<int>("z.obstacle_min_points_near", params_.obstacle_min_points_near);
    params_.occupied_log_odds = param<double>("fuse.occupied_log_odds", params_.occupied_log_odds);
    params_.free_log_odds = param<double>("fuse.free_log_odds", params_.free_log_odds);
    params_.min_log_odds = param<double>("fuse.min_log_odds", params_.min_log_odds);
    params_.max_log_odds = param<double>("fuse.max_log_odds", params_.max_log_odds);
    params_.free_ray_occupied_delta =
        param<double>("fuse.free_ray_occupied_delta", params_.free_ray_occupied_delta);
    params_.ground_relative = param<bool>("z.ground_relative", params_.ground_relative);
    params_.ground_radius = param<double>("z.ground_radius", params_.ground_radius);
    params_.ground_fit_band = param<double>("z.ground_fit_band", params_.ground_fit_band);
    params_.ground_max_slope = param<double>("z.ground_max_slope", params_.ground_max_slope);
    params_.ground_smoothing = param<double>("z.ground_smoothing", params_.ground_smoothing);
    params_.ground_max_step = param<double>("z.ground_max_step", params_.ground_max_step);
    params_.blind_hold_sec = param<double>("fuse.blind_hold_sec", params_.blind_hold_sec);
    params_.occupied_decay = param<double>("fuse.occupied_decay", params_.occupied_decay);
    params_.free_decay = param<double>("fuse.free_decay", params_.free_decay);
    params_.min_component_cells =
        param<int>("fuse.min_component_cells", params_.min_component_cells);
    params_.raycast_dedupe_deg =
        param<double>("fuse.raycast_dedupe_deg", params_.raycast_dedupe_deg);
    params_.inflation_radius = param<double>("inflation.radius", params_.inflation_radius);
    params_.inflation_radius = std::max(0.0, params_.inflation_radius);
    obstacle_topic_ = param<std::string>("obstacle_topic", obstacle_topic_);
    publish_period_ms_ = std::max(50, publish_period_ms_);
    decay_period_ms_ = std::max(50, decay_period_ms_);
    tf_timeout_ms_ = std::max(0, tf_timeout_ms_);
  }

  void applyDecay() {
    double now_sec = 0.0;
    {
      std::lock_guard<std::mutex> lock(costmap_mutex_);
      now_sec = now().seconds();
      if (!started_) return;
      costmap_->decay(now_sec);
    }
    publishMap(false);
  }

  void syncCallback(const CloudMsg::ConstSharedPtr& ground_msg,
                    const CloudMsg::ConstSharedPtr& nonground_msg) {
    if (ground_msg->data.empty() && nonground_msg->data.empty()) return;
    PointCloudT ground;
    try {
      if (!ground_msg->data.empty()) pcl::fromROSMsg(*ground_msg, ground);
    } catch (const std::exception& exception) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "ground cloud conversion failed: %s", exception.what());
      return;
    }
    PointCloudT nonground;
    try {
      if (!nonground_msg->data.empty()) pcl::fromROSMsg(*nonground_msg, nonground);
    } catch (const std::exception& exception) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "nonground cloud conversion failed: %s", exception.what());
      return;
    }
    // 同步器已保证 |Δstamp| <= runtime.stamp_tolerance;与原实现一致,用 nonground
    // 的 header 时间戳/坐标系做 TF 查询,高度带/地面拟合/更新流程不变。
    updateFromPair(ground, nonground, rclcpp::Time(nonground_msg->header.stamp),
                   nonground_msg->header.frame_id);
  }

  void updateFromPair(const PointCloudT& ground, const PointCloudT& nonground,
                      const rclcpp::Time& stamp, const std::string& frame_id) {
    try {
      const bool ready = tf_buffer_.canTransform(
          world_frame_, frame_id, stamp,
          tf2::durationFromSec(tf_timeout_ms_ > 0 ? static_cast<double>(tf_timeout_ms_) / 1000.0
                                                  : 0.0));
      if (!ready) return;
      const auto transform = tf_buffer_.lookupTransform(
          world_frame_, frame_id, stamp, tf2::Duration(0));
      const Eigen::Isometry3d sensor_to_map = tf2::transformToEigen(transform.transform);

      const double start = static_cast<double>(now().seconds());
      {
        std::lock_guard<std::mutex> lock(costmap_mutex_);
        robot_x_ = sensor_to_map.translation().x();
        robot_y_ = sensor_to_map.translation().y();
        if (costmap_->needsRecenter(robot_x_, robot_y_)) {
          costmap_->recenter(robot_x_, robot_y_);
        }
        const auto version_before_update = costmap_->version();
        costmap_->update(ground, nonground, sensor_to_map, start);
        if (costmap_->version() != version_before_update) {
          last_observation_stamp_ = stamp;
          started_ = true;
        }
        if (!started_ && params_.ground_relative) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                               "waiting for a valid ground plane within %.2f m",
                               params_.ground_radius);
        }
        if (params_.ground_relative) {
          RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 5000,
                                "costmap occupied=%zu ground_z=%+.2f m relative_z=%s",
                                costmap_->occupiedCells(), costmap_->groundZ(),
                                costmap_->hasGround() ? "on" : "off");
        }
      }
    } catch (const std::exception& exception) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "costmap update skipped: %s",
                           exception.what());
    }
  }

  void publishMap(bool force) {
    rclcpp::Time observation_stamp{0, 0, RCL_ROS_TIME};
    {
      std::lock_guard<std::mutex> lock(costmap_mutex_);
      if (!started_) return;
      const uint64_t version = costmap_->version();
      if (!force && published_ && version == published_version_) return;
      costmap_->takeSnapshot(&snapshot_);
      observation_stamp = last_observation_stamp_;
      published_version_ = version;
    }
    const rclcpp::Time stamp = now();
    map_pub_->publish(RollingCostmap::toMessage(snapshot_, world_frame_, stamp));
    // Re-publishing after decay or a clear must not make sensor data appear newer.
    obstacle_pub_->publish(
        RollingCostmap::toObstacleMessage(snapshot_, world_frame_, observation_stamp));
    published_ = true;
  }

  CostmapParams params_;
  std::unique_ptr<RollingCostmap> costmap_;
  std::string world_frame_ = "map";
  std::string ground_topic_ = "/ground_segmentation/ground";
  std::string nonground_topic_ = "/ground_segmentation/nonground";
  std::string map_topic_ = "/costmap_2d/grid";
  std::string obstacle_topic_ = "/costmap_2d/obstacle_grid";
  double stamp_tolerance_ = 0.05;
  int publish_period_ms_ = 200;
  int decay_period_ms_ = 200;
  int tf_timeout_ms_ = 100;
  tf2_ros::Buffer tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  // 析构顺序:sync_ 在 filter 之后声明,先于两个 Subscriber 销毁,避免悬空回调。
  std::shared_ptr<message_filters::Subscriber<CloudMsg>> ground_filter_;
  std::shared_ptr<message_filters::Subscriber<CloudMsg>> nonground_filter_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr obstacle_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_service_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr decay_timer_;
  rclcpp::CallbackGroup::SharedPtr io_group_;
  rclcpp::CallbackGroup::SharedPtr output_group_;
  std::mutex costmap_mutex_;
  double robot_x_ = 0.0;
  double robot_y_ = 0.0;
  bool started_ = false;
  rclcpp::Time last_observation_stamp_{0, 0, RCL_ROS_TIME};

  CostmapSnapshot snapshot_;
  uint64_t published_version_ = 0;
  bool published_ = false;
};

}
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<costmap_2d::CostmapNode>();

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
