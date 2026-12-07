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

#include "occupancy_map_2d/grid.hpp"

namespace occupancy_map_2d {
namespace {

using CloudMsg = sensor_msgs::msg::PointCloud2;

class OccupancyMap2DNode : public rclcpp::Node {
 public:
  OccupancyMap2DNode() : Node("occupancy_map_2d"), tf_buffer_(get_clock()) {
    loadParameters();
    grid_ = std::make_unique<OccupancyGrid2D>(params_);
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);

    io_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    output_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = io_group_;
    // ground/nonground 由同一分割帧发布、header 时间戳完全相同,用手写“两回调互补”配对
    // 改为 message_filters。这里用 ApproximateTime + max_interval=runtime.stamp_tolerance:
    // 正常帧 Δstamp=0 与 ExactTime 等价,但保留参数语义与单边丢帧后的自恢复能力
    // (原实现即按 |Δ|≤tol 配对,超过就丢旧的一边)。QoS 保持 SensorDataQoS(best effort)。
    ground_filter_ = std::make_shared<message_filters::Subscriber<CloudMsg>>(
        this, ground_topic_, rmw_qos_profile_sensor_data, sub_options);
    nonground_filter_ = std::make_shared<message_filters::Subscriber<CloudMsg>>(
        this, nonground_topic_, rmw_qos_profile_sensor_data, sub_options);
    // 10 帧:10 Hz 下 ≈1 s,覆盖单边丢帧后的重同步;原实现只保留最新一帧,
    // 不需要更大的积压。
    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
        SyncPolicy(kSyncQueueSize), *ground_filter_, *nonground_filter_);
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(stamp_tolerance_));
    sync_->registerCallback(&OccupancyMap2DNode::syncCallback, this);
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
        map_topic_, rclcpp::QoS(1).transient_local().reliable());
    clear_service_ = create_service<std_srvs::srv::Trigger>(
        "~/clear",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          {
            std::lock_guard<std::mutex> lock(grid_mutex_);
            grid_->clear();
          }
          publishMap(true);
          response->success = true;
          response->message = "occupancy grid cleared";
        },
        rclcpp::ServicesQoS(), output_group_);
    publish_timer_ = create_wall_timer(
        std::chrono::milliseconds(publish_period_ms_), [this]() { publishMap(false); },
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
    tf_timeout_ms_ = param<int>("runtime.tf_timeout_ms", tf_timeout_ms_);
    params_.resolution = param<double>("grid.resolution", params_.resolution);
    params_.width = param<double>("grid.width", params_.width);
    params_.height = param<double>("grid.height", params_.height);
    params_.origin_x = param<double>("grid.origin_x", params_.origin_x);
    params_.origin_y = param<double>("grid.origin_y", params_.origin_y);
    params_.max_range = param<double>("grid.max_range", params_.max_range);
    params_.obstacle_min_height =
        param<double>("grid.obstacle_min_height", params_.obstacle_min_height);
    params_.obstacle_max_height =
        param<double>("grid.obstacle_max_height", params_.obstacle_max_height);
    params_.occupied_log_odds =
        param<double>("grid.occupied_log_odds", params_.occupied_log_odds);
    params_.free_log_odds = param<double>("grid.free_log_odds", params_.free_log_odds);
    params_.min_log_odds = param<double>("grid.min_log_odds", params_.min_log_odds);
    params_.max_log_odds = param<double>("grid.max_log_odds", params_.max_log_odds);
    params_.occupied_probability =
        param<double>("grid.occupied_probability", params_.occupied_probability);
    params_.ray_block_probability =
        param<double>("grid.ray_block_probability", params_.ray_block_probability);
    params_.free_ray_occupied_delta =
        param<double>("grid.free_ray_occupied_delta", params_.free_ray_occupied_delta);
    params_.occupied_confirm_sec =
        param<double>("grid.occupied_confirm_sec", params_.occupied_confirm_sec);
    params_.occupied_confirm_max_gap_sec = param<double>(
        "grid.occupied_confirm_max_gap_sec", params_.occupied_confirm_max_gap_sec);
    params_.occupied_confirm_min_hits =
        param<int>("grid.occupied_confirm_min_hits", params_.occupied_confirm_min_hits);
    params_.occupied_confirm_clear_frames =
        param<int>("grid.occupied_confirm_clear_frames", params_.occupied_confirm_clear_frames);
    params_.occupied_patience_frames =
        param<int>("grid.occupied_patience_frames", params_.occupied_patience_frames);
    params_.min_component_cells =
        param<int>("grid.min_component_cells", params_.min_component_cells);
    params_.raycast_dedupe_deg =
        param<double>("grid.raycast_dedupe_deg", params_.raycast_dedupe_deg);
    publish_period_ms_ = std::max(50, publish_period_ms_);

    tf_timeout_ms_ = std::max(0, tf_timeout_ms_);
    params_.raycast_dedupe_deg = std::max(0.0, params_.raycast_dedupe_deg);
  }

  void syncCallback(const CloudMsg::ConstSharedPtr& ground_msg,
                    const CloudMsg::ConstSharedPtr& nonground_msg) {
    auto ground = std::make_shared<PointCloudT>();
    try {
      pcl::fromROSMsg(*ground_msg, *ground);
    } catch (const std::exception& exception) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "ground cloud conversion failed: %s", exception.what());
      return;
    }
    auto nonground = std::make_shared<PointCloudT>();
    try {
      pcl::fromROSMsg(*nonground_msg, *nonground);
    } catch (const std::exception& exception) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "nonground cloud conversion failed: %s", exception.what());
      return;
    }
    // 同步器已保证 |Δstamp| <= runtime.stamp_tolerance;与原实现一致,用 nonground
    // 的 header 时间戳/坐标系做 TF 查询,高度带与更新流程不变。
    updateFromPair(*ground, *nonground, rclcpp::Time(nonground_msg->header.stamp),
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

      {
        std::lock_guard<std::mutex> lock(grid_mutex_);
        grid_->update(ground, nonground, sensor_to_map, stamp.seconds());
      }
    } catch (const std::exception& exception) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "occupancy update skipped: %s", exception.what());
    }
  }

  void publishMap(bool force) {
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      const uint64_t version = grid_->version();
      if (!force && published_ && version == published_version_) return;
      grid_->takeSnapshot(&snapshot_);
      published_version_ = version;
    }
    map_pub_->publish(OccupancyGrid2D::toMessage(snapshot_, world_frame_, now()));
    published_ = true;
  }

  GridParams params_;
  std::unique_ptr<OccupancyGrid2D> grid_;
  std::string world_frame_ = "map";
  std::string ground_topic_ = "/ground_segmentation/ground";
  std::string nonground_topic_ = "/ground_segmentation/nonground";
  std::string map_topic_ = "/occupancy_map_2d/map";
  double stamp_tolerance_ = 0.05;
  int publish_period_ms_ = 1000;
  int tf_timeout_ms_ = 100;
  tf2_ros::Buffer tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  // 析构顺序:sync_ 在 filter 之后声明,先于两个 Subscriber 销毁,避免悬空回调。
  std::shared_ptr<message_filters::Subscriber<CloudMsg>> ground_filter_;
  std::shared_ptr<message_filters::Subscriber<CloudMsg>> nonground_filter_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_service_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::CallbackGroup::SharedPtr io_group_;
  rclcpp::CallbackGroup::SharedPtr output_group_;
  std::mutex grid_mutex_;

  GridSnapshot snapshot_;
  uint64_t published_version_ = 0;
  bool published_ = false;
};

}
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<occupancy_map_2d::OccupancyMap2DNode>();

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
