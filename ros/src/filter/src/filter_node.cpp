#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "filter/detection_gate.hpp"
#include "filter/pedestrian_filter.hpp"
#include "filter/point_cloud_utils.hpp"
#include "filter/self_filter.hpp"

namespace filter {
namespace {

struct PoseSample {
  double stamp = 0.0;
  Eigen::Vector3f translation = Eigen::Vector3f::Zero();
  Eigen::Matrix3f rotation = Eigen::Matrix3f::Identity();
};

class DynamicFilterNode : public rclcpp::Node {
 public:
  DynamicFilterNode() : Node("filter") {
    loadParameters();
    voxel_params_.voxel_size = param<double>("filter.voxel_size", voxel_params_.voxel_size);
    voxel_params_.min_range = param<double>("filter.min_range", voxel_params_.min_range);
    voxel_params_.max_range = param<double>("filter.max_range", voxel_params_.max_range);
    voxel_params_.min_height = param<double>("filter.min_height", voxel_params_.min_height);
    voxel_params_.max_height = param<double>("filter.max_height", voxel_params_.max_height);
    voxel_params_.azimuth_step_deg =
        param<double>("filter.azimuth_step_deg", voxel_params_.azimuth_step_deg);
    voxel_params_.elevation_step_deg =
        param<double>("filter.elevation_step_deg", voxel_params_.elevation_step_deg);
    voxel_params_.max_rays_per_frame =
        param<int>("filter.max_rays_per_frame", voxel_params_.max_rays_per_frame);
    voxel_params_.free_frames_threshold =
        param<int>("filter.free_frames_threshold", voxel_params_.free_frames_threshold);
    voxel_params_.free_label_score =
        param<int>("filter.free_label_score", voxel_params_.free_label_score);
    voxel_params_.occupied_score = param<int>("filter.occupied_score", voxel_params_.occupied_score);
    voxel_params_.free_score = param<int>("filter.free_score", voxel_params_.free_score);
    voxel_params_.min_score = param<int>("filter.min_score", voxel_params_.min_score);
    voxel_params_.max_score = param<int>("filter.max_score", voxel_params_.max_score);
    voxel_params_.occupied_recent_gain =
        param<int>("filter.occupied_recent_gain", voxel_params_.occupied_recent_gain);
    voxel_params_.cluster_radius = param<double>("filter.cluster_radius", voxel_params_.cluster_radius);
    voxel_params_.relearn_frames = param<int>("filter.relearn_frames", voxel_params_.relearn_frames);
    voxel_params_.decay_period_frames =
        param<int>("filter.decay_period_frames", voxel_params_.decay_period_frames);
    voxel_params_.max_voxels = param<double>("filter.max_voxels", voxel_params_.max_voxels);
    pedestrian_params_.cell_size =
        param<double>("pedestrian.cell_size", pedestrian_params_.cell_size);
    pedestrian_params_.min_points =
        param<int>("pedestrian.min_points", pedestrian_params_.min_points);
    pedestrian_params_.max_width = param<double>("pedestrian.max_width", pedestrian_params_.max_width);
    pedestrian_params_.max_depth = param<double>("pedestrian.max_depth", pedestrian_params_.max_depth);
    pedestrian_params_.min_extent =
        param<double>("pedestrian.min_extent", pedestrian_params_.min_extent);
    pedestrian_params_.max_extent =
        param<double>("pedestrian.max_extent", pedestrian_params_.max_extent);
    pedestrian_params_.max_footprint =
        param<double>("pedestrian.max_footprint", pedestrian_params_.max_footprint);
    pedestrian_params_.min_aspect =
        param<double>("pedestrian.min_aspect", pedestrian_params_.min_aspect);
    pedestrian_params_.keep_unmatched =
        param<bool>("pedestrian.keep_unmatched", pedestrian_params_.keep_unmatched);
    self_params_.enabled = param<bool>("self.enabled", self_params_.enabled);
    self_params_.min_x = param<double>("self.min_x", self_params_.min_x);
    self_params_.max_x = param<double>("self.max_x", self_params_.max_x);
    self_params_.min_y = param<double>("self.min_y", self_params_.min_y);
    self_params_.max_y = param<double>("self.max_y", self_params_.max_y);
    self_params_.min_z = param<double>("self.min_z", self_params_.min_z);
    self_params_.max_z = param<double>("self.max_z", self_params_.max_z);
    self_params_.margin = param<double>("self.margin", self_params_.margin);
    self_params_.min_range = param<double>("self.min_range", self_params_.min_range);
    detection_params_.enabled = param<bool>("detection.enabled", detection_params_.enabled);
    detection_params_.expand = param<double>("detection.expand", detection_params_.expand);
    detection_params_.timeout = param<double>("detection.timeout", detection_params_.timeout);
    detection_params_.min_height =
        param<double>("detection.min_height", detection_params_.min_height);
    detection_params_.max_height =
        param<double>("detection.max_height", detection_params_.max_height);
    detection_params_.min_size = param<double>("detection.min_size", detection_params_.min_size);

    filter_ = std::make_unique<PedestrianFilter>(voxel_params_, pedestrian_params_);
    self_filter_ = std::make_unique<SelfFilter>(self_params_);
    detection_gate_ = std::make_unique<DetectionGate>(detection_params_);

    // odom+cloud 配对从手写 deque/线性扫描改为 message_filters.ApproximateTime。
    // QoS 与原来的 SensorDataQoS 一致(best effort/volatile/keep last 5)。
    odom_filter_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(
        this, odom_topic_, rmw_qos_profile_sensor_data);
    // 位姿缓存仍按原始 odom 逐帧写入,detectionCallback 的最近邻查找语义不变。
    odom_filter_->registerCallback(&DynamicFilterNode::odomCallback, this);
    cloud_filter_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>(
        this, cloud_topic_, rmw_qos_profile_sensor_data);
    cloud_filter_->registerCallback(&DynamicFilterNode::publishSelfFilteredCloud, this);
    // 30 帧:10 Hz cloud ≈ 3 s、100 Hz odom ≈ 0.3 s,等价于原来 200 帧位姿缓存里
    // “总能找到最近邻”的可用窗口,又不会像无限队列那样无界等待。
    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
        SyncPolicy(kSyncQueueSize), *odom_filter_, *cloud_filter_);
    // 不设置 max interval: 同步器总是交出最近邻配对,由回调按 stamp_tolerance_ 判定
    // “无匹配”(原样发布 + WARN),与原手写实现的无匹配回退一致。
    sync_->registerCallback(&DynamicFilterNode::syncCallback, this);
    detection_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
        detection_topic_, rclcpp::QoS(10),
        [this](const visualization_msgs::msg::MarkerArray::ConstSharedPtr msg) {
          detectionCallback(msg);
        });
    static_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        static_topic_, rclcpp::SensorDataQoS());
    pedestrian_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        pedestrian_topic_, rclcpp::SensorDataQoS());
    self_filtered_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        self_filtered_topic_, rclcpp::SensorDataQoS());
    reset_service_ = create_service<std_srvs::srv::Trigger>(
        "~/reset",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          {
            std::lock_guard<std::mutex> lock(filter_mutex_);
            filter_->reset();
            self_filter_->reset();
            detection_gate_->reset();
            poses_.clear();
          }
          response->success = true;
          response->message = "dynamic filter reset";
        });
    RCLCPP_INFO(get_logger(), "filter started: %s -> %s (self box %s, pedestrian gate on)",
                cloud_topic_.c_str(), static_topic_.c_str(),
                self_params_.enabled ? "on" : "off");
  }

 private:
  using OdomMsg = nav_msgs::msg::Odometry;
  using CloudMsg = sensor_msgs::msg::PointCloud2;
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<OdomMsg, CloudMsg>;
  // ApproximateTime 每个输入各保留 30 帧(见构造函数里的容量说明)。
  static constexpr uint32_t kSyncQueueSize = 30;

  template <typename T>
  T param(const std::string& name, const T& default_value) {
    return declare_parameter<T>(name, default_value);
  }

  void loadParameters() {
    odom_topic_ = param<std::string>("runtime.odom_topic", odom_topic_);
    cloud_topic_ = param<std::string>("runtime.cloud_topic", cloud_topic_);
    cloud_frame_ = param<std::string>("runtime.cloud_frame", cloud_frame_);
    pose_frame_ = param<std::string>("runtime.pose_frame", pose_frame_);
    static_topic_ = param<std::string>("runtime.static_topic", static_topic_);
    pedestrian_topic_ = param<std::string>("runtime.pedestrian_topic", pedestrian_topic_);
    self_filtered_topic_ = param<std::string>("runtime.self_filtered_topic", self_filtered_topic_);
    detection_topic_ = param<std::string>("detection.topic", detection_topic_);
    stamp_tolerance_ = param<double>("runtime.stamp_tolerance", stamp_tolerance_);
    // <=0 关闭周期统计行（WARN 仍按原 100 帧节流），避免刷屏。
    const int log_period = param<int>("runtime.log_period_frames", log_period_frames_);
    log_stats_ = log_period > 0;
    log_period_frames_ = log_period > 0 ? log_period : std::max(1, log_period_frames_);
    max_pose_buffer_ = std::max(1, param<int>("runtime.max_pose_buffer", max_pose_buffer_));
  }

  static double seconds(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
  }

  static PoseSample poseSample(const nav_msgs::msg::Odometry& msg) {
    PoseSample sample;
    sample.stamp = seconds(msg.header.stamp);
    const auto& pose = msg.pose.pose;
    sample.translation = Eigen::Vector3f(static_cast<float>(pose.position.x),
                                         static_cast<float>(pose.position.y),
                                         static_cast<float>(pose.position.z));
    const Eigen::Quaternionf rotation(static_cast<float>(pose.orientation.w),
                                      static_cast<float>(pose.orientation.x),
                                      static_cast<float>(pose.orientation.y),
                                      static_cast<float>(pose.orientation.z));
    sample.rotation = rotation.normalized().toRotationMatrix();
    return sample;
  }

  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    const PoseSample sample = poseSample(*msg);
    std::lock_guard<std::mutex> lock(filter_mutex_);
    if (!poses_.empty() && sample.stamp <= poses_.back().stamp) {
      poses_.clear();
    }
    poses_.push_back(sample);
    while (static_cast<int>(poses_.size()) > max_pose_buffer_) poses_.pop_front();
  }

  void detectionCallback(const visualization_msgs::msg::MarkerArray::ConstSharedPtr msg) {
    std::vector<DetectionBox> boxes;
    boxes.reserve(msg->markers.size());
    const std::string& frame = msg->markers.empty() ? std::string() : msg->markers.front().header.frame_id;
    bool convertible = !msg->markers.empty();
    PoseSample pose;
    {
      std::lock_guard<std::mutex> lock(filter_mutex_);
      const double stamp = seconds(msg->markers.front().header.stamp);
      Eigen::Isometry3f transform = Eigen::Isometry3f::Identity();
      if (frame == pose_frame_) {
        convertible = true;
      } else if (frame == cloud_frame_) {
        convertible = lookupPose(stamp, &pose);
        transform.linear() = pose.rotation;
        transform.translation() = pose.translation;
      } else {
        convertible = false;
      }
      if (!convertible) {
        if (++unmapped_detections_ % static_cast<uint64_t>(log_period_frames_) == 1) {
          RCLCPP_WARN(get_logger(), "detection frame '%s' is neither '%s' nor '%s'; ignored",
                      frame.c_str(), pose_frame_.c_str(), cloud_frame_.c_str());
        }
        return;
      }
      for (const auto& marker : msg->markers) {
        if (marker.action == visualization_msgs::msg::Marker::DELETE ||
            marker.action == visualization_msgs::msg::Marker::DELETEALL) {
          continue;
        }
        if (marker.scale.x <= 0.0 || marker.scale.y <= 0.0 || marker.scale.z <= 0.0) continue;
        DetectionBox box;
        const Eigen::Quaternionf rotation(static_cast<float>(marker.pose.orientation.w),
                                          static_cast<float>(marker.pose.orientation.x),
                                          static_cast<float>(marker.pose.orientation.y),
                                          static_cast<float>(marker.pose.orientation.z));
        Eigen::Isometry3f marker_transform = Eigen::Isometry3f::Identity();
        marker_transform.linear() = rotation.normalized().toRotationMatrix();
        marker_transform.translation() = Eigen::Vector3f(
            static_cast<float>(marker.pose.position.x),
            static_cast<float>(marker.pose.position.y),
            static_cast<float>(marker.pose.position.z));
        const Eigen::Isometry3f transformed = transform * marker_transform;
        box.center = transformed.translation();
        box.rotation = Eigen::Quaternionf(transformed.linear()).normalized();
        box.half_size = Eigen::Vector3f(static_cast<float>(marker.scale.x) * 0.5f,
                                        static_cast<float>(marker.scale.y) * 0.5f,
                                        static_cast<float>(marker.scale.z) * 0.5f);
        boxes.push_back(box);
      }
      detection_gate_->set(boxes, seconds(msg->markers.front().header.stamp));
    }
  }

  bool lookupPose(double stamp, PoseSample* sample) {
    if (poses_.empty()) return false;
    auto best = poses_.begin();
    double best_delta = std::abs(best->stamp - stamp);
    for (auto it = poses_.begin(); it != poses_.end(); ++it) {
      const double delta = std::abs(it->stamp - stamp);
      if (delta < best_delta) {
        best_delta = delta;
        best = it;
      }
    }
    if (best_delta > stamp_tolerance_) return false;
    *sample = *best;
    return true;
  }

  void publishSelfFilteredCloud(const CloudMsg::ConstSharedPtr& msg) {
    std::vector<Eigen::Vector3f> points;
    if (!parsePointCloud2Xyz(*msg, &points)) return;
    std::vector<uint8_t> self_mask;
    self_filter_->filter(points, &self_mask);
    publish(self_filtered_pub_, msg, &self_mask, kKeep);
  }

  void syncCallback(const nav_msgs::msg::Odometry::ConstSharedPtr odom,
                    const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    const auto start = std::chrono::steady_clock::now();
    const size_t total = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
    if (total == 0 || msg->point_step == 0) return;
    std::vector<Eigen::Vector3f> points;
    if (!parsePointCloud2Xyz(*msg, &points)) {
      // 布局不是 float32 x/y/z(或大端/数据截断):退化为原样发布,不做过滤。
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "cloud layout is not float32 x/y/z (point_step=%u); "
                           "publishing unfiltered",
                           msg->point_step);
      publish(static_pub_, msg, nullptr, kKeep);
      return;
    }

    const double cloud_stamp = seconds(msg->header.stamp);
    const PoseSample pose = poseSample(*odom);
    // OctoMap has 16-bit keys centered at the origin. Leave room for each ray endpoint.
    const double octomap_limit = 32768.0 * std::max(0.05, voxel_params_.voxel_size) -
                                 voxel_params_.max_range;
    if (!pose.translation.allFinite() || !pose.rotation.allFinite() ||
        pose.translation.cwiseAbs().maxCoeff() >= octomap_limit) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "localization pose outside dynamic filter bounds; dropping static scan");
      return;
    }
    // 同步器交出的是时间戳最近邻 odom;沿用原 lookupPose 的窗口判定:
    // 超出 stamp_tolerance_ 视为无匹配,原样发布,不阻塞、不丢帧。
    if (std::abs(pose.stamp - cloud_stamp) > stamp_tolerance_) {
      ++missing_pose_frames_;
      if (missing_pose_frames_ % static_cast<uint64_t>(log_period_frames_) == 1) {
        RCLCPP_WARN(get_logger(), "no odometry within %.3f s for cloud %.3f; publishing unfiltered",
                    stamp_tolerance_, cloud_stamp);
      }
      publish(static_pub_, msg, nullptr, kKeep);
      return;
    }

    std::vector<uint8_t> self_mask;
    const SelfFilterStats self_stats = self_filter_->filter(points, &self_mask);

    std::vector<uint8_t> state(total, kKeep);
    {
      std::lock_guard<std::mutex> lock(filter_mutex_);
      for (size_t index = 0; index < total; ++index) {
        if (self_mask[index] != 0) state[index] = kSelf;
      }
    }

    std::vector<Eigen::Vector3f> world;
    std::vector<int32_t> kept;
    world.reserve(total - self_stats.self_points);
    kept.reserve(total - self_stats.self_points);
    for (size_t index = 0; index < total; ++index) {
      if (state[index] != kKeep) continue;
      world.push_back(pose.rotation * points[index] + pose.translation);
      kept.push_back(static_cast<int32_t>(index));
    }

    std::vector<uint8_t> detection_mask;
    size_t detected = 0;
    {
      std::lock_guard<std::mutex> lock(filter_mutex_);
      detected = detection_gate_->filter(world, cloud_stamp, &detection_mask);
    }
    for (size_t slot = 0; slot < kept.size(); ++slot) {
      if (detection_mask[slot] != 0) state[static_cast<size_t>(kept[slot])] = kPedestrian;
    }

    std::vector<Eigen::Vector3f> visible;
    std::vector<int32_t> visible_index;
    visible.reserve(world.size() - detected);
    visible_index.reserve(world.size() - detected);
    for (size_t slot = 0; slot < world.size(); ++slot) {
      if (detection_mask[slot] != 0) continue;
      visible.push_back(world[slot]);
      visible_index.push_back(kept[slot]);
    }

    std::vector<uint8_t> mask;
    PedestrianStats stats;
    if (!visible.empty()) {
      std::lock_guard<std::mutex> lock(filter_mutex_);
      stats = filter_->filter(visible, pose.translation, &mask);
      for (size_t slot = 0; slot < visible_index.size(); ++slot) {
        if (mask[slot] != 0) state[static_cast<size_t>(visible_index[slot])] = kPedestrian;
      }
      stats.pedestrian_points += detected;
    }

    publish(static_pub_, msg, &state, kKeep);
    publish(pedestrian_pub_, msg, &state, kPedestrian);

    const auto elapsed = std::chrono::duration<double, std::milli>(
                             std::chrono::steady_clock::now() - start)
                             .count();
    ++frame_count_;
    total_points_ += total;
    total_pedestrian_ += stats.pedestrian_points;
    total_self_ += self_stats.self_points;
    total_detected_ += detected;
    if (log_stats_ && frame_count_ % static_cast<uint64_t>(log_period_frames_) == 0) {
      RCLCPP_INFO(get_logger(),
                  "frames=%zu points=%.0f self=%.0f detected=%.0f pedestrians=%.0f "
                  "clusters=%zu rays=%zu voxels=%zu rate=%.2f%% time=%.2f ms",
                  frame_count_, static_cast<double>(total_points_) / frame_count_,
                  static_cast<double>(total_self_) / frame_count_,
                  static_cast<double>(total_detected_) / frame_count_,
                  static_cast<double>(total_pedestrian_) / frame_count_, stats.clusters,
                  stats.voxel.rays, filter_->mapVoxels(),
                  100.0 * static_cast<double>(total_pedestrian_) /
                      std::max<double>(1.0, static_cast<double>(total_points_)),
                  elapsed);
    }
  }

  static constexpr uint8_t kKeep = 0;
  static constexpr uint8_t kPedestrian = 1;
  static constexpr uint8_t kSelf = 2;

  void publish(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& publisher,
               const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg,
               const std::vector<uint8_t>* state, uint8_t wanted) {
    sensor_msgs::msg::PointCloud2 out;
    const uint8_t* mask = state == nullptr ? nullptr : state->data();
    if (!buildMaskedPointCloud2(*msg, mask, wanted, &out)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "cannot build filtered PointCloud2 (point_step=%u); publishing empty",
                            msg->point_step);
      out = sensor_msgs::msg::PointCloud2();
      out.header = msg->header;
    }
    publisher->publish(out);
  }

  std::string odom_topic_ = "/aft_mapped_to_init";
  std::string cloud_topic_ = "/cloud_registered_body";
  std::string static_topic_ = "/filter/cloud_static";
  std::string pedestrian_topic_ = "/filter/cloud_pedestrian";
  std::string self_filtered_topic_ = "/filter/cloud_self_filtered";
  std::string detection_topic_ = "/filter/pedestrian_boxes";
  std::string pose_frame_ = "camera_init";
  std::string cloud_frame_ = "body";
  double stamp_tolerance_ = 0.05;
  int log_period_frames_ = 100;
  bool log_stats_ = true;
  int max_pose_buffer_ = 200;

  FilterParams voxel_params_;
  PedestrianParams pedestrian_params_;
  SelfFilterParams self_params_;
  DetectionGateParams detection_params_;
  std::unique_ptr<PedestrianFilter> filter_;
  std::unique_ptr<SelfFilter> self_filter_;
  std::unique_ptr<DetectionGate> detection_gate_;
  std::deque<PoseSample> poses_;
  std::mutex filter_mutex_;

  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr detection_sub_;
  // 析构顺序:sync_ 在 filter 之后声明,先于两个 Subscriber 销毁,避免悬空回调。
  std::shared_ptr<message_filters::Subscriber<OdomMsg>> odom_filter_;
  std::shared_ptr<message_filters::Subscriber<CloudMsg>> cloud_filter_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr static_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pedestrian_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr self_filtered_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;

  uint64_t frame_count_ = 0;
  uint64_t missing_pose_frames_ = 0;
  uint64_t total_points_ = 0;
  uint64_t total_pedestrian_ = 0;
  uint64_t total_self_ = 0;
  uint64_t total_detected_ = 0;
  uint64_t unmapped_detections_ = 0;
};

}

}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<filter::DynamicFilterNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
