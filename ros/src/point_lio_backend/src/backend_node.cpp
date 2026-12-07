#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <pcl/io/pcd_io.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "point_lio_backend/floor_filter.hpp"
#include "point_lio_backend/keyframe_manager.hpp"
#include "point_lio_backend/loop_detector.hpp"
#include "point_lio_backend/map_voxel.hpp"
#include "point_lio_backend/multiview_floor_filter.hpp"
#include "point_lio_backend/pose_graph.hpp"
#include "point_lio_backend/scan_context.hpp"
#include "point_lio_backend/types.hpp"
#include "point_lio_backend/wall_alignment.hpp"

namespace point_lio_backend {
namespace {

rclcpp::Time toRosTime(double seconds) {
  if (!std::isfinite(seconds) || seconds <= 0.0) {
    return rclcpp::Time(0, 0, RCL_ROS_TIME);
  }
  const double whole = std::floor(seconds);
  const int32_t sec = static_cast<int32_t>(whole);
  const uint32_t nanosec =
      static_cast<uint32_t>(std::llround((seconds - whole) * 1.0e9));
  return rclcpp::Time(sec, nanosec, RCL_ROS_TIME);
}

Eigen::Isometry3d odomPoseToEigen(const nav_msgs::msg::Odometry& odom) {
  geometry_msgs::msg::Transform transform;
  transform.translation.x = odom.pose.pose.position.x;
  transform.translation.y = odom.pose.pose.position.y;
  transform.translation.z = odom.pose.pose.position.z;
  transform.rotation = odom.pose.pose.orientation;
  return tf2::transformToEigen(transform);
}

}  // namespace

struct PendingPair {
  double stamp = 0.0;
  int64_t stamp_ns = 0;
  Eigen::Isometry3d pose_raw = Eigen::Isometry3d::Identity();
  PointCloudPtr cloud;
};

struct WaitingCloud {
  double stamp = 0.0;
  int64_t stamp_ns = 0;
  PointCloudPtr cloud;
};

struct StartupWallScan {
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  PointCloudT points;
};

class BackendNode : public rclcpp::Node {
 public:
  BackendNode() : Node("point_lio_backend") {
    loadParameters();
    wall_alignment_pending_.store(params_.wall_align);
    scan_context_ = std::make_unique<ScanContext>(params_.scan_context);
    loop_detector_ = std::make_unique<LoopDetector>(params_.scan_context, params_.icp);
    pose_graph_ = std::make_unique<PoseGraph>(params_.graph);
    keyframe_manager_ = std::make_unique<KeyframeManager>(params_.keyframe);
    if (params_.floor_filter.enabled) {
      if (params_.floor_filter.mode == "multiview") {
        multiview_floor_filter_.emplace(params_.floor_filter);
      } else {
        floor_filter_.emplace(params_.floor_filter);
      }
    }
    createInterfaces();
    worker_ = std::thread([this]() { workerLoop(); });
    RCLCPP_INFO(get_logger(),
                "point_lio_backend started: odom=%s cloud=%s world=%s kf[max=%d] queue=%d",
                params_.odom_topic.c_str(), params_.cloud_topic.c_str(),
                params_.world_frame.c_str(), params_.keyframe.max_keyframes,
                params_.runtime.pending_clouds);
  }

  ~BackendNode() override {
    stop_.store(true);
    queue_cv_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
    }
    // worker 已 join 后落盘：信号回调里拿不到 worker 的独占权
    saveMapPcd("shutdown");
  }

 private:
  // ── 参数
  template <typename T>
  T declareParam(const std::string& name, const T& default_value) {
    return this->declare_parameter<T>(name, default_value);
  }

  void loadParameters() {
    params_.world_frame = declareParam<std::string>("world_frame", params_.world_frame);
    params_.odom_frame = declareParam<std::string>("odom_frame", params_.odom_frame);
    params_.body_frame = declareParam<std::string>("body_frame", params_.body_frame);
    params_.odom_topic = declareParam<std::string>("odom_topic", params_.odom_topic);
    params_.cloud_topic = declareParam<std::string>("cloud_topic", params_.cloud_topic);
    params_.path_topic = declareParam<std::string>("path_topic", params_.path_topic);
    params_.odom_out_topic =
        declareParam<std::string>("odom_out_topic", params_.odom_out_topic);
    params_.map_topic = declareParam<std::string>("map_topic", params_.map_topic);
    params_.loop_marker_topic =
        declareParam<std::string>("loop_marker_topic", params_.loop_marker_topic);
    params_.status_topic = declareParam<std::string>("status_topic", params_.status_topic);

    auto& kf = params_.keyframe;
    kf.min_distance = declareParam<double>("keyframe.min_distance", kf.min_distance);
    kf.min_rotation_deg =
        declareParam<double>("keyframe.min_rotation_deg", kf.min_rotation_deg);
    kf.max_interval_sec =
        declareParam<double>("keyframe.max_interval_sec", kf.max_interval_sec);
    kf.min_interval_sec =
        declareParam<double>("keyframe.min_interval_sec", kf.min_interval_sec);
    kf.submap_frames = declareParam<int>("keyframe.submap_frames", kf.submap_frames);
    kf.submap_voxel = declareParam<double>("keyframe.submap_voxel", kf.submap_voxel);
    kf.max_keyframes = declareParam<int>("keyframe.max_keyframes", kf.max_keyframes);

    auto& sc = params_.scan_context;
    sc.rings = declareParam<int>("scan_context.rings", sc.rings);
    sc.sectors = declareParam<int>("scan_context.sectors", sc.sectors);
    sc.max_radius = declareParam<double>("scan_context.max_radius", sc.max_radius);
    sc.ring_key_threshold =
        declareParam<double>("scan_context.ring_key_threshold", sc.ring_key_threshold);
    sc.sc_distance_threshold =
        declareParam<double>("scan_context.sc_distance_threshold", sc.sc_distance_threshold);
    sc.top_candidates = declareParam<int>("scan_context.top_candidates", sc.top_candidates);
    sc.min_index_gap = declareParam<int>("scan_context.min_index_gap", sc.min_index_gap);
    sc.min_time_gap_sec =
        declareParam<double>("scan_context.min_time_gap_sec", sc.min_time_gap_sec);
    sc.min_travel_m = declareParam<double>("scan_context.min_travel_m", sc.min_travel_m);

    auto& icp = params_.icp;
    icp.coarse_correspondence =
        declareParam<double>("icp.coarse_correspondence", icp.coarse_correspondence);
    icp.max_correspondence =
        declareParam<double>("icp.max_correspondence", icp.max_correspondence);
    icp.max_iterations = declareParam<int>("icp.max_iterations", icp.max_iterations);
    icp.coarse_iterations =
        declareParam<int>("icp.coarse_iterations", icp.coarse_iterations);
    icp.match_voxel = declareParam<double>("icp.match_voxel", icp.match_voxel);
    icp.max_match_points =
        declareParam<int>("icp.max_match_points", icp.max_match_points);
    icp.stop_at_first = declareParam<bool>("icp.stop_at_first", icp.stop_at_first);
    icp.time_budget_ms = declareParam<double>("icp.time_budget_ms", icp.time_budget_ms);
    icp.max_fitness = declareParam<double>("icp.max_fitness", icp.max_fitness);
    icp.max_fitness_weak = declareParam<double>("icp.max_fitness_weak", icp.max_fitness_weak);
    icp.min_inlier_ratio_weak =
        declareParam<double>("icp.min_inlier_ratio_weak", icp.min_inlier_ratio_weak);
    icp.min_inlier_ratio = declareParam<double>("icp.min_inlier_ratio", icp.min_inlier_ratio);
    icp.max_correction_trans =
        declareParam<double>("icp.max_correction_trans", icp.max_correction_trans);
    icp.max_correction_rot_deg =
        declareParam<double>("icp.max_correction_rot_deg", icp.max_correction_rot_deg);
    icp.lock_roll_pitch = declareParam<bool>("icp.lock_roll_pitch", icp.lock_roll_pitch);

    auto& graph = params_.graph;
    graph.odom_trans_sigma =
        declareParam<double>("graph.odom_trans_sigma", graph.odom_trans_sigma);
    graph.odom_rot_sigma_deg =
        declareParam<double>("graph.odom_rot_sigma_deg", graph.odom_rot_sigma_deg);
    graph.loop_trans_sigma =
        declareParam<double>("graph.loop_trans_sigma", graph.loop_trans_sigma);
    graph.loop_rot_sigma_deg =
        declareParam<double>("graph.loop_rot_sigma_deg", graph.loop_rot_sigma_deg);
    graph.weak_loop_sigma_scale =
        declareParam<double>("graph.weak_loop_sigma_scale", graph.weak_loop_sigma_scale);
    graph.gravity_sigma_deg =
        declareParam<double>("graph.gravity_sigma_deg", graph.gravity_sigma_deg);
    graph.huber_delta = declareParam<double>("graph.huber_delta", graph.huber_delta);
    graph.max_iterations = declareParam<int>("graph.max_iterations", graph.max_iterations);
    graph.pcm_enabled = declareParam<bool>("graph.pcm_enabled", graph.pcm_enabled);
    graph.pcm_chi2 = declareParam<double>("graph.pcm_chi2", graph.pcm_chi2);

    params_.relocalization.enabled =
        declareParam<bool>("relocalization.enabled", params_.relocalization.enabled);
    require_relocalization_ = declareParam<bool>("relocalization.require_before_tf", false);
    params_.relocalization.correction_topic = declareParam<std::string>(
        "relocalization.correction_topic", params_.relocalization.correction_topic);
    params_.wall_align = declareParam<bool>("wall_align.enabled", params_.wall_align);
    params_.wall_align_wait_sec =
        declareParam<double>("wall_align.wait_sec", params_.wall_align_wait_sec);
    if (!std::isfinite(params_.wall_align_wait_sec) || params_.wall_align_wait_sec <= 0.0) {
      RCLCPP_WARN(get_logger(), "wall_align.wait_sec must be positive and finite; using 4 seconds");
      params_.wall_align_wait_sec = 4.0;
    }

    auto& floor = params_.floor_filter;
    floor.enabled = declareParam<bool>("floor_filter.enabled", floor.enabled);
    floor.mode = declareParam<std::string>("floor_filter.mode", floor.mode);
    if (floor.mode != "local" && floor.mode != "multiview") {
      RCLCPP_WARN(get_logger(), "unknown floor_filter.mode '%s', using local", floor.mode.c_str());
      floor.mode = "local";
    }
    floor.sensor_height_m =
        declareParam<double>("floor_filter.sensor_height_m", floor.sensor_height_m);
    floor.below_plane_m = declareParam<double>("floor_filter.below_plane_m", floor.below_plane_m);

    auto& out = params_.output;
    out.map_publish_period =
        declareParam<double>("output.map_publish_period", out.map_publish_period);
    out.map_voxel = declareParam<double>("output.map_voxel", out.map_voxel);
    out.correction_tau =
        declareParam<double>("output.correction_tau", out.correction_tau);
    out.publish_odom = declareParam<bool>("output.publish_odom", out.publish_odom);
    out.publish_raw_path =
        declareParam<bool>("output.publish_raw_path", out.publish_raw_path);
    out.save_pcd = declareParam<bool>("output.save_pcd", out.save_pcd);
    out.pcd_path = declareParam<std::string>("output.pcd_path", out.pcd_path);
    out.pcd_save_period =
        declareParam<double>("output.pcd_save_period", out.pcd_save_period);

    auto& rt = params_.runtime;
    rt.pending_clouds =
        declareParam<int>("runtime.pending_clouds", rt.pending_clouds);
    rt.reset_on_jump_m =
        declareParam<double>("runtime.reset_on_jump_m", rt.reset_on_jump_m);
    rt.stamp_tolerance_sec =
        declareParam<double>("runtime.stamp_tolerance_sec", rt.stamp_tolerance_sec);
    rt.profile = declareParam<bool>("runtime.profile", rt.profile);

    max_queue_ = static_cast<size_t>(std::max(1, rt.pending_clouds));
    if (rt.stamp_tolerance_sec <= 0.0) {
      rt.stamp_tolerance_sec = 0.05;
    }
    if (params_.keyframe.max_keyframes < 1) {
      params_.keyframe.max_keyframes = 1;
    }
  }

  void createInterfaces() {
    io_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = io_group_;

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        params_.odom_topic, rclcpp::QoS(20),
        [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) { odomCallback(msg); },
        sub_options);
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        params_.cloud_topic, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
          cloudCallback(msg);
        },
        sub_options);
    if (params_.relocalization.enabled) {
      relocalization_sub_ = create_subscription<geometry_msgs::msg::TransformStamped>(
          params_.relocalization.correction_topic, rclcpp::QoS(10),
          [this](const geometry_msgs::msg::TransformStamped::ConstSharedPtr msg) {
            if (require_relocalization_ &&
                (msg->header.frame_id != params_.world_frame ||
                 msg->child_frame_id != params_.odom_frame || msg->header.stamp.sec < 0)) return;
            std::lock_guard<std::mutex> lock(relocalization_mutex_);
            pending_relocalization_ = msg;
          },
          sub_options);
    }

    path_pub_ = create_publisher<nav_msgs::msg::Path>(params_.path_topic, rclcpp::QoS(10));
    path_raw_pub_ =
        create_publisher<nav_msgs::msg::Path>(params_.path_topic + "_raw", rclcpp::QoS(10));
    odom_pub_ =
        create_publisher<nav_msgs::msg::Odometry>(params_.odom_out_topic, rclcpp::QoS(20));
    map_pub_ =
        create_publisher<sensor_msgs::msg::PointCloud2>(params_.map_topic, rclcpp::QoS(1));
    loop_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        params_.loop_marker_topic, rclcpp::QoS(1).transient_local());
    status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        params_.status_topic, rclcpp::QoS(10));

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    tf_timer_ = create_wall_timer(
        std::chrono::milliseconds(50),
        [this]() { tfTimerCallback(); }, timer_group_);
    status_timer_ = create_wall_timer(
        std::chrono::milliseconds(1000),
        [this]() { statusTimerCallback(); }, timer_group_);
  }

  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& msg) {
    try {
      const double stamp = rclcpp::Time(msg->header.stamp).seconds();
      const Eigen::Isometry3d pose = odomPoseToEigen(*msg);

      bool jumped = false;
      {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        if (has_prev_odom_ && params_.runtime.reset_on_jump_m > 0.0) {
          const double jump =
              (pose.translation() - prev_odom_pose_.translation()).norm();
          if (jump > params_.runtime.reset_on_jump_m) {
            jumped = true;
            if (require_relocalization_) {
              relocalization_required_since_.store(rclcpp::Time(msg->header.stamp).nanoseconds());
            }
          }
        }
        latest_odom_pose_ = pose;
        latest_odom_stamp_ = stamp;
        has_odom_ = true;
        prev_odom_pose_ = pose;
        has_prev_odom_ = true;
      }

      if (jumped) {
        RCLCPP_WARN(get_logger(),
                    "odom translation jump > %.2f m, resetting backend graph",
                    params_.runtime.reset_on_jump_m);
        requestReset();
      }

      std::vector<PendingPair> ready;
      {
        std::lock_guard<std::mutex> lock(buffer_mutex_);
        odom_buffer_.emplace_back(stamp, pose);
        while (odom_buffer_.size() > kMaxOdomBuffer) {
          odom_buffer_.pop_front();
        }
        // 先到的点云在等这帧 odom。
        for (auto it = waiting_clouds_.begin(); it != waiting_clouds_.end();) {
          if (std::fabs(it->stamp - stamp) <= params_.runtime.stamp_tolerance_sec) {
            ready.push_back(PendingPair{it->stamp, it->stamp_ns, pose, it->cloud});
            it = waiting_clouds_.erase(it);
          } else {
            ++it;
          }
        }
      }
      for (auto& pair : ready) {
        enqueuePair(std::move(pair));
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "odom callback exception: %s", e.what());
    }
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) {
    try {
      PointCloudPtr cloud(new PointCloudT());
      pcl::fromROSMsg(*msg, *cloud);
      const rclcpp::Time stamp_ros(msg->header.stamp);
      const double stamp = stamp_ros.seconds();
      const int64_t stamp_ns = stamp_ros.nanoseconds();

      bool matched = false;
      Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
      size_t dropped = 0;
      {
        std::lock_guard<std::mutex> lock(buffer_mutex_);
        // 过期的等待点云（没有匹配 odom）丢弃。
        const double ttl = std::max(0.5, 10.0 * params_.runtime.stamp_tolerance_sec);
        while (!waiting_clouds_.empty() &&
               stamp - waiting_clouds_.front().stamp > ttl) {
          waiting_clouds_.pop_front();
          ++dropped;
        }
        // 找 stamp 最近的 odom（一对一消费）。
        auto best = odom_buffer_.end();
        double best_dt = params_.runtime.stamp_tolerance_sec;
        for (auto it = odom_buffer_.begin(); it != odom_buffer_.end(); ++it) {
          const double dt = std::fabs(it->first - stamp);
          if (dt <= best_dt) {
            best_dt = dt;
            best = it;
          }
        }
        if (best != odom_buffer_.end()) {
          pose = best->second;
          odom_buffer_.erase(best);
          matched = true;
        } else {
          // point_lio 可能先发 cloud 再发 odom：短暂缓存等待配对。
          waiting_clouds_.emplace_back(WaitingCloud{stamp, stamp_ns, cloud});
          const size_t max_waiting = std::max<size_t>(8, 4 * max_queue_);
          while (waiting_clouds_.size() > max_waiting) {
            waiting_clouds_.pop_front();
            ++dropped;
          }
        }
      }
      if (dropped > 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "dropped %zu unmatched cloud(s): no odom within %.3f s",
                             dropped, params_.runtime.stamp_tolerance_sec);
      }
      if (matched) {
        enqueuePair(PendingPair{stamp, stamp_ns, pose, cloud});
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "cloud callback exception: %s", e.what());
    }
  }

  void enqueuePair(PendingPair&& pair) {
    bool dropped = false;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (queue_.size() >= max_queue_) {
        queue_.pop_front();
        dropped = true;
      }
      queue_.push_back(std::move(pair));
    }
    if (dropped) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "worker queue full (max %zu), dropped oldest cloud", max_queue_);
    }
    queue_cv_.notify_one();
  }

  void requestReset() {
    reset_requested_.store(true);
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      queue_.clear();
    }
    {
      std::lock_guard<std::mutex> lock(buffer_mutex_);
      waiting_clouds_.clear();
      odom_buffer_.clear();
    }
    queue_cv_.notify_all();
  }

  size_t queueSize() {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    return queue_.size();
  }

  void workerLoop() {
    const auto work_ready = [this]() {
      return stop_.load() || reset_requested_.load() || !queue_.empty();
    };
    while (true) {
      PendingPair job;
      bool has_job = false;
      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        if (wall_input_deadline_) {
          queue_cv_.wait_until(lock, *wall_input_deadline_, work_ready);
        } else if (mapNeedsPublish()) {
          queue_cv_.wait_until(lock, mapPublishDeadline(), work_ready);
        } else {
          queue_cv_.wait(lock, work_ready);
        }
        if (stop_.load()) {
          return;
        }
        if (reset_requested_.exchange(false)) {
          lock.unlock();
          handleReset();
          continue;
        }
        if (!queue_.empty()) {
          job = std::move(queue_.front());
          queue_.pop_front();
          has_job = true;
        }
      }
      if (!has_job && wall_input_deadline_ &&
          std::chrono::steady_clock::now() >= *wall_input_deadline_) {
        finishWallAlignment(std::nullopt);
      }
      if (has_job) {
        processPair(job);
      }
      publishMapPointsIfDue();
    }
  }

  void handleReset() {
    try {
      keyframe_manager_->reset();
      if (floor_filter_) floor_filter_->reset();
      if (multiview_floor_filter_) multiview_floor_filter_->reset();
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        keyframes_.clear();
        keyframe_stamp_ns_.clear();
        loops_.clear();
        correction_.setIdentity();
        target_correction_.setIdentity();
        applied_relocalization_stamp_.reset();
        last_smooth_stamp_ = -1.0;
        last_solve_ms_ = 0.0;
        last_fitness_ = 0.0;
        map_accum_.reset();
        map_keyframe_poses_.clear();
        map_dirty_ = false;
        wall_alignment_pending_.store(params_.wall_align);
      }
      wall_input_deadline_.reset();
      wall_start_stamp_.reset();
      wall_scans_.clear();
      RCLCPP_WARN(get_logger(), "backend reset: graph/keyframes cleared, re-anchoring");
      publishPath();
      if (params_.output.publish_raw_path) {
        publishRawPath();
      }
      publishMapPoints();
      publishLoopMarkers();
      last_map_publish_ = std::chrono::steady_clock::now();
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "reset exception: %s", e.what());
    }
  }

  void processPair(const PendingPair& job) {
    try {
      if (wall_alignment_pending_.load()) {
        observeStartupWalls(job.stamp, job.pose_raw, *job.cloud);
      }
      if (static_cast<int>(keyframes_.size()) >= params_.keyframe.max_keyframes) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "max_keyframes (%d) reached, no new keyframes",
                             params_.keyframe.max_keyframes);
        return;
      }
      auto cloud = job.cloud;
      if (params_.floor_filter.enabled) {
        const auto start = std::chrono::steady_clock::now();
        cloud = multiview_floor_filter_
            ? multiview_floor_filter_->filter(job.cloud, job.pose_raw, job.stamp)
            : floor_filter_->filter(job.cloud, job.pose_raw, job.stamp);
        const auto elapsed = std::chrono::steady_clock::now() - start;
        floor_filter_last_ms_.store(std::chrono::duration<double, std::milli>(elapsed).count(),
                                    std::memory_order_relaxed);
        floor_filter_seen_.fetch_add(job.cloud->size(), std::memory_order_relaxed);
        floor_filter_removed_.fetch_add(job.cloud->size() - cloud->size(), std::memory_order_relaxed);
      }
      keyframe_manager_->addFrame(job.stamp, job.pose_raw, cloud);
      if (!keyframe_manager_->shouldCreate(job.stamp, job.pose_raw)) {
        return;
      }

      Keyframe keyframe;
      if (!keyframe_manager_->buildNextKeyframe(&keyframe)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "keyframe build rejected (max_keyframes=%d)",
                             params_.keyframe.max_keyframes);
        return;
      }
      if (keyframe.cloud && !keyframe.cloud->empty()) {
        keyframe.descriptor = scan_context_->describe(*keyframe.cloud);
        keyframe.ring_key = scan_context_->ringKey(keyframe.descriptor);
      } else {
        keyframe.descriptor = Eigen::MatrixXd::Zero(params_.scan_context.rings,
                                                    params_.scan_context.sectors);
        keyframe.ring_key = Eigen::VectorXd::Zero(params_.scan_context.rings);
      }

      // 优化尚未覆盖的新关键帧：按前端相对运动从上一关键帧推 map 系位姿。
      if (!keyframes_.empty()) {
        const Keyframe& last = keyframes_.back();
        keyframe.pose_opt = last.pose_opt * last.pose_raw.inverse() * keyframe.pose_raw;
      } else {
        keyframe.pose_opt = keyframe.pose_raw;
      }

      applyPendingRelocalization(&keyframe);

      const auto t_detect0 = std::chrono::steady_clock::now();
      const std::optional<LoopConstraint> loop =
          loop_detector_->detect(keyframe, keyframes_);
      const double detect_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - t_detect0).count();

      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        keyframes_.push_back(keyframe);
        keyframe_stamp_ns_.push_back(job.stamp_ns);
        if (loop.has_value()) {
          loops_.push_back(*loop);
          last_fitness_ = loop->fitness;
        }
        updateTargetCorrectionLocked();
      }

      if (loop.has_value()) {
        RCLCPP_INFO(get_logger(),
                    "loop detected: from=%d to=%d fitness=%.3f inliers=%.2f tilt=%.2f%s",
                    loop->from, loop->to, loop->fitness, loop->inlier_ratio,
                    loop->raw_tilt_deg, loop->weak ? " weak" : "");
        runOptimization();
      }

      const auto t_pub0 = std::chrono::steady_clock::now();
      publishPath();
      if (params_.output.publish_raw_path) {
        publishRawPath();
      }
      publishLoopMarkers();
      publishMapPointsIfDue();
      const double pub_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - t_pub0).count();

      if (!wall_alignment_pending_.load() && params_.output.save_pcd &&
          params_.output.pcd_save_period > 0.0) {
        const auto t_pcd = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(t_pcd - last_pcd_save_).count() >=
            params_.output.pcd_save_period) {
          saveMapPcd("periodic");
          last_pcd_save_ = t_pcd;
        }
      }
      if (params_.runtime.profile) {
        RCLCPP_INFO(get_logger(),
                    "[profile] kf=%d pts=%zu detect=%.1fms publish=%.1fms queue=%zu",
                    keyframe.id, keyframe.cloud ? keyframe.cloud->size() : 0u, detect_ms,
                    pub_ms, queueSize());
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "worker keyframe exception: %s", e.what());
    } catch (...) {
      RCLCPP_ERROR(get_logger(), "worker keyframe unknown exception");
    }
  }

  void observeStartupWalls(double stamp, const Eigen::Isometry3d& pose, const PointCloudT& cloud) {
    if (!std::isfinite(stamp)) return;
    if (!wall_start_stamp_) {
      if (cloud.empty()) return;
      wall_origin_ = pose.translation();
      wall_start_stamp_ = stamp;
      last_wall_fit_ = stamp - 1.0;
    }
    last_wall_input_stamp_ = stamp;
    // 播放速度不改变采样窗口。如果数据流停止，最多再等 4 秒便发布已建地图。
    wall_input_deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(4);
    if (stamp - *wall_start_stamp_ >= params_.wall_align_wait_sec) {
      finishWallAlignment(std::nullopt);
      return;
    }

    constexpr size_t kMaxWallFrames = 12;
    constexpr size_t kPointsPerFrame = 3200;
    if (cloud.empty() || (!wall_scans_.empty() && stamp - last_wall_sample_ < 0.18)) {
      return;
    }
    last_wall_sample_ = stamp;
    auto& sample = wall_scans_.emplace_back();
    sample.origin = pose.translation();
    const Eigen::Matrix3f rotation = pose.linear().cast<float>();
    const size_t stride = std::max<size_t>(1, (cloud.size() + kPointsPerFrame - 1) / kPointsPerFrame);
    sample.points.reserve((cloud.size() + stride - 1) / stride);
    for (size_t i = 0; i < cloud.size(); i += stride) {
      PointT point;
      point.getVector3fMap() = rotation * cloud[i].getVector3fMap();
      if (point.getVector3fMap().allFinite()) sample.points.push_back(point);
    }
    if (wall_scans_.size() > kMaxWallFrames) wall_scans_.pop_front();
    if (wall_scans_.size() < 3 || keyframes_.empty() || stamp - last_wall_fit_ < 0.45) return;
    last_wall_fit_ = stamp;

    // 拟合区域随机器人移动。最终旋转仍绕新图的起点，保留地图原点。
    PointCloudT points;
    points.reserve(wall_scans_.size() * kPointsPerFrame);
    for (const auto& scan : wall_scans_) {
      const Eigen::Vector3f offset = (scan.origin - pose.translation()).cast<float>();
      for (auto point : scan.points) {
        point.getVector3fMap() += offset;
        points.push_back(point);
      }
    }
    if (const auto alignment = estimateWallAlignment(points)) {
      finishWallAlignment(alignment);
    }
  }

  void finishWallAlignment(const std::optional<WallAlignment>& alignment) {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (alignment) {
        Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
        delta.linear() = Eigen::AngleAxisd(alignment->yaw_rad, Eigen::Vector3d::UnitZ())
                             .toRotationMatrix();
        delta.translation() = wall_origin_ - delta.linear() * wall_origin_;
        for (auto& frame : keyframes_) frame.pose_opt = delta * frame.pose_opt;
        updateTargetCorrectionLocked();
        correction_ = target_correction_;
        map_dirty_ = true;
      }
      wall_alignment_pending_.store(false);
    }
    const double waited = last_wall_input_stamp_ - wall_start_stamp_.value_or(last_wall_input_stamp_);
    wall_input_deadline_.reset();
    wall_start_stamp_.reset();
    wall_scans_.clear();
    if (alignment) {
      RCLCPP_INFO(get_logger(), "startup wall alignment: map yaw %.2f deg (%zu wall columns, %.2f LiDAR s)",
                  alignment->yaw_rad * 180.0 / M_PI, alignment->support, waited);
    } else {
      RCLCPP_INFO(get_logger(), "startup wall alignment: insufficient orthogonal wall support after %.2f LiDAR s, using odom heading",
                  waited);
    }
    try {
      publishPath();
      publishLoopMarkers();
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "wall-aligned map publication exception: %s", e.what());
    }
  }

  void applyPendingRelocalization(Keyframe* current) {
    geometry_msgs::msg::TransformStamped::ConstSharedPtr message;
    {
      std::lock_guard<std::mutex> lock(relocalization_mutex_);
      message = std::move(pending_relocalization_);
    }
    if (!message) return;
    const auto stamp = rclcpp::Time(message->header.stamp).nanoseconds();
    if (require_relocalization_ && stamp < relocalization_required_since_.load()) return;
    const auto correction = tf2::transformToEigen(message->transform);
    if (!correction.matrix().allFinite()) return;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const Eigen::Isometry3d delta = correction * target_correction_.inverse();
      for (auto& keyframe : keyframes_) {
        keyframe.pose_opt = delta * keyframe.pose_opt;
      }
      current->pose_opt = correction * current->pose_raw;
      target_correction_ = correction;
      map_dirty_ = true;
      const bool wall_was_pending = wall_alignment_pending_.exchange(false);
      if (wall_was_pending || (require_relocalization_ && !applied_relocalization_stamp_)) {
        correction_ = correction;
      }
      if (wall_was_pending) {
        wall_input_deadline_.reset();
        wall_start_stamp_.reset();
        wall_scans_.clear();
      }
      applied_relocalization_stamp_ = stamp;
    }
    RCLCPP_INFO(get_logger(), "applied prior map relocalization correction");
  }

  void runOptimization() {
    try {
      const auto start = std::chrono::steady_clock::now();
      std::vector<bool> active;
      bool ok = false;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        ok = pose_graph_->optimize(keyframes_, loops_, &active);
        const auto end = std::chrono::steady_clock::now();
        last_solve_ms_ =
            std::chrono::duration<double, std::milli>(end - start).count();
        if (ok && active.size() == loops_.size()) {
          for (size_t i = 0; i < loops_.size(); ++i) loops_[i].active = active[i];
        }
        if (ok) updateTargetCorrectionLocked();
      }
      if (!ok) {
        RCLCPP_WARN(get_logger(), "pose graph optimization failed; keeping last solution");
        return;
      }
      map_dirty_ = map_dirty_ || cachedMapPoseChanged();
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "optimization exception: %s", e.what());
    }
  }

  struct TimedPose {
    double stamp = 0.0;
    int64_t stamp_ns = 0;
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  };

  rclcpp::Time poseStamp(const TimedPose& pose) const {
    if (pose.stamp_ns > 0) {
      return rclcpp::Time(pose.stamp_ns);
    }
    return toRosTime(pose.stamp);
  }

  void publishPath() {
    if (wall_alignment_pending_.load()) return;
    std::vector<TimedPose> poses;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      poses.reserve(keyframes_.size());
      for (size_t i = 0; i < keyframes_.size(); ++i) {
        TimedPose tp;
        tp.stamp = keyframes_[i].stamp;
        tp.stamp_ns =
            i < keyframe_stamp_ns_.size() ? keyframe_stamp_ns_[i] : 0;
        tp.pose = keyframes_[i].pose_opt;
        poses.push_back(tp);
      }
    }
    nav_msgs::msg::Path path;
    path.header.frame_id = params_.world_frame;
    path.header.stamp = poses.empty() ? now() : poseStamp(poses.back());
    path.poses.reserve(poses.size());
    for (const auto& item : poses) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = params_.world_frame;
      ps.header.stamp = poseStamp(item);
      ps.pose = tf2::toMsg(item.pose);
      path.poses.push_back(std::move(ps));
    }
    path_pub_->publish(path);
  }

  void publishRawPath() {
    std::vector<TimedPose> poses;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      poses.reserve(keyframes_.size());
      for (size_t i = 0; i < keyframes_.size(); ++i) {
        TimedPose tp;
        tp.stamp = keyframes_[i].stamp;
        tp.stamp_ns =
            i < keyframe_stamp_ns_.size() ? keyframe_stamp_ns_[i] : 0;
        tp.pose = keyframes_[i].pose_raw;
        poses.push_back(tp);
      }
    }
    nav_msgs::msg::Path path;
    path.header.frame_id = params_.odom_frame;
    path.header.stamp = poses.empty() ? now() : poseStamp(poses.back());
    path.poses.reserve(poses.size());
    for (const auto& item : poses) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header.frame_id = params_.odom_frame;
      ps.header.stamp = poseStamp(item);
      ps.pose = tf2::toMsg(item.pose);
      path.poses.push_back(std::move(ps));
    }
    path_raw_pub_->publish(path);
  }

  bool cachedMapPoseChanged() const {
    // 比较点云实际使用过的关键帧位姿，包括平滑 TF 未反映的局部变形。
    for (size_t i = 0; i < map_keyframe_poses_.size(); ++i) {
      const Eigen::Isometry3d& cached = map_keyframe_poses_[i];
      const Eigen::Isometry3d& optimized = keyframes_[i].pose_opt;
      const Eigen::Matrix3d rotation = cached.linear().transpose() * optimized.linear();
      if ((optimized.translation() - cached.translation()).norm() > 0.03 ||
          Eigen::AngleAxisd(rotation).angle() > deg2rad(0.1)) {
        return true;
      }
    }
    return false;
  }

  bool mapNeedsPublish() const {
    return !wall_alignment_pending_.load() &&
           (map_dirty_ || map_keyframe_poses_.size() < keyframes_.size());
  }

  std::chrono::steady_clock::time_point mapPublishDeadline() const {
    const std::chrono::duration<double> period(std::max(0.0, params_.output.map_publish_period));
    return last_map_publish_ + std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
  }

  void publishMapPointsIfDue() {
    const auto now_tp = std::chrono::steady_clock::now();
    if (!mapNeedsPublish() || now_tp < mapPublishDeadline()) {
      return;
    }
    last_map_publish_ = now_tp;
    try {
      publishMapPoints(map_dirty_);
      map_dirty_ = false;
    } catch (const std::exception& e) {
      map_dirty_ = true;
      last_map_publish_ += std::chrono::milliseconds(100);
      RCLCPP_ERROR(get_logger(), "map publication exception: %s", e.what());
    }
  }

  void appendKeyframesToMap(size_t from, PointCloudT* out) const {
    for (size_t i = from; i < keyframes_.size(); ++i) {
      const Keyframe& kf = keyframes_[i];
      if (!kf.cloud) {
        continue;
      }
      const Eigen::Isometry3d& T = kf.pose_opt;
      const Eigen::Matrix3d R = T.linear();
      const Eigen::Vector3d t = T.translation();
      for (const auto& p : kf.cloud->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
          continue;
        }
        const Eigen::Vector3d q = R * Eigen::Vector3d(p.x, p.y, p.z) + t;
        PointT pt = p;
        pt.x = static_cast<float>(q.x());
        pt.y = static_cast<float>(q.y());
        pt.z = static_cast<float>(q.z());
        out->push_back(pt);
      }
    }
  }

  // 只能在 worker 持有独占权或已 join 时调用。
  void saveMapPcd(const char* reason) {
    if (!params_.output.save_pcd) {
      return;
    }
    if (keyframes_.empty()) {
      return;
    }
    const auto t0 = std::chrono::steady_clock::now();
    PointCloudT::Ptr full(new PointCloudT());
    appendKeyframesToMap(0, full.get());
    full = voxelizeMap(full, static_cast<float>(params_.output.map_voxel));

    const std::filesystem::path path(params_.output.pcd_path);
    const std::string path_str = path.string();
    std::error_code ec;
    if (path.has_parent_path() && !path.parent_path().empty()) {
      std::filesystem::create_directories(path.parent_path(), ec);
      if (ec) {
        RCLCPP_ERROR(get_logger(), "[map_save] mkdir %s failed: %s",
                     path.parent_path().string().c_str(), ec.message().c_str());
        return;
      }
    }

    const int ret = pcl::io::savePCDFileBinary(path_str, *full);
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();
    if (ret != 0) {
      RCLCPP_ERROR(get_logger(), "[map_save] write %s failed (ret=%d)",
                   path_str.c_str(), ret);
      return;
    }
    RCLCPP_INFO(get_logger(),
                "[map_save] %s -> %s : %zu points, %zu keyframes, %.0f ms",
                reason, path_str.c_str(), full->size(), keyframes_.size(), ms);
  }

  // 只在 worker 线程调用。
  void publishMapPoints(bool rebuild_all = false) {
    if (rebuild_all || !map_accum_) {
      map_accum_.reset(new PointCloudT());
      map_keyframe_poses_.clear();
      appendKeyframesToMap(0, map_accum_.get());
      map_accum_ = voxelizeMap(map_accum_, static_cast<float>(params_.output.map_voxel));
    } else if (map_keyframe_poses_.size() < keyframes_.size()) {
      PointCloudT::Ptr fresh(new PointCloudT());
      appendKeyframesToMap(map_keyframe_poses_.size(), fresh.get());
      fresh = voxelizeMap(fresh, static_cast<float>(params_.output.map_voxel));
      *map_accum_ += *fresh;
      if (map_accum_->size() > kMapCompressThreshold) {
        map_accum_ = voxelizeMap(map_accum_, static_cast<float>(params_.output.map_voxel));
      }
    }
    for (size_t i = map_keyframe_poses_.size(); i < keyframes_.size(); ++i) {
      map_keyframe_poses_.push_back(keyframes_[i].pose_opt);
    }
    PointCloudT::Ptr merged = map_accum_ ? map_accum_ : PointCloudT::Ptr(new PointCloudT());

    double last_stamp = 0.0;
    int64_t last_stamp_ns = 0;
    if (!keyframes_.empty()) {
      last_stamp = keyframes_.back().stamp;
      if (!keyframe_stamp_ns_.empty() && keyframe_stamp_ns_.back() > 0) {
        last_stamp_ns = keyframe_stamp_ns_.back();
      }
    }

    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*merged, msg);
    msg.header.frame_id = params_.world_frame;
    msg.header.stamp = keyframes_.empty()
                            ? now()
                            : (last_stamp_ns > 0 ? rclcpp::Time(last_stamp_ns)
                                                 : toRosTime(last_stamp));
    map_pub_->publish(msg);
  }

  void publishLoopMarkers() {
    if (wall_alignment_pending_.load()) return;
    // 只在 worker 线程调用。
    visualization_msgs::msg::MarkerArray array;
    const rclcpp::Time stamp =
        keyframes_.empty()
            ? now()
            : (!keyframe_stamp_ns_.empty() && keyframe_stamp_ns_.back() > 0
                   ? rclcpp::Time(keyframe_stamp_ns_.back())
                   : toRosTime(keyframes_.back().stamp));


    visualization_msgs::msg::Marker loops;
    loops.header.frame_id = params_.world_frame;
    loops.header.stamp = stamp;
    loops.ns = "loops";
    loops.id = 0;
    loops.type = visualization_msgs::msg::Marker::LINE_LIST;
    loops.action = visualization_msgs::msg::Marker::ADD;
    loops.scale.x = 0.05;
    loops.color.r = 0.1f;
    loops.color.g = 0.9f;
    loops.color.b = 0.1f;
    loops.color.a = 0.9f;
    loops.pose.orientation.w = 1.0;
    for (const auto& loop : loops_) {
      if (loop.from < 0 || loop.to < 0 ||
          loop.from >= static_cast<int>(keyframes_.size()) ||
          loop.to >= static_cast<int>(keyframes_.size())) {
        continue;
      }
      const Eigen::Vector3d a = keyframes_[loop.from].pose_opt.translation();
      const Eigen::Vector3d b = keyframes_[loop.to].pose_opt.translation();
      geometry_msgs::msg::Point pa;
      pa.x = a.x();
      pa.y = a.y();
      pa.z = a.z();
      geometry_msgs::msg::Point pb;
      pb.x = b.x();
      pb.y = b.y();
      pb.z = b.z();
      loops.points.push_back(pa);
      loops.points.push_back(pb);
    }

    visualization_msgs::msg::Marker keyframes;
    keyframes.header.frame_id = params_.world_frame;
    keyframes.header.stamp = stamp;
    keyframes.ns = "keyframes";
    keyframes.id = 1;
    keyframes.type = visualization_msgs::msg::Marker::POINTS;
    keyframes.action = visualization_msgs::msg::Marker::ADD;
    keyframes.scale.x = 0.15;
    keyframes.scale.y = 0.15;
    keyframes.color.r = 0.1f;
    keyframes.color.g = 0.6f;
    keyframes.color.b = 1.0f;
    keyframes.color.a = 0.9f;
    keyframes.pose.orientation.w = 1.0;
    keyframes.points.reserve(keyframes_.size());
    for (const auto& kf : keyframes_) {
      const Eigen::Vector3d t = kf.pose_opt.translation();
      geometry_msgs::msg::Point p;
      p.x = t.x();
      p.y = t.y();
      p.z = t.z();
      keyframes.points.push_back(p);
    }

    array.markers.push_back(std::move(loops));
    array.markers.push_back(std::move(keyframes));
    loop_marker_pub_->publish(array);
  }

  // 20 Hz：TF map->camera_init + /backend/odom（map->body）。
  void tfTimerCallback() {
    try {
      if (wall_alignment_pending_.load()) return;
      double stamp = 0.0;
      Eigen::Isometry3d raw = Eigen::Isometry3d::Identity();
      bool has_odom = false;
      {
        std::lock_guard<std::mutex> lock(odom_mutex_);
        stamp = latest_odom_stamp_;
        raw = latest_odom_pose_;
        has_odom = has_odom_;
      }
      if (!has_odom) {
        if (require_relocalization_) return;
        geometry_msgs::msg::TransformStamped identity;
        const rclcpp::Time identity_stamp = now();
        identity.header.stamp = identity_stamp;
        identity.header.frame_id = params_.world_frame;
        identity.child_frame_id = params_.odom_frame;
        identity.transform.rotation.w = 1.0;
        tf_broadcaster_->sendTransform(identity);
        last_tf_stamp_ = static_cast<double>(identity_stamp.seconds());
        last_tf_stamp_valid_ = true;
        return;
      }

      Eigen::Isometry3d correction = Eigen::Isometry3d::Identity();
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (wall_alignment_pending_.load() || (require_relocalization_ &&
            (!applied_relocalization_stamp_ ||
             *applied_relocalization_stamp_ < relocalization_required_since_.load()))) return;
        updateCorrectionLocked(stamp);
        correction = correction_;
      }

      geometry_msgs::msg::TransformStamped tf_msg = tf2::eigenToTransform(correction);
      tf_msg.header.frame_id = params_.world_frame;
      tf_msg.child_frame_id = params_.odom_frame;
      // 用 odom 时间戳与前端 TF 对齐，重复时刻只做最小前推。
      double tf_stamp = stamp;
      if (last_tf_stamp_valid_ && tf_stamp <= last_tf_stamp_) {
        if (last_tf_stamp_ - tf_stamp <= 1.0) {
          tf_stamp = last_tf_stamp_ + 1e-3;
        }
      }
      last_tf_stamp_ = tf_stamp;
      last_tf_stamp_valid_ = true;
      tf_msg.header.stamp = toRosTime(tf_stamp);
      tf_broadcaster_->sendTransform(tf_msg);

      if (params_.output.publish_odom) {
        const Eigen::Isometry3d map_body = correction * raw;
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = toRosTime(stamp);
        odom.header.frame_id = params_.world_frame;
        odom.child_frame_id = params_.body_frame;
        odom.pose.pose = tf2::toMsg(map_body);
        odom_pub_->publish(odom);
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "tf timer exception: %s", e.what());
    }
  }

  void statusTimerCallback() {
    try {
      size_t keyframes = 0;
      size_t loops = 0;
      size_t active_loops = 0;
      double last_solve_ms = 0.0;
      double last_fitness = 0.0;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        keyframes = keyframes_.size();
        loops = loops_.size();
        active_loops = std::count_if(loops_.begin(), loops_.end(),
                                    [](const auto& loop) { return loop.active; });
        last_solve_ms = last_solve_ms_;
        last_fitness = last_fitness_;
      }

      diagnostic_msgs::msg::DiagnosticArray array;
      array.header.stamp = now();
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      status.name = "point_lio_backend";
      status.hardware_id = "point_lio_backend";
      status.message = "running";
      auto addValue = [&status](const std::string& key, const std::string& value) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = value;
        status.values.push_back(std::move(kv));
      };
      addValue("keyframes", std::to_string(keyframes));
      addValue("loops", std::to_string(loops));
      addValue("active_loops", std::to_string(active_loops));
      addValue("last_solve_ms", std::to_string(last_solve_ms));
      addValue("last_fitness", std::to_string(last_fitness));
      if (params_.wall_align) {
        addValue("wall_align_pending", wall_alignment_pending_.load() ? "true" : "false");
      }
      if (params_.floor_filter.enabled) {
        addValue("floor_filter_mode", params_.floor_filter.mode);
        addValue("floor_filter_last_ms",
                 std::to_string(floor_filter_last_ms_.load(std::memory_order_relaxed)));
        addValue("floor_filter_seen", std::to_string(floor_filter_seen_.load(std::memory_order_relaxed)));
        addValue("floor_filter_removed",
                 std::to_string(floor_filter_removed_.load(std::memory_order_relaxed)));
      }
      array.status.push_back(std::move(status));
      status_pub_->publish(array);
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "status timer exception: %s", e.what());
    }
  }

  // ── 纠偏平滑
  // 调用时须持有 state_mutex_。
  void updateTargetCorrectionLocked() {
    if (keyframes_.empty()) {
      target_correction_.setIdentity();
      return;
    }
    const Keyframe& kf = keyframes_.back();
    target_correction_ = kf.pose_opt * kf.pose_raw.inverse();
  }

  // 调用时须持有 state_mutex_。
  void updateCorrectionLocked(double stamp) {
    if (last_smooth_stamp_ < 0.0 || stamp < last_smooth_stamp_) {
      correction_ = target_correction_;
      last_smooth_stamp_ = stamp;
      return;
    }
    const double dt = stamp - last_smooth_stamp_;
    last_smooth_stamp_ = stamp;
    if (params_.output.correction_tau <= 0.0) {
      correction_ = target_correction_;
      return;
    }
    if (dt <= 0.0) {
      return;
    }
    const double alpha = 1.0 - std::exp(-dt / params_.output.correction_tau);
    const Eigen::Quaterniond q_from(correction_.linear());
    const Eigen::Quaterniond q_to(target_correction_.linear());
    const Eigen::Quaterniond q = q_from.slerp(std::clamp(alpha, 0.0, 1.0), q_to);
    correction_.linear() = q.normalized().toRotationMatrix();
    correction_.translation() =
        (1.0 - alpha) * correction_.translation() + alpha * target_correction_.translation();
  }

  // ── 成员
  static constexpr size_t kMaxOdomBuffer = 200;
  static constexpr size_t kMapCompressThreshold = 1'500'000;  // 增量合并后超过就整体压一次

  BackendParams params_;
  size_t max_queue_ = 2;

  std::unique_ptr<ScanContext> scan_context_;
  std::unique_ptr<LoopDetector> loop_detector_;
  std::unique_ptr<PoseGraph> pose_graph_;
  std::unique_ptr<KeyframeManager> keyframe_manager_;

  rclcpp::CallbackGroup::SharedPtr io_group_;
  rclcpp::CallbackGroup::SharedPtr timer_group_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr relocalization_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_raw_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr loop_marker_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr tf_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::deque<PendingPair> queue_;
  std::atomic<bool> stop_{false};
  std::atomic<bool> reset_requested_{false};
  std::atomic<bool> wall_alignment_pending_{false};
  std::optional<std::chrono::steady_clock::time_point> wall_input_deadline_;
  std::optional<double> wall_start_stamp_;
  std::deque<StartupWallScan> wall_scans_;
  Eigen::Vector3d wall_origin_ = Eigen::Vector3d::Zero();
  double last_wall_sample_ = 0.0;
  double last_wall_fit_ = 0.0;
  double last_wall_input_stamp_ = 0.0;
  std::optional<FloorFilter> floor_filter_;
  std::optional<MultiviewFloorFilter> multiview_floor_filter_;
  std::atomic<double> floor_filter_last_ms_{0.0};
  std::atomic<size_t> floor_filter_seen_{0};
  std::atomic<size_t> floor_filter_removed_{0};
  std::thread worker_;

  std::mutex buffer_mutex_;
  std::deque<std::pair<double, Eigen::Isometry3d>> odom_buffer_;
  std::deque<WaitingCloud> waiting_clouds_;

  std::mutex odom_mutex_;
  Eigen::Isometry3d latest_odom_pose_ = Eigen::Isometry3d::Identity();
  double latest_odom_stamp_ = -1.0;
  bool has_odom_ = false;
  double last_tf_stamp_ = -1.0;
  bool last_tf_stamp_valid_ = false;
  Eigen::Isometry3d prev_odom_pose_ = Eigen::Isometry3d::Identity();
  bool has_prev_odom_ = false;

  std::mutex relocalization_mutex_;
  geometry_msgs::msg::TransformStamped::ConstSharedPtr pending_relocalization_;
  bool require_relocalization_{false};
  std::atomic<int64_t> relocalization_required_since_{0};

  std::mutex state_mutex_;
  std::vector<Keyframe> keyframes_;
  std::vector<int64_t> keyframe_stamp_ns_;
  std::vector<LoopConstraint> loops_;
  Eigen::Isometry3d correction_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d target_correction_ = Eigen::Isometry3d::Identity();
  std::optional<int64_t> applied_relocalization_stamp_;
  double last_smooth_stamp_ = -1.0;
  double last_solve_ms_ = 0.0;
  double last_fitness_ = 0.0;
  std::chrono::steady_clock::time_point last_map_publish_{};
  PointCloudT::Ptr map_accum_;          // map 系增量累积点云（worker 线程独占）
  std::vector<Eigen::Isometry3d> map_keyframe_poses_;  // map_accum_ 已使用的位姿
  bool map_dirty_ = false;              // 历史位姿被优化改过，下次发布需全量重建
  std::chrono::steady_clock::time_point last_pcd_save_{};  // output.pcd_save_period 计时
};

}  // namespace point_lio_backend

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<point_lio_backend::BackendNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
  }
  rclcpp::shutdown();
  return 0;
}
