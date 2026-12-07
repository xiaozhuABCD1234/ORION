// nav_web::NavAdapter 的 ROS 2 适配器实现。
//
// 行为与 Python 参考实现 nav_web/ros2_adapter.py 逐字段对齐：
//   * 订阅／发布 QoS（latch 使用 KEEP_LAST(1) + RELIABLE + TRANSIENT_LOCAL）、
//   * 状态快照字段名与数值语义（wall 时间戳、路径截断、模式快照 reason 文案）、
//   * 目标下发／取消、急停联动、遥控心跳超时、服务调用结果与超时文案。
//
// 线程模型：构造与 spin 生命周期由主线程管理，其余公开方法可能被 HTTP 线程并发
// 调用；共享状态统一由 mutex_ 保护，TF 查询、图查询与服务调用都在锁外进行。

#include "nav_web/ros2_adapter.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/qos.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>

#include "nav_web/errors.hpp"

namespace nav_web {
namespace {

// 与 Python 版一致：路径最多保留最后 2000 点，局部轨迹最后 400 点。
constexpr std::size_t kMaxPathPoints = 2000;
constexpr std::size_t kMaxLocalPathPoints = 400;

// /tf 超过 2 秒没有再更新就认为位姿不可信（Python: time.time() - self._tf_wall > 2.0）。
constexpr double kTfStaleSeconds = 2.0;

// 遥控心跳超时：超过 0.6 秒没有新的心跳就自动停车。
constexpr double kTeleopTimeoutSeconds = 0.6;

// 节点图刷新间隔（Python: time.monotonic() - self._graph_checked >= 1.0）。
constexpr double kGraphRefreshSeconds = 1.0;

constexpr double kPlannerStatusTimeout = 2.5;
constexpr double kChassisStatusTimeout = 1.5;

/** 系统墙钟（Python: time.time()），用于 ts / 遥控心跳 / TF 新鲜度判断。 */
double wall_now() {
  return std::chrono::duration<double>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

/** 单调时钟，用于判断状态心跳的新鲜度。 */
double monotonic_now() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

/** Python: _yaw_from_quaternion(q)。 */
double yaw_from_quaternion(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

/** latched QoS：depth=1，RELIABLE，TRANSIENT_LOCAL。 */
rclcpp::QoS latched_qos() {
  rclcpp::QoS qos(rclcpp::KeepLast(1));
  qos.reliability(rclcpp::ReliabilityPolicy::Reliable);
  qos.durability(rclcpp::DurabilityPolicy::TransientLocal);
  return qos;
}

/** 与 Python dict / NodeOptions 一致：用 options.use_sim_time 设置节点参数。 */
rclcpp::NodeOptions make_node_options(const AdapterOptions& options) {
  rclcpp::NodeOptions node_options;
  node_options.parameter_overrides(
      {rclcpp::Parameter("use_sim_time", options.use_sim_time)});
  return node_options;
}

std::string join_names(const std::vector<std::string>& names) {
  std::string joined;
  for (std::size_t index = 0; index < names.size(); ++index) {
    if (index != 0) {
      joined += ", ";
    }
    joined += names[index];
  }
  return joined;
}

/**
 * 图里所有节点的裸名字（不含命名空间前缀）。
 *
 * rclpy 的 Node.get_node_names() 返回的是 name 部分（不含 namespace），
 * 这里用 get_node_names_and_namespaces() 的第一项保持完全一致。
 * 图查询失败时按“节点不存在”处理，避免异常冒泡到执行器线程。
 */
std::vector<std::string> graph_node_names(rclcpp::Node& node) {
  std::vector<std::string> names;
  try {
    const auto entries =
        node.get_node_graph_interface()->get_node_names_and_namespaces();
    names.reserve(entries.size());
    for (const auto& entry : entries) {
      names.emplace_back(entry.first);
    }
  } catch (const std::exception&) {
    names.clear();
  }
  return names;
}

bool graph_has_node(rclcpp::Node& node, const std::string& name) {
  const auto names = graph_node_names(node);
  return std::find(names.begin(), names.end(), name) != names.end();
}

Json pose_json(const Pose& pose) {
  Json result;
  result["x"] = pose.x;
  result["y"] = pose.y;
  result["yaw"] = pose.yaw;
  return result;
}

Json teleop_json(bool enabled, double linear, double angular,
                 std::uint64_t published,
                 const std::pair<double, double>& last) {
  Json result;
  result["enabled"] = enabled;
  result["linear"] = linear;
  result["angular"] = angular;
  result["published"] = published;
  result["last"] = Json::array({last.first, last.second});
  return result;
}

Json points_json(const std::vector<std::pair<double, double>>& points) {
  Json result = Json::array();
  for (const auto& point : points) {
    result.push_back(Json::array({point.first, point.second}));
  }
  return result;
}

}  // namespace

NavAdapter::NavAdapter(MapStore* map_store, const AdapterOptions& options)
    : rclcpp::Node("nav_web", make_node_options(options)),
      map_store_(map_store),
      options_(options),
      tf_buffer_(this->get_clock()) {
  // TF：Buffer 使用节点时钟（支持 use_sim_time），监听器复用本节点的接口，
  // 由下面的 MultiThreadedExecutor 一起 spin（与 Python 的 TransformListener(buffer, node)
  // 一样不另起线程）。
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(
      tf_buffer_, this->get_node_base_interface(),
      this->get_node_logging_interface(),
      this->get_node_parameters_interface(),
      this->get_node_topics_interface(),
      /*spin_thread=*/false);

  // 订阅 ---------------------------------------------------------------
  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      options_.map_topic, latched_qos(),
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        on_map(std::move(msg));
      });
  path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
      options_.path_topic, latched_qos(),
      [this](nav_msgs::msg::Path::SharedPtr msg) { on_path(std::move(msg)); });
  local_path_sub_ =
      this->create_subscription<robot_control::msg::LocalTrajectory>(
          options_.local_path_topic, 10,
          [this](robot_control::msg::LocalTrajectory::SharedPtr msg) {
            on_local_path(std::move(msg));
          });
  local_costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      options_.local_costmap_topic, latched_qos(),
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        on_local_costmap(std::move(msg));
      });
  footprint_sub_ = this->create_subscription<geometry_msgs::msg::PolygonStamped>(
      options_.footprint_topic, latched_qos(),
      [this](geometry_msgs::msg::PolygonStamped::SharedPtr msg) {
        on_footprint(std::move(msg));
      });
  // 只用于记录 /tf 新鲜度；真正的 TF 维护在 TransformListener 里。
  tf_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", 100, [this](tf2_msgs::msg::TFMessage::SharedPtr msg) {
        on_tf(std::move(msg));
      });
  estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      options_.estop_topic, latched_qos(),
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        on_estop(std::move(msg));
      });
  chassis_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      options_.chassis_enabled_topic, 10,
      [this](std_msgs::msg::Bool::SharedPtr msg) {
        on_chassis_enabled(std::move(msg));
      });
  global_ready_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/planner/global_ready", latched_qos(), [this](const std_msgs::msg::Bool& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        global_ready_ = msg.data;
        global_ready_rx_ = monotonic_now();
      });
  local_status_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/planner/local_status", latched_qos(), [this](const std_msgs::msg::String& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        local_status_ = msg.data;
        local_status_rx_ = monotonic_now();
      });
  global_plan_status_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/planner/global_status", latched_qos(), [this](const std_msgs::msg::String& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        global_plan_status_ = msg.data;
      });
  local_plan_status_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/planner/local_plan_status", latched_qos(), [this](const std_msgs::msg::String& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        local_plan_status_ = msg.data;
      });
  reached_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/planner/reached_goal", latched_qos(), [this](const geometry_msgs::msg::PoseStamped& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (goal_ && msg.header.frame_id == options_.world_frame &&
            rclcpp::Time(msg.header.stamp).nanoseconds() == goal_stamp_ns_ &&
            msg.pose.position.x == goal_->x && msg.pose.position.y == goal_->y) {
          goal_reached_ = true;
        }
      });

  // 发布 ---------------------------------------------------------------
  if (options_.goal_topic != "/goal_pose") {
    goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(options_.goal_topic, 10);
  }
  command_pub_ =
      this->create_publisher<nav_msgs::msg::Path>(options_.command_topic, 10);
  estop_pub_ = this->create_publisher<std_msgs::msg::Bool>(options_.estop_topic,
                                                           latched_qos());
  mode_pub_ = this->create_publisher<std_msgs::msg::Bool>(
      options_.navigation_mode_topic, latched_qos());
  teleop_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
      options_.teleop_topic, 10);
  cmd_pub_ =
      this->create_publisher<geometry_msgs::msg::Twist>(options_.cmd_vel_topic, 10);

  // 启动时先广播“非导航模式”，与 Python 构造函数里的 publish(Bool(False)) 一致。
  std_msgs::msg::Bool mode_message;
  mode_message.data = false;
  mode_pub_->publish(mode_message);

  // 服务客户端 ----------------------------------------------------------
  clear_map_client_ =
      this->create_client<std_srvs::srv::Trigger>(options_.clear_map_service);
  relocalization_client_ =
      this->create_client<std_srvs::srv::Trigger>(options_.relocalization_service);
  chassis_client_ = this->create_client<std_srvs::srv::SetBool>(
      options_.chassis_enable_service);

  // 100ms 遥控心跳。Python 用 ROS 定时器，但心跳超时判定用的是墙钟，
  // 因此这里用 wall timer，避免 use_sim_time 且 /clock 停走时安全停车失效。
  teleop_timer_ = this->create_wall_timer(std::chrono::milliseconds(100),
                                          [this]() { teleop_tick(); });

  RCLCPP_INFO(this->get_logger(),
              "nav_web: map=%s goal=%s estop=%s frames=%s->%s",
              options_.map_topic.c_str(),
              (goal_pub_ ? options_.goal_topic : options_.command_topic).c_str(),
              options_.estop_topic.c_str(), options_.world_frame.c_str(),
              options_.robot_frame.c_str());
}

NavAdapter::~NavAdapter() {
  // 正常关闭路径由使用者先 stop_spin()；这里兜底取消定时器并停止 spin，
  // 保证即使忘记调用也不会在析构后回调到 this。
  if (teleop_timer_) {
    teleop_timer_->cancel();
  }
  stop_spin();
  teleop_timer_.reset();
  tf_listener_.reset();
}

// ---------------------------------------------------------------------------
// 执行器生命周期
// ---------------------------------------------------------------------------

void NavAdapter::start_spin(std::size_t threads) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (executor_) {
      return;
    }
  }
  auto executor =
      std::make_shared<rclcpp::executors::MultiThreadedExecutor>(
          rclcpp::ExecutorOptions(), threads);
  executor->add_node(shared_from_this());
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (executor_) {
      // 另一个线程已经启动：丢弃这份多余的 executor。
      try {
        executor->remove_node(shared_from_this());
      } catch (const std::exception&) {
      }
      return;
    }
    executor_ = executor;
  }
  spin_thread_ = std::thread([this, executor]() {
    try {
      executor->spin();
    } catch (const std::exception& error) {
      RCLCPP_ERROR(this->get_logger(), "nav_web 执行器异常退出: %s",
                   error.what());
    }
  });
}

void NavAdapter::stop_spin() {
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor;
  std::thread thread;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    executor = std::move(executor_);
    thread = std::move(spin_thread_);
  }
  if (executor) {
    executor->cancel();
  }
  if (thread.joinable()) {
    if (std::this_thread::get_id() == thread.get_id()) {
      // 在回调里停止自己：join 会死锁，detach 让线程自然结束。
      thread.detach();
    } else {
      thread.join();
    }
  }
  if (executor) {
    try {
      executor->remove_node(shared_from_this());
    } catch (const std::exception&) {
      // 析构路径上 shared_from_this 可能不可用，忽略即可：executor 释放后
      // 对节点的引用也会随之消失。
    }
  }
}

// ---------------------------------------------------------------------------
// 订阅回调
// ---------------------------------------------------------------------------

void NavAdapter::on_map(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
  const int width = static_cast<int>(msg->info.width);
  const int height = static_cast<int>(msg->info.height);
  if (width <= 0 || height <= 0 ||
      msg->data.size() != static_cast<std::size_t>(width) *
                               static_cast<std::size_t>(height)) {
    return;
  }
  const std::string frame_id =
      msg->header.frame_id.empty() ? "map" : msg->header.frame_id;
  map_store_->update(width, height,
                     static_cast<double>(msg->info.resolution),
                     static_cast<double>(msg->info.origin.position.x),
                     static_cast<double>(msg->info.origin.position.y), frame_id,
                     msg->data);
}

void NavAdapter::on_path(const nav_msgs::msg::Path::SharedPtr msg) {
  std::vector<std::pair<double, double>> points;
  points.reserve(msg->poses.size());
  for (const auto& pose : msg->poses) {
    points.emplace_back(static_cast<double>(pose.pose.position.x),
                        static_cast<double>(pose.pose.position.y));
  }
  std::lock_guard<std::mutex> lock(mutex_);
  path_ = std::move(points);
  ++path_version_;
}

void NavAdapter::on_local_path(
    const robot_control::msg::LocalTrajectory::SharedPtr msg) {
  std::vector<std::pair<double, double>> points;
  points.reserve(msg->poses.size());
  for (const auto& pose : msg->poses) {
    points.emplace_back(static_cast<double>(pose.x), static_cast<double>(pose.y));
  }
  std::lock_guard<std::mutex> lock(mutex_);
  local_path_ = std::move(points);
}

void NavAdapter::on_local_costmap(
    const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
  if (!msg || msg->info.width == 0 || msg->info.height == 0 ||
      static_cast<std::uint64_t>(msg->info.width) * msg->info.height != msg->data.size() ||
      msg->data.size() > 1'000'000) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  local_costmap_ = msg;
  ++local_costmap_version_;
}

void NavAdapter::on_footprint(
    const geometry_msgs::msg::PolygonStamped::SharedPtr msg) {
  if (!msg || msg->polygon.points.size() > 128) return;
  std::vector<std::pair<double, double>> points;
  points.reserve(msg->polygon.points.size());
  for (const auto& point : msg->polygon.points) {
    points.emplace_back(static_cast<double>(point.x), static_cast<double>(point.y));
  }
  std::lock_guard<std::mutex> lock(mutex_);
  footprint_frame_ = msg->header.frame_id;
  footprint_ = std::move(points);
}

void NavAdapter::on_tf(const tf2_msgs::msg::TFMessage::SharedPtr) {
  // 只需要“最近一次收到 TF 的墙钟时间”，内容由 TransformListener 消费。
  const double now = wall_now();
  std::lock_guard<std::mutex> lock(mutex_);
  tf_wall_ = now;
}

void NavAdapter::on_estop(const std_msgs::msg::Bool::SharedPtr msg) {
  const bool enabled = msg->data;
  std::lock_guard<std::mutex> lock(mutex_);
  estop_ = enabled;
}

void NavAdapter::on_chassis_enabled(const std_msgs::msg::Bool::SharedPtr msg) {
  const bool enabled = msg->data;
  std::lock_guard<std::mutex> lock(mutex_);
  chassis_enabled_ = enabled;
  chassis_rx_ = monotonic_now();
}

// ---------------------------------------------------------------------------
// 状态
// ---------------------------------------------------------------------------

std::optional<Pose> NavAdapter::robot_pose() {
  std::optional<geometry_msgs::msg::TransformStamped> transform;
  const std::string candidates[] = {options_.robot_frame, "base_footprint",
                                    "base_link", "body"};
  for (const auto& frame : candidates) {
    try {
      // TimePointZero 等价于 rclpy 的 Time()，取最新可用变换。
      transform = tf_buffer_.lookupTransform(options_.world_frame, frame,
                                             tf2::TimePointZero);
      break;
    } catch (const tf2::TransformException&) {
      transform.reset();
    } catch (const std::exception&) {
      transform.reset();
    }
  }
  if (!transform) {
    return std::nullopt;
  }
  double tf_wall = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    tf_wall = tf_wall_;
  }
  if (tf_wall > 0.0 && wall_now() - tf_wall > kTfStaleSeconds) {
    return std::nullopt;
  }
  Pose pose;
  pose.x = static_cast<double>(transform->transform.translation.x);
  pose.y = static_cast<double>(transform->transform.translation.y);
  pose.yaw = yaw_from_quaternion(transform->transform.rotation);
  return pose;
}

Json NavAdapter::snapshot() {
  bool estop = false;
  bool chassis_enabled = false;
  std::optional<Pose> goal;
  std::vector<std::pair<double, double>> path;
  std::vector<std::pair<double, double>> local_path;
  nav_msgs::msg::OccupancyGrid::SharedPtr local_costmap;
  std::uint64_t local_costmap_version = 0;
  std::string footprint_frame;
  std::vector<std::pair<double, double>> footprint;
  std::string global_plan_status = "unknown";
  std::string local_plan_status = "unknown";
  bool planning_goal_active = false;
  bool teleop_enabled = false;
  double teleop_linear = 0.0;
  double teleop_angular = 0.0;
  std::uint64_t teleop_published = 0;
  std::pair<double, double> teleop_last{0.0, 0.0};
  bool relocalization_attempted = false;
  bool relocalization_ok = false;
  std::string relocalization_message;
  double relocalization_ts = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    estop = estop_;
    chassis_enabled = chassis_enabled_ && monotonic_now() - chassis_rx_ <= kChassisStatusTimeout;
    goal = goal_;
    planning_goal_active = goal_.has_value();
    // These are transient-local, change-driven result topics (not heartbeats). Keep the last
    // result until a new one arrives; the periodic readiness/status topics have their own timeout.
    global_plan_status = global_plan_status_;
    local_plan_status = local_plan_status_;
    const std::size_t path_start =
        path_.size() > kMaxPathPoints ? path_.size() - kMaxPathPoints : 0;
    path.assign(path_.begin() + static_cast<std::ptrdiff_t>(path_start),
                path_.end());
    const std::size_t local_start = local_path_.size() > kMaxLocalPathPoints
                                        ? local_path_.size() - kMaxLocalPathPoints
                                        : 0;
    local_path.assign(
        local_path_.begin() + static_cast<std::ptrdiff_t>(local_start),
        local_path_.end());
    local_costmap = local_costmap_;
    local_costmap_version = local_costmap_version_;
    footprint_frame = footprint_frame_;
    footprint = footprint_;
    teleop_enabled = teleop_enabled_;
    teleop_linear = teleop_linear_cmd_;
    teleop_angular = teleop_angular_cmd_;
    teleop_published = teleop_published_;
    teleop_last = teleop_last_;
    relocalization_attempted = relocalization_attempted_;
    relocalization_ok = relocalization_ok_;
    relocalization_message = relocalization_message_;
    relocalization_ts = relocalization_ts_;
  }

  Json result;
  result["ts"] = wall_now();
  result["map"] = map_store_->meta();

  const auto pose = robot_pose();
  result["robot"] = pose ? pose_json(*pose) : Json(nullptr);
  result["goal"] = goal ? pose_json(*goal) : Json(nullptr);
  result["path"] = points_json(path);
  result["local_path"] = points_json(local_path);
  if (local_costmap) {
    const auto& info = local_costmap->info;
    result["local_costmap"] = Json{
      {"ready", true},
      {"version", local_costmap_version},
      {"width", info.width},
      {"height", info.height},
      {"resolution", info.resolution},
      {"origin_x", info.origin.position.x},
      {"origin_y", info.origin.position.y},
      {"frame_id", local_costmap->header.frame_id},
      {"stamp_sec", local_costmap->header.stamp.sec},
      {"stamp_nanosec", local_costmap->header.stamp.nanosec}};
  } else {
    result["local_costmap"] = Json{{"ready", false}};
  }
  result["robot_footprint"] = Json{
    {"frame_id", footprint_frame}, {"points", points_json(footprint)}};
  result["planning"] = Json{
    {"goal_active", planning_goal_active},
    {"global", global_plan_status},
    {"local", local_plan_status},
    {"global_path_points", path.size()},
    {"local_path_points", local_path.size()}};
  result["estop"] = estop;

  Json chassis;
  chassis["enabled"] = chassis_enabled;
  result["chassis"] = chassis;

  Json relocalization;
  relocalization["available"] =
      relocalization_client_ && relocalization_client_->service_is_ready();
  relocalization["attempted"] = relocalization_attempted;
  relocalization["last_ok"] = relocalization_ok;
  relocalization["message"] = relocalization_message;
  relocalization["last_ts"] = relocalization_ts;
  result["relocalization"] = relocalization;

  result["teleop"] = teleop_json(teleop_enabled, teleop_linear, teleop_angular,
                                 teleop_published, teleop_last);
  result["mode"] = mode_snapshot();

  Json frames;
  frames["world"] = options_.world_frame;
  frames["robot"] = options_.robot_frame;
  result["frames"] = frames;
  return result;
}

Json NavAdapter::local_costmap_snapshot() {
  nav_msgs::msg::OccupancyGrid::SharedPtr local_costmap;
  std::uint64_t version = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    local_costmap = local_costmap_;
    version = local_costmap_version_;
  }
  if (!local_costmap) return Json{{"ready", false}};

  const auto& info = local_costmap->info;
  Json result{
    {"ready", true},
    {"version", version},
    {"width", info.width},
    {"height", info.height},
    {"resolution", info.resolution},
    {"origin_x", info.origin.position.x},
    {"origin_y", info.origin.position.y},
    {"frame_id", local_costmap->header.frame_id},
    {"stamp_sec", local_costmap->header.stamp.sec},
    {"stamp_nanosec", local_costmap->header.stamp.nanosec}};
  Json cells = Json::array();
  cells.get_ref<Json::array_t&>().reserve(local_costmap->data.size());
  for (const std::int8_t value : local_costmap->data) {
    cells.push_back(static_cast<int>(value));
  }
  result["data"] = std::move(cells);
  return result;
}

Json NavAdapter::mode_snapshot() {
  std::vector<std::string> missing;
  const double now = monotonic_now();
  bool refresh = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    refresh = now - graph_checked_ >= kGraphRefreshSeconds;
  }
  if (refresh) {
    const auto node_names = graph_node_names(*this);
    const auto has_node = [&node_names](const char* name) {
      return std::find(node_names.begin(), node_names.end(), name) != node_names.end();
    };
    std::vector<std::string> fresh;
    std::lock_guard<std::mutex> lock(mutex_);
    // 节点名发现依赖底层 DDS 的 participant 图信息，多网段环境下对“后加入的 participant”
    // 可能不可见（话题数据正常，图信息却缺失）。因此以数据面兜底：/planner/global_ready
    // 与底盘使能话题各自新鲜，同样视为对应节点在线。
    const bool planner_seen = has_node("planner") ||
      (global_ready_ && now - global_ready_rx_ <= kPlannerStatusTimeout);
    const bool mux_seen = has_node("astrall_cmd_vel_mux") || has_node("m20_cmd_vel_mux") ||
      (now - chassis_rx_ <= kChassisStatusTimeout);
    if (!planner_seen) {
      fresh.emplace_back("planner");
    }
    if (!has_node("robot_control") && !mux_seen) {
      fresh.emplace_back("robot_control");
    }
    navigation_missing_ = std::move(fresh);
    requires_chassis_authority_ = mux_seen;
    graph_checked_ = now;
  }

  std::string mode;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    mode = mode_;
    missing = navigation_missing_;
    if (!global_ready_ || now - global_ready_rx_ > kPlannerStatusTimeout) {
      missing.emplace_back("等待全局地图、ESDF 和机器人轮廓");
    }
    if (local_status_.empty() || now - local_status_rx_ > kPlannerStatusTimeout) {
      missing.emplace_back("等待 MPPI 状态");
    } else if (local_status_ != "ready") {
      missing.push_back(local_status_);
    }
    if (estop_) missing.emplace_back("急停已触发");
    if (requires_chassis_authority_ &&
        (!chassis_enabled_ || now - chassis_rx_ > kChassisStatusTimeout)) {
      missing.emplace_back("底盘速度输出未使能");
    }
  }

  Json result;
  result["current"] = mode;
  result["navigation_available"] = missing.empty();
  result["missing"] = missing;
  result["reason"] =
      missing.empty() ? std::string() : "导航未就绪：" + join_names(missing);
  return result;
}

Json NavAdapter::set_mode(const std::string& mode) {
  if (mode != "mapping" && mode != "navigation") {
    Json result;
    result["ok"] = false;
    result["error"] = "模式只能是 mapping 或 navigation";
    return result;
  }

  const Json availability = mode_snapshot();
  if (mode == "navigation" && !availability["navigation_available"].get<bool>()) {
    Json result;
    result["ok"] = false;
    result["error"] = availability["reason"];
    return result;
  }

  bool unchanged = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_ == mode) {
      unchanged = true;
    } else {
      mode_ = mode;
    }
  }
  if (unchanged) {
    Json result;
    result["ok"] = true;
    result["mode"] = availability;
    return result;
  }

  std_msgs::msg::Bool message;
  message.data = (mode == "navigation");
  mode_pub_->publish(message);

  Json result;
  result["ok"] = true;
  result["mode"] = mode_snapshot();
  return result;
}

Json NavAdapter::clear_live_map() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (mode_ != "mapping") {
      Json result;
      result["ok"] = false;
      result["message"] = "请先切换到建图模式";
      return result;
    }
  }

  if (!clear_map_client_->wait_for_service(std::chrono::milliseconds(500))) {
    Json result;
    result["ok"] = false;
    result["message"] = "在线 2D 地图清空服务不可用";
    return result;
  }

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto future_and_id = clear_map_client_->async_send_request(request);
  if (future_and_id.wait_for(std::chrono::seconds(3)) !=
      std::future_status::ready) {
    clear_map_client_->remove_pending_request(future_and_id.request_id);
    Json result;
    result["ok"] = false;
    result["message"] = "等待在线地图清空服务超时";
    return result;
  }

  try {
    const auto response = future_and_id.get();
    Json result;
    result["ok"] = response->success;
    result["message"] = response->message;
    return result;
  } catch (const std::exception& error) {
    Json result;
    result["ok"] = false;
    result["message"] = std::string("清空在线地图失败: ") + error.what();
    return result;
  }
}

// ---------------------------------------------------------------------------
// 指令
// ---------------------------------------------------------------------------

Json NavAdapter::trigger_relocalization() {
  const double now = wall_now();
  Json result;
  if (!relocalization_client_) {
    result["ok"] = false;
    result["message"] = "重定位服务不可用（导航栈未以先验地图模式运行）";
  } else if (!relocalization_client_->wait_for_service(std::chrono::milliseconds(300))) {
    result["ok"] = false;
    result["message"] = "重定位服务不可用（导航栈未以先验地图模式运行）";
  } else {
    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    auto future_and_id = relocalization_client_->async_send_request(request);
    if (future_and_id.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
      relocalization_client_->remove_pending_request(future_and_id.request_id);
      result["ok"] = false;
      result["message"] = "等待重定位服务响应超时";
    } else {
      try {
        const auto response = future_and_id.get();
        result["ok"] = response->success;
        result["message"] = response->message;
      } catch (const std::exception& error) {
        result["ok"] = false;
        result["message"] = std::string("触发重定位失败: ") + error.what();
      }
    }
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    relocalization_attempted_ = true;
    relocalization_ok_ = result.value("ok", false);
    relocalization_message_ = result.value("message", "");
    relocalization_ts_ = now;
  }
  return result;
}

void NavAdapter::publish_goal(double x, double y, double yaw) {
  const Json mode = mode_snapshot();
  if (mode["current"].get<std::string>() != "navigation" ||
      !mode["navigation_available"].get<bool>()) {
    const auto reason = mode.value("reason", "");
    throw nav_web::conflict(reason.empty() ? "请先切换到导航模式" : reason);
  }

  geometry_msgs::msg::PoseStamped message;
  message.header.frame_id = options_.world_frame;
  message.pose.position.x = x;
  message.pose.position.y = y;
  // 与 Python _quaternion_from_yaw 一致：roll=pitch=0。
  message.pose.orientation.x = 0.0;
  message.pose.orientation.y = 0.0;
  message.pose.orientation.z = std::sin(yaw / 2.0);
  message.pose.orientation.w = std::cos(yaw / 2.0);
  std::lock_guard<std::mutex> lock(mutex_);
  if (mode_ != "navigation" || estop_) throw nav_web::conflict("导航未就绪");
  goal_stamp_ns_ = std::max(this->now().nanoseconds(), goal_stamp_ns_ + 1);
  message.header.stamp = rclcpp::Time(goal_stamp_ns_);
  goal_ = Pose{x, y, yaw};
  goal_reached_ = false;
  if (goal_pub_) {
    goal_pub_->publish(message);
  } else {
    nav_msgs::msg::Path command;
    command.header = message.header;
    command.poses.push_back(message);
    command_pub_->publish(command);
  }
}

void NavAdapter::cancel_goal() {
  nav_msgs::msg::Path message;
  message.header.stamp = this->now();
  message.header.frame_id = options_.world_frame;
  std::lock_guard<std::mutex> lock(mutex_);
  command_pub_->publish(message);
  goal_.reset();
  goal_reached_ = false;
}

bool NavAdapter::goal_reached() {
  std::lock_guard<std::mutex> lock(mutex_);
  return goal_reached_;
}

Json NavAdapter::set_estop(bool enabled) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    estop_ = enabled;
  }
  if (enabled) {
    set_teleop(false, 0.0, 0.0);
    publish_twist(0.0, 0.0);
    publish_twist(0.0, 0.0);
    publish_twist(0.0, 0.0);
  }
  publish_estop();

  Json result;
  result["estop"] = enabled;
  return result;
}

void NavAdapter::publish_estop() {
  std_msgs::msg::Bool message;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    message.data = estop_;
  }
  estop_pub_->publish(message);
}

Json NavAdapter::set_chassis_enabled(bool on) {
  if (!chassis_client_->wait_for_service(std::chrono::milliseconds(500))) {
    Json result;
    result["ok"] = false;
    result["message"] = "底盘使能服务不可用（璇玑桥接未运行）";
    return result;
  }

  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = on;
  auto future_and_id = chassis_client_->async_send_request(request);
  if (future_and_id.wait_for(std::chrono::seconds(5)) !=
      std::future_status::ready) {
    chassis_client_->remove_pending_request(future_and_id.request_id);
    Json result;
    result["ok"] = false;
    result["message"] = "等待底盘使能服务响应超时";
    return result;
  }

  try {
    const auto response = future_and_id.get();
    Json result;
    result["ok"] = response->success;
    result["message"] = response->message;
    return result;
  } catch (const std::exception& error) {
    Json result;
    result["ok"] = false;
    result["message"] = std::string("底盘使能调用失败: ") + error.what();
    return result;
  }
}

Json NavAdapter::set_teleop(bool enabled, double linear, double angular) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (enabled && estop_) {
      throw nav_web::conflict("急停已触发，请先解除急停");
    }
    teleop_enabled_ = enabled;
    teleop_linear_cmd_ =
        std::max(-options_.teleop_linear,
                 std::min(options_.teleop_linear, linear));
    teleop_angular_cmd_ =
        std::max(-options_.teleop_angular,
                 std::min(options_.teleop_angular, angular));
    teleop_stamp_ = wall_now();
  }

  if (!enabled) {
    publish_twist(0.0, 0.0);
    publish_twist(0.0, 0.0);
  }

  bool current_enabled = false;
  double current_linear = 0.0;
  double current_angular = 0.0;
  std::uint64_t published = 0;
  std::pair<double, double> last{0.0, 0.0};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    current_enabled = teleop_enabled_;
    current_linear = teleop_linear_cmd_;
    current_angular = teleop_angular_cmd_;
    published = teleop_published_;
    last = teleop_last_;
  }
  return teleop_json(current_enabled, current_linear, current_angular, published,
                     last);
}

void NavAdapter::teleop_tick() {
  bool enabled = false;
  double stamp = 0.0;
  double linear = 0.0;
  double angular = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    enabled = teleop_enabled_;
    stamp = teleop_stamp_;
    linear = teleop_linear_cmd_;
    angular = teleop_angular_cmd_;
  }
  if (!enabled) {
    return;
  }
  if (wall_now() - stamp > kTeleopTimeoutSeconds) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      teleop_enabled_ = false;
    }
    publish_twist(0.0, 0.0);
    return;
  }
  publish_twist(linear, angular);
}

void NavAdapter::publish_twist(double linear, double angular) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++teleop_published_;
    teleop_last_ = {linear, angular};
    last_teleop_publish_ = wall_now();
  }

  geometry_msgs::msg::Twist message;
  message.linear.x = linear;
  message.angular.z = angular;
  // 与 Python 一致：底盘执行节点在跑时发接管话题，否则退回底盘直控话题。
  // ros2_control 链路下 astrall_cmd_vel_mux 的 manual_topic 就是 /cmd_vel，
  // 因此这里仍走 cmd_pub_（直控），避免 /teleop/cmd_vel 无人订阅。
  if (graph_has_node(*this, "robot_control")) {
    teleop_pub_->publish(message);
  } else {
    cmd_pub_->publish(message);
  }
}

}  // namespace nav_web
