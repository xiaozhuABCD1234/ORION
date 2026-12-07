#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <robot_control/msg/local_trajectory.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "nav_web/json_util.hpp"
#include "nav_web/map_store.hpp"
#include "nav_web/mission.hpp"
#include "nav_web/types.hpp"

namespace nav_web {

struct AdapterOptions {
  std::string map_topic{"/occupancy_map_2d/map"};
  std::string path_topic{"/planner/path"};
  std::string local_path_topic{"/planner/local_trajectory"};
  std::string local_costmap_topic{"/local_costmap/costmap"};
  std::string footprint_topic{"/local_costmap/published_footprint"};
  std::string goal_topic{"/goal_pose"};
  std::string command_topic{"/planner/web_command"};
  std::string estop_topic{"/estop"};
  std::string chassis_enabled_topic{"/astrall/enabled"};
  std::string teleop_topic{"/teleop/cmd_vel"};
  std::string cmd_vel_topic{"/cmd_vel"};
  std::string navigation_mode_topic{"/nav_web/navigation_enabled"};
  std::string clear_map_service{"/occupancy_map_2d/clear"};
  std::string chassis_enable_service{"/astrall/enable"};
  std::string relocalization_service{"/relocalization/trigger"};
  std::string world_frame{"map"};
  std::string robot_frame{"base_footprint"};
  double teleop_linear{0.6};
  double teleop_angular{1.2};
  bool use_sim_time{false};
};

/**
 * ROS 侧适配器：栅格/路径/急停/底盘订阅，目标、轨迹、遥控发布，
 * TF 读机器人位姿，模式与建图状态查询。所有公开方法线程安全。
 */
// 注意：不要再继承 std::enable_shared_from_this<NavAdapter>。
// rclcpp::Node 自身已继承 std::enable_shared_from_this<Node>，双重继承会让
// libstdc++ 无法确定唯一的 enable_shared_from_this 基类（不初始化 weak_this），
// 所有 shared_from_this() 调用都会抛 std::bad_weak_ptr。这里复用 Node 的即可。
class NavAdapter : public rclcpp::Node, public MissionAdapter {
public:
  NavAdapter(MapStore* map_store, const AdapterOptions& options);
  ~NavAdapter() override;

  MapStore* map_store() const { return map_store_; }

  NavAdapter(const NavAdapter&) = delete;
  NavAdapter& operator=(const NavAdapter&) = delete;

  /** 单独线程跑 MultiThreadedExecutor（4 线程），供 HTTP 线程并发调用。 */
  void start_spin(std::size_t threads = 4);
  void stop_spin();

  /** adapter 负责的字段（不含 mission/record，那两项由 HTTP 层合并）。 */
  Json snapshot();
  /** 当前局部代价图数据；仅在界面请求叠加层时序列化栅格。 */
  Json local_costmap_snapshot();

  Json mode_snapshot();
  Json set_mode(const std::string& mode);
  Json clear_live_map();

  void publish_goal(double x, double y, double yaw) override;
  void cancel_goal() override;
  bool goal_reached() override;
  std::optional<Pose> robot_pose() override;

  Json set_estop(bool enabled);
  Json set_chassis_enabled(bool on);
  /** 触发先验地图重定位（调用 relocalization 节点的 /relocalization/trigger 服务）。 */
  Json trigger_relocalization();
  Json set_teleop(bool enabled, double linear = 0.0, double angular = 0.0);

private:
  void on_map(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void on_path(const nav_msgs::msg::Path::SharedPtr msg);
  void on_local_path(const robot_control::msg::LocalTrajectory::SharedPtr msg);
  void on_local_costmap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void on_footprint(const geometry_msgs::msg::PolygonStamped::SharedPtr msg);
  void on_tf(const tf2_msgs::msg::TFMessage::SharedPtr msg);
  void on_estop(const std_msgs::msg::Bool::SharedPtr msg);
  void on_chassis_enabled(const std_msgs::msg::Bool::SharedPtr msg);
  void teleop_tick();
  void publish_twist(double linear, double angular);
  void publish_estop();

  MapStore* map_store_;
  AdapterOptions options_;

  mutable std::mutex mutex_;
  bool estop_{false};
  bool chassis_enabled_{false};
  double chassis_rx_{0.0};
  bool requires_chassis_authority_{false};
  std::optional<Pose> goal_;
  std::int64_t goal_stamp_ns_{0};
  bool goal_reached_{false};
  bool global_ready_{false};
  double global_ready_rx_{0.0};
  std::string local_status_;
  double local_status_rx_{0.0};
  std::string global_plan_status_{"unknown"};
  std::string local_plan_status_{"unknown"};
  std::vector<std::pair<double, double>> path_;
  std::vector<std::pair<double, double>> local_path_;
  nav_msgs::msg::OccupancyGrid::SharedPtr local_costmap_;
  std::uint64_t local_costmap_version_{0};
  std::string footprint_frame_;
  std::vector<std::pair<double, double>> footprint_;
  std::uint64_t path_version_{0};
  bool teleop_enabled_{false};
  double teleop_linear_cmd_{0.0};
  double teleop_angular_cmd_{0.0};
  double teleop_stamp_{0.0};
  std::uint64_t teleop_published_{0};
  std::pair<double, double> teleop_last_{0.0, 0.0};
  std::string mode_{"mapping"};
  double graph_checked_{0.0};
  std::vector<std::string> navigation_missing_{"planner", "robot_control"};
  double tf_wall_{0.0};
  double last_teleop_publish_{0.0};
  bool relocalization_ok_{false};
  bool relocalization_attempted_{false};
  std::string relocalization_message_;
  double relocalization_ts_{0.0};

  // ROS 句柄
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<robot_control::msg::LocalTrajectory>::SharedPtr local_path_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr local_costmap_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PolygonStamped>::SharedPtr footprint_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr chassis_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr global_ready_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr local_status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr global_plan_status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr local_plan_status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr reached_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr mode_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr teleop_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr clear_map_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr relocalization_client_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr chassis_client_;
  rclcpp::TimerBase::SharedPtr teleop_timer_;

  tf2_ros::Buffer tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::executors::MultiThreadedExecutor::SharedPtr executor_;
  std::thread spin_thread_;
};

}  // namespace nav_web
