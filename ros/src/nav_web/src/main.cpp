#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "nav_web/http_server.hpp"
#include "nav_web/map_store.hpp"
#include "nav_web/mission.hpp"
#include "nav_web/recorder.hpp"
#include "nav_web/ros2_adapter.hpp"
#include "nav_web/routes.hpp"

namespace {

volatile std::sig_atomic_t g_stop = 0;
volatile std::sig_atomic_t g_stop_signal = 0;

void on_signal(int signal) {
  g_stop_signal = signal;
  g_stop = 1;
}

struct Options {
  std::string host{"127.0.0.1"};
  int port{18091};
  std::string map_topic{"/occupancy_map_2d/map"};
  std::string path_topic{"/planner/path"};
  std::string local_path_topic{"/planner/local_trajectory"};
  std::string goal_topic{"/goal_pose"};
  std::string command_topic{"/planner/web_command"};
  std::string estop_topic{"/estop"};
  std::string chassis_enabled_topic{"/astrall/enabled"};
  std::string chassis_enable_service{"/astrall/enable"};
  std::string cmd_vel_topic{"/cmd_vel"};
  std::string teleop_topic{"/teleop/cmd_vel"};
  std::string map_frame{"map"};
  std::string base_frame{"base_footprint"};
  double teleop_linear{0.6};
  double teleop_angular{1.2};
  bool sim{false};
  std::string bags_dir{"bags"};
  std::string maps_dir{"PCD/web"};
};

void print_usage(const char* program) {
  std::cerr
      << "用法: " << program << " [--host 127.0.0.1] [--port 18091]\n"
      << "  [--map-topic T] [--path-topic T] [--local-path-topic T]\n"
      << "  [--goal-topic T] [--command-topic T] [--estop-topic T] [--cmd-vel-topic T]\n"
      << "  [--chassis-enabled-topic T] [--chassis-enable-service T]\n"
      << "  [--teleop-topic T] [--map-frame F] [--base-frame F] [--teleop-linear M]\n"
      << "  [--teleop-angular R] [--sim] [--bags-dir DIR] [--maps-dir DIR]\n";
}

/** 解析非 ROS 参数；支持 `--flag value` 与 `--flag=value`。 */
Options parse_args(const std::vector<std::string>& args) {
  Options options;
  for (std::size_t i = 0; i < args.size(); ++i) {
    std::string flag = args[i];
    std::string value;
    bool has_value = false;
    if (const auto eq = flag.find('='); eq != std::string::npos) {
      value = flag.substr(eq + 1);
      flag = flag.substr(0, eq);
      has_value = true;
    }
    auto take = [&]() -> std::string {
      if (has_value) {return value;}
      if (i + 1 >= args.size()) {throw std::runtime_error("参数缺少取值: " + flag);}
      return args[++i];
    };
    if (flag == "-h" || flag == "--help") {
      print_usage("nav_web");
      std::exit(0);
    } else if (flag == "--sim") {
      options.sim = true;
    } else if (flag == "--host") {
      options.host = take();
    } else if (flag == "--port") {
      options.port = std::stoi(take());
    } else if (flag == "--map-topic") {
      options.map_topic = take();
    } else if (flag == "--path-topic") {
      options.path_topic = take();
    } else if (flag == "--local-path-topic") {
      options.local_path_topic = take();
    } else if (flag == "--goal-topic") {
      options.goal_topic = take();
    } else if (flag == "--command-topic") {
      options.command_topic = take();
    } else if (flag == "--estop-topic") {
      options.estop_topic = take();
    } else if (flag == "--chassis-enabled-topic") {
      options.chassis_enabled_topic = take();
    } else if (flag == "--chassis-enable-service") {
      options.chassis_enable_service = take();
    } else if (flag == "--cmd-vel-topic") {
      options.cmd_vel_topic = take();
    } else if (flag == "--teleop-topic") {
      options.teleop_topic = take();
    } else if (flag == "--map-frame") {
      options.map_frame = take();
    } else if (flag == "--base-frame") {
      options.base_frame = take();
    } else if (flag == "--teleop-linear") {
      options.teleop_linear = std::stod(take());
    } else if (flag == "--teleop-angular") {
      options.teleop_angular = std::stod(take());
    } else if (flag == "--bags-dir") {
      options.bags_dir = take();
    } else if (flag == "--maps-dir") {
      options.maps_dir = take();
    } else {
      throw std::runtime_error("未知参数: " + flag);
    }
  }
  return options;
}

}  // namespace

int main(int argc, char** argv) {
  // 自己接管 SIGINT/SIGTERM：rclcpp 自带的 handler 会直接 shutdown，
  // 那样 HTTP/ROS 执行器的清理顺序就失控了，这里统一走主循环的优雅退出。
  struct sigaction action {};
  action.sa_handler = on_signal;
  sigemptyset(&action.sa_mask);
  action.sa_flags = 0;
  sigaction(SIGINT, &action, nullptr);
  sigaction(SIGTERM, &action, nullptr);

  rclcpp::init(argc, argv, rclcpp::InitOptions(),
               rclcpp::SignalHandlerOptions::None);
  auto non_ros_args = rclcpp::remove_ros_arguments(argc, argv);
  // remove_ros_arguments 保留 argv[0]（程序名），解析前去掉。
  if (!non_ros_args.empty() && argc > 0 && non_ros_args.front() == argv[0]) {
    non_ros_args.erase(non_ros_args.begin());
  }

  Options options;
  try {
    options = parse_args(non_ros_args);
  } catch (const std::exception& error) {
    std::cerr << "参数错误: " << error.what() << "\n";
    print_usage(argv[0]);
    rclcpp::shutdown();
    return 2;
  }

  try {
    auto map_store = std::make_shared<nav_web::MapStore>();

    nav_web::AdapterOptions adapter_options;
    adapter_options.map_topic = options.map_topic;
    adapter_options.path_topic = options.path_topic;
    adapter_options.local_path_topic = options.local_path_topic;
    adapter_options.goal_topic = options.goal_topic;
    adapter_options.command_topic = options.command_topic;
    adapter_options.estop_topic = options.estop_topic;
    adapter_options.chassis_enabled_topic = options.chassis_enabled_topic;
    adapter_options.chassis_enable_service = options.chassis_enable_service;
    adapter_options.cmd_vel_topic = options.cmd_vel_topic;
    adapter_options.teleop_topic = options.teleop_topic;
    adapter_options.world_frame = options.map_frame;
    adapter_options.robot_frame = options.base_frame;
    adapter_options.teleop_linear = options.teleop_linear;
    adapter_options.teleop_angular = options.teleop_angular;
    adapter_options.use_sim_time = options.sim;

    auto adapter = std::make_shared<nav_web::NavAdapter>(map_store.get(), adapter_options);
    auto mission = std::make_shared<nav_web::MissionRunner>(adapter);
    nav_web::Recorder recorder(options.bags_dir);

    nav_web::Routes routes(adapter.get(), mission.get(), &recorder, options.maps_dir);
    nav_web::HttpServer server(
        options.host, static_cast<unsigned short>(options.port),
        [&routes](const nav_web::HttpRequest& request) { return routes.handle(request); },
        [&routes]() { return routes.snapshot(); });
    server.start();
    adapter->start_spin(4);

    RCLCPP_INFO(adapter->get_logger(), "nav_web 后端 API: http://%s:%d/", options.host.c_str(),
                options.port);

    while (g_stop == 0 && rclcpp::ok()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    const auto shutdown_start = std::chrono::steady_clock::now();
    auto elapsed_ms = [&shutdown_start]() {
      return std::chrono::duration_cast<std::chrono::milliseconds>(
                 std::chrono::steady_clock::now() - shutdown_start)
          .count();
    };
    RCLCPP_INFO(adapter->get_logger(), "收到 %s，开始退出",
                g_stop_signal == SIGTERM ? "SIGTERM" : "SIGINT");
    try {
      server.stop();
      RCLCPP_INFO(adapter->get_logger(), "HTTP 服务已停止（%ld ms）",
                  static_cast<long>(elapsed_ms()));
    } catch (const std::exception& error) {
      std::cerr << "停止 HTTP 服务失败: " << error.what() << "\n";
    }
    try {
      adapter->stop_spin();
      RCLCPP_INFO(adapter->get_logger(), "ROS 执行器已停止（%ld ms）",
                  static_cast<long>(elapsed_ms()));
    } catch (const std::exception& error) {
      std::cerr << "停止 ROS 执行器失败: " << error.what() << "\n";
    }
    RCLCPP_INFO(rclcpp::get_logger("nav_web"), "nav_web 已退出（%ld ms）",
                static_cast<long>(elapsed_ms()));
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "nav_web 启动失败: " << error.what() << "\n";
    rclcpp::shutdown();
    return 1;
  }
}
