// M0 Bazel/ROS 2 Jazzy smoke node.
//
// Kept deliberately small: it initializes rclcpp, constructs a node and a
// publisher, then exits. Building this on x86_64 and aarch64 is the M0 gate;
// running it exercises the typesupport/dlopen path.

#include <chrono>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<rclcpp::Node>("orion_bazel_smoke");
  auto publisher = node->create_publisher<std_msgs::msg::String>("orion_smoke", 10);

  std_msgs::msg::String message;
  message.data = "orion bazel smoke";
  publisher->publish(message);

  RCLCPP_INFO(node->get_logger(), "ORION Bazel smoke OK (ROS 2 Jazzy)");

  // Give the middleware a moment to flush before shutdown.
  rclcpp::sleep_for(std::chrono::milliseconds(100));
  rclcpp::shutdown();
  return 0;
}
