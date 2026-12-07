// M0 runtime smoke test: rclcpp init + node + publisher type support.

#include <gtest/gtest.h>

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

TEST(OrionBazelSmoke, RclcppNodeAndPublisher) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }

  auto node = std::make_shared<rclcpp::Node>("orion_bazel_smoke_test");
  auto publisher = node->create_publisher<std_msgs::msg::String>("orion_smoke_test", 10);
  ASSERT_NE(publisher, nullptr);

  std_msgs::msg::String message;
  message.data = "orion bazel smoke test";
  publisher->publish(message);

  rclcpp::shutdown();
}
