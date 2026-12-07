// M1 import/typesupport smoke for the Bazel-generated robot_control interfaces.

#include <gtest/gtest.h>

#include <robot_control/msg/local_trajectory.hpp>
#include <rosidl_typesupport_cpp/message_type_support.hpp>
#include <rosidl_typesupport_cpp/message_type_support_dispatch.hpp>

TEST(RobotControlBazel, CppMessageWithSystemDependencies) {
  robot_control::msg::LocalTrajectory trajectory;
  trajectory.header.frame_id = "map";
  trajectory.poses.resize(1);
  trajectory.poses[0].x = 1.0;
  trajectory.poses[0].y = 2.0;
  trajectory.linear_velocity.push_back(0.5);
  trajectory.angular_velocity.push_back(0.1);

  const rosidl_message_type_support_t* ts =
      rosidl_typesupport_cpp::get_message_type_support_handle<
          robot_control::msg::LocalTrajectory>();
  ASSERT_NE(ts, nullptr);

  const rosidl_message_type_support_t* fastrtps =
      rosidl_typesupport_cpp::get_message_typesupport_handle_function(
          ts, "rosidl_typesupport_fastrtps_cpp");
  ASSERT_NE(fastrtps, nullptr);
}
