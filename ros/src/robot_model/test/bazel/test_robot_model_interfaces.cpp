// M1 import/typesupport smoke for the Bazel-generated robot_model interfaces.

#include <gtest/gtest.h>

#include <robot_model/msg/robot_profile.hpp>
#include <rosidl_typesupport_cpp/message_type_support.hpp>
#include <rosidl_typesupport_cpp/message_type_support_dispatch.hpp>

TEST(RobotModelBazel, CppMessageWithGeometryDependencies) {
  robot_model::msg::RobotProfile profile;
  profile.header.frame_id = "base_link";
  profile.footprint.points.resize(2);
  profile.footprint.points[0].x = -0.5;
  profile.footprint.points[1].x = 0.5;
  profile.inscribed_radius = 0.2;
  profile.max_linear_velocity = 1.0;

  const rosidl_message_type_support_t* ts =
      rosidl_typesupport_cpp::get_message_type_support_handle<
          robot_model::msg::RobotProfile>();
  ASSERT_NE(ts, nullptr);

  const rosidl_message_type_support_t* fastrtps =
      rosidl_typesupport_cpp::get_message_typesupport_handle_function(
          ts, "rosidl_typesupport_fastrtps_cpp");
  ASSERT_NE(fastrtps, nullptr);
}
