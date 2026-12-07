// M1 import/typesupport smoke for the Bazel-generated drdds interfaces.

#include <gtest/gtest.h>

#include <drdds/msg/nav_cmd.hpp>
#include <drdds/msg/motion_state.hpp>
#include <rosidl_typesupport_cpp/message_type_support.hpp>
#include <rosidl_typesupport_cpp/message_type_support_dispatch.hpp>

TEST(DrddsBazel, CppMessagesAndFastrtpsTypesupport) {
  drdds::msg::NavCmd cmd;
  cmd.header.frame_id = 42;
  cmd.header.timestamp.sec = 1;
  cmd.header.timestamp.nsec = 2;
  cmd.data.x_vel = 0.5f;
  cmd.data.y_vel = -0.25f;
  cmd.data.yaw_vel = 0.1f;

  drdds::msg::MotionState state;
  state.data.state = 3;

  const rosidl_message_type_support_t* ts =
      rosidl_typesupport_cpp::get_message_type_support_handle<drdds::msg::NavCmd>();
  ASSERT_NE(ts, nullptr);

  const rosidl_message_type_support_t* fastrtps =
      rosidl_typesupport_cpp::get_message_typesupport_handle_function(
          ts, "rosidl_typesupport_fastrtps_cpp");
  ASSERT_NE(fastrtps, nullptr);
}
