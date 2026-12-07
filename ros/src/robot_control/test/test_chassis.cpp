#include <gtest/gtest.h>

#include <cmath>

#include "robot_control/chassis.hpp"

TEST(Chassis, ParsesTypeNames) {
  EXPECT_EQ(robot_control::chassisTypeFromString("differential"),
            robot_control::ChassisType::kDifferential);
  EXPECT_EQ(robot_control::chassisTypeFromString("Ackermann"),
            robot_control::ChassisType::kAckermann);
  EXPECT_EQ(robot_control::chassisTypeFromString("omni"),
            robot_control::ChassisType::kOmnidirectional);
}

TEST(Chassis, DifferentialPassesTwistThrough) {
  robot_control::ChassisParams params;
  params.type = robot_control::ChassisType::kDifferential;
  const auto out = robot_control::toChassis(robot_control::Command{0.5, 0.3}, params);
  EXPECT_NEAR(out.linear, 0.5, 1e-9);
  EXPECT_NEAR(out.angular, 0.3, 1e-9);
  EXPECT_NEAR(out.steering, 0.0, 1e-9);
}

TEST(Chassis, AckermannMapsOmegaToSteering) {
  robot_control::ChassisParams params;
  params.type = robot_control::ChassisType::kAckermann;
  params.wheelbase = 1.0;
  params.max_steering = 1.0;
  const auto out = robot_control::toChassis(robot_control::Command{1.0, 0.5}, params);
  EXPECT_NEAR(out.steering, std::atan(0.5), 1e-9);
  EXPECT_NEAR(out.linear, 1.0, 1e-9);
}

TEST(Chassis, AckermannClampsSteering) {
  robot_control::ChassisParams params;
  params.type = robot_control::ChassisType::kAckermann;
  params.wheelbase = 1.0;
  params.max_steering = 0.2;
  const auto out = robot_control::toChassis(robot_control::Command{1.0, 5.0}, params);
  EXPECT_NEAR(out.steering, 0.2, 1e-9);
}

TEST(Chassis, LimitsRespectAccelerationAndVelocity) {
  robot_control::ChassisLimits limits;
  limits.max_linear_velocity = 1.0;
  limits.max_linear_acceleration = 1.0;
  limits.max_angular_velocity = 2.0;
  limits.max_angular_acceleration = 2.0;
  const auto out = robot_control::applyLimits({0.0, 0.0}, {5.0, 5.0}, 0.1, limits);
  EXPECT_NEAR(out.linear, 0.1, 1e-9);
  EXPECT_NEAR(out.angular, 0.2, 1e-9);
}
