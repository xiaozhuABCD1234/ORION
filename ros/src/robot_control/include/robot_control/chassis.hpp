#pragma once

#include <string>

#include "robot_control/types.hpp"

namespace robot_control {

enum class ChassisType { kDifferential, kAckermann, kOmnidirectional };

ChassisType chassisTypeFromString(const std::string& name);

std::string chassisTypeToString(ChassisType type);

struct ChassisParams {
  ChassisType type = ChassisType::kDifferential;
  double wheelbase = 0.50;
  double track_width = 0.40;
  double max_steering = 0.60;
  double lateral_scale = 1.0;
};

struct ChassisLimits {
  double max_linear_velocity = 0.80;
  double max_angular_velocity = 1.20;
  double max_linear_acceleration = 0.80;
  double max_angular_acceleration = 2.00;
};

// Maps a planar (v, omega) command onto the actuators of the selected chassis.
struct ChassisOutput {
  double linear = 0.0;
  double lateral = 0.0;
  double angular = 0.0;
  double steering = 0.0;
};

ChassisOutput toChassis(const Command& command, const ChassisParams& params);

// Slew-rate limits shared by every chassis.
Command applyLimits(const Command& previous, const Command& desired, double dt,
                    const ChassisLimits& limits);

}
