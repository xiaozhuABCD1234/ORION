#include "robot_control/chassis.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace robot_control {

namespace {

std::string lower(const std::string& text) {
  std::string out;
  out.reserve(text.size());
  for (const char c : text) {
    out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
  }
  return out;
}

double rateLimit(double previous, double desired, double max_step) {
  if (max_step <= 0.0) return desired;
  return std::clamp(desired, previous - max_step, previous + max_step);
}

}

ChassisType chassisTypeFromString(const std::string& name) {
  const std::string key = lower(name);
  if (key == "ackermann" || key == "car") return ChassisType::kAckermann;
  if (key == "omnidirectional" || key == "omni" || key == "mecanum") {
    return ChassisType::kOmnidirectional;
  }
  return ChassisType::kDifferential;
}

std::string chassisTypeToString(ChassisType type) {
  switch (type) {
    case ChassisType::kAckermann:
      return "ackermann";
    case ChassisType::kOmnidirectional:
      return "omnidirectional";
    case ChassisType::kDifferential:
    default:
      return "differential";
  }
}

ChassisOutput toChassis(const Command& command, const ChassisParams& params) {
  ChassisOutput output;
  output.linear = command.linear;
  output.angular = command.angular;
  switch (params.type) {
    case ChassisType::kAckermann: {
      const double speed = std::max(std::fabs(command.linear), 1.0e-3);
      const double steering = std::atan(params.wheelbase * command.angular / speed);
      output.steering = std::clamp(steering, -params.max_steering, params.max_steering);
      break;
    }
    case ChassisType::kOmnidirectional:
      output.lateral = 0.0;
      break;
    case ChassisType::kDifferential:
    default:
      break;
  }
  return output;
}

Command applyLimits(const Command& previous, const Command& desired, double dt,
                    const ChassisLimits& limits) {
  const double step = std::max(1.0e-3, dt);
  Command limited;
  limited.linear = rateLimit(previous.linear, desired.linear,
                             limits.max_linear_acceleration * step);
  limited.angular = rateLimit(previous.angular, desired.angular,
                              limits.max_angular_acceleration * step);
  limited.linear = std::clamp(limited.linear, -limits.max_linear_velocity,
                              limits.max_linear_velocity);
  limited.angular = std::clamp(limited.angular, -limits.max_angular_velocity,
                               limits.max_angular_velocity);
  return limited;
}

}
