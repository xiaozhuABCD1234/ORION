#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace nav_web {

struct Pose {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct Waypoint {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double dwell{0.0};
  std::string name;
};

struct MapMeta {
  std::uint64_t version{0};
  int width{0};
  int height{0};
  double resolution{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
  std::string frame_id{"map"};
  bool ready{false};
};

/** 行主序 int8 栅格：-1 未知、0 空闲、1..100 占据。行 0 对应地图最小 y。 */
struct MapSnapshot {
  MapMeta meta;
  std::vector<std::int8_t> data;
};

}  // namespace nav_web
