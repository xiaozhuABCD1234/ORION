#pragma once

#include <optional>

#include "point_lio_backend/types.hpp"

namespace point_lio_backend {

struct WallAlignment {
  double yaw_rad;
  size_t support;
};

// 输入为重力对齐、以启动位置为原点的点云。返回 map<-odom 的航向修正。
std::optional<WallAlignment> estimateWallAlignment(const PointCloudT& cloud);

}  // namespace point_lio_backend
