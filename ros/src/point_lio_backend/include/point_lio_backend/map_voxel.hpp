#pragma once

#include "point_lio_backend/types.hpp"

namespace point_lio_backend {

PointCloudPtr voxelizeMap(const PointCloudPtr& cloud, float leaf_size);

}  // namespace point_lio_backend
