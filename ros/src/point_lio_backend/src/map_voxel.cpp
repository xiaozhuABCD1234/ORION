#include "point_lio_backend/map_voxel.hpp"

#include <pcl/common/common.h>
#include <pcl/common/point_tests.h>
#include <pcl/filters/voxel_grid.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>

namespace point_lio_backend {
namespace {

using Voxel = std::array<int64_t, 3>;

struct VoxelHash {
  size_t operator()(const Voxel& voxel) const {
    return static_cast<uint64_t>(voxel[0]) * 73856093u ^
           static_cast<uint64_t>(voxel[1]) * 19349663u ^
           static_cast<uint64_t>(voxel[2]) * 83492791u;
  }
};

struct Centroid {
  Eigen::Vector4d sum = Eigen::Vector4d::Zero();
  size_t count = 0;
};

PointCloudPtr sparseCentroids(const PointCloudT& cloud, float inverse_leaf) {
  std::unordered_map<Voxel, Centroid, VoxelHash> cells;
  cells.reserve(std::min<size_t>(cloud.size(), 1000000u));
  for (const auto& point : cloud) {
    if (!pcl::isFinite(point)) continue;
    const Voxel key{static_cast<int64_t>(std::floor(point.x * inverse_leaf)),
                    static_cast<int64_t>(std::floor(point.y * inverse_leaf)),
                    static_cast<int64_t>(std::floor(point.z * inverse_leaf))};
    auto& cell = cells[key];
    cell.sum += Eigen::Vector4d(point.x, point.y, point.z, point.intensity);
    ++cell.count;
  }
  auto output = std::make_shared<PointCloudT>();
  output->header = cloud.header;
  output->sensor_origin_ = cloud.sensor_origin_;
  output->sensor_orientation_ = cloud.sensor_orientation_;
  output->reserve(cells.size());
  for (const auto& entry : cells) {
    const auto& cell = entry.second;
    const Eigen::Vector4f mean = (cell.sum / static_cast<double>(cell.count)).cast<float>();
    PointT point;
    point.getVector3fMap() = mean.head<3>();
    point.intensity = mean.w();
    output->push_back(point);
  }
  return output;
}

}  // namespace

PointCloudPtr voxelizeMap(const PointCloudPtr& cloud, float leaf_size) {
  if (!cloud || cloud->empty() || !(leaf_size > 0.0f)) return cloud;
  const float inverse_leaf = 1.0f / leaf_size;
  Eigen::Vector4f low, high;
  pcl::getMinMax3D(*cloud, low, high);
  const Eigen::Array3d low_index = (low.head<3>() * inverse_leaf).cast<double>().array();
  const Eigen::Array3d high_index = (high.head<3>() * inverse_leaf).cast<double>().array();
  if (!low_index.isFinite().all() || !high_index.isFinite().all() ||
      (high_index < low_index).any() ||
      std::max(low_index.abs().maxCoeff(), high_index.abs().maxCoeff()) >= 0x1p63) {
    return cloud;
  }
  const double max_pcl_index = std::numeric_limits<int32_t>::max();
  // PCL 的 VoxelGrid 将 XYZ 体素拼成 32 位索引，跨度过大时会原样返回输入。
  if ((high_index.floor() - low_index.floor() + 1.0).prod() > max_pcl_index ||
      std::max(low_index.abs().maxCoeff(), high_index.abs().maxCoeff()) > max_pcl_index) {
    return sparseCentroids(*cloud, inverse_leaf);
  }
  auto output = std::make_shared<PointCloudT>();
  pcl::VoxelGrid<PointT> voxel;
  voxel.setLeafSize(leaf_size, leaf_size, leaf_size);
  voxel.setInputCloud(cloud);
  voxel.filter(*output);
  return output;
}

}  // namespace point_lio_backend
