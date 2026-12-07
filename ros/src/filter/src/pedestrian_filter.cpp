#include "filter/pedestrian_filter.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace filter {

PedestrianFilter::PedestrianFilter(const FilterParams& filter_params,
                                   const PedestrianParams& pedestrian_params)
    : voxels_(filter_params), params_(pedestrian_params) {
  params_.cell_size = std::max(0.05, params_.cell_size);
  params_.min_points = std::max(1, params_.min_points);
  params_.max_width = std::max(params_.cell_size, params_.max_width);
  params_.max_depth = std::max(params_.cell_size, params_.max_depth);
  params_.max_extent = std::max(params_.min_extent, params_.max_extent);
  params_.min_aspect = std::max(0.0, params_.min_aspect);
}

void PedestrianFilter::reset() {
  voxels_.reset();
  candidates_.clear();
  candidate_mask_.clear();
}

bool PedestrianFilter::accepts(const Cluster& cluster) const {
  const double width = cluster.max_x - cluster.min_x;
  const double depth = cluster.max_y - cluster.min_y;
  const double extent = cluster.max_z - cluster.min_z;
  if (static_cast<int>(cluster.points) < params_.min_points) return false;
  if (width > params_.max_width || depth > params_.max_depth) return false;
  if (extent < params_.min_extent || extent > params_.max_extent) return false;
  if (width * depth > params_.max_footprint) return false;
  if (extent < params_.min_aspect * std::max(width, depth)) return false;
  return true;
}

PedestrianStats PedestrianFilter::filter(const std::vector<Eigen::Vector3f>& points,
                                         const Eigen::Vector3f& origin,
                                         std::vector<uint8_t>* pedestrian_mask) {
  PedestrianStats stats;
  stats.voxel = voxels_.filter(points, origin, &candidate_mask_);
  pedestrian_mask->assign(points.size(), 0);

  candidates_.clear();
  for (size_t index = 0; index < candidate_mask_.size(); ++index) {
    if (candidate_mask_[index] != 0) candidates_.push_back(static_cast<int32_t>(index));
  }
  if (candidates_.empty()) {
    stats.voxel.dynamic_points = 0;
    return stats;
  }

  // 候选点转 PCL。原来的网格并查集只按 cell_size 的 8 邻域判连通,
  // 等价连通尺度约为 sqrt(2)*cell_size(默认 cell=0.30 → 0.42m);
  // PCL 欧氏聚类用 1.4*cell_size,并限制在 [0.30, 0.42]m。
  // 保留非有限点跳过,避免污染 KdTree。
  const double tolerance = std::min(0.42, std::max(0.30, 1.4 * params_.cell_size));
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
  cloud->reserve(candidates_.size());
  std::vector<int32_t> point_index;
  point_index.reserve(candidates_.size());
  for (const int32_t index : candidates_) {
    const Eigen::Vector3f& point = points[static_cast<size_t>(index)];
    if (!std::isfinite(point.x()) || !std::isfinite(point.y()) || !std::isfinite(point.z())) {
      continue;
    }
    cloud->push_back(pcl::PointXYZ(point.x(), point.y(), point.z()));
    point_index.push_back(index);
  }
  if (cloud->empty()) {
    stats.voxel.dynamic_points = 0;
    return stats;
  }

  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());
  tree->setInputCloud(cloud);
  std::vector<pcl::PointIndices> cluster_indices;
  pcl::EuclideanClusterExtraction<pcl::PointXYZ> extraction;
  extraction.setClusterTolerance(tolerance);
  // min_points 的语义仍由 accepts() 检查:这里返回所有连通簇,
  // 小于 min_points 的簇按 keep_unmatched 规则处理,与旧实现一致。
  extraction.setMinClusterSize(1);
  extraction.setMaxClusterSize(static_cast<int>(cloud->size()));
  extraction.setSearchMethod(tree);
  extraction.setInputCloud(cloud);
  extraction.extract(cluster_indices);

  std::vector<Cluster> clusters(cluster_indices.size());
  for (size_t slot = 0; slot < cluster_indices.size(); ++slot) {
    Cluster& cluster = clusters[slot];
    bool initialized = false;
    for (const int cluster_point : cluster_indices[slot].indices) {
      const pcl::PointXYZ& point = cloud->points[static_cast<size_t>(cluster_point)];
      if (!initialized) {
        initialized = true;
        cluster.min_x = cluster.max_x = static_cast<double>(point.x);
        cluster.min_y = cluster.max_y = static_cast<double>(point.y);
        cluster.min_z = cluster.max_z = static_cast<double>(point.z);
        cluster.points = 0;
      }
      cluster.min_x = std::min(cluster.min_x, static_cast<double>(point.x));
      cluster.max_x = std::max(cluster.max_x, static_cast<double>(point.x));
      cluster.min_y = std::min(cluster.min_y, static_cast<double>(point.y));
      cluster.max_y = std::max(cluster.max_y, static_cast<double>(point.y));
      cluster.min_z = std::min(cluster.min_z, static_cast<double>(point.z));
      cluster.max_z = std::max(cluster.max_z, static_cast<double>(point.z));
      ++cluster.points;
    }
  }
  stats.clusters = cluster_indices.size();

  for (size_t slot = 0; slot < cluster_indices.size(); ++slot) {
    const bool accepted = accepts(clusters[slot]);
    if (accepted) {
      ++stats.pedestrian_clusters;
      for (const int cluster_point : cluster_indices[slot].indices) {
        (*pedestrian_mask)[static_cast<size_t>(point_index[static_cast<size_t>(cluster_point)])] = 1;
        ++stats.pedestrian_points;
      }
    } else {
      ++stats.rejected_clusters;
      if (!params_.keep_unmatched) {
        for (const int cluster_point : cluster_indices[slot].indices) {
          (*pedestrian_mask)[static_cast<size_t>(point_index[static_cast<size_t>(cluster_point)])] =
              1;
          ++stats.pedestrian_points;
        }
      }
    }
  }
  stats.voxel.dynamic_points = stats.pedestrian_points;
  return stats;
}

}
