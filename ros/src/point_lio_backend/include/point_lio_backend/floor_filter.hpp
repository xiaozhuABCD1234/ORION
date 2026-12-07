#pragma once

#include <deque>
#include <vector>

#include "point_lio_backend/types.hpp"

namespace point_lio_backend {

class FloorFilter {
 public:
  explicit FloorFilter(const FloorFilterParams& params) : params_(params) {}

  PointCloudPtr filter(const PointCloudPtr& cloud_body, const Eigen::Isometry3d& pose_raw,
                       double stamp);
  void reset() { history_.clear(); }

 private:
  struct FloorFrame {
    double stamp = 0.0;
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    std::vector<Eigen::Vector3f> points;
  };

  FloorFilterParams params_;
  std::deque<FloorFrame> history_;
};

}  // namespace point_lio_backend
