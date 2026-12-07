#pragma once

#include <array>
#include <limits>
#include <unordered_map>

#include "point_lio_backend/types.hpp"

namespace point_lio_backend {

class MultiviewFloorFilter {
 public:
  explicit MultiviewFloorFilter(const FloorFilterParams& params) : params_(params) {}

  PointCloudPtr filter(const PointCloudPtr& cloud_body, const Eigen::Isometry3d& pose_raw,
                       double stamp);
  void reset();

 private:
  struct Cell {
    int x;
    int y;
    int z;

    bool operator==(const Cell& other) const {
      return x == other.x && y == other.y && z == other.z;
    }
  };

  struct CellHash {
    size_t operator()(const Cell& cell) const;
  };

  struct HeightObservation {
    Cell view{};
    double stamp = 0.0;
    float mean = 0.0f;
    float min = 0.0f;
    float max = 0.0f;
    int count = 0;
  };

  struct GroundCell {
    std::array<HeightObservation, 6> observations;
    double last_seen = -1.0;
    double supported_until = -1.0;
    float height = std::numeric_limits<float>::quiet_NaN();
  };

  struct SurfaceObservation {
    Cell view{};
    Eigen::Vector3f point = Eigen::Vector3f::Zero();
    double stamp = -1.0;
  };

  struct SurfaceCell {
    std::array<SurfaceObservation, 2> observations;
    double last_seen = -1.0;
  };

  static Cell cellOf(const Eigen::Vector3f& point, float resolution);
  static void updateGroundHeight(GroundCell& cell, double stamp);
  void remember(const Eigen::Vector3f& point, const Eigen::Vector3f& offset,
                const Cell& view, double stamp, std::vector<GroundCell*>& touched);
  void prune(const Eigen::Vector3f& origin, double stamp);
  bool hasMirrorSupport(const Eigen::Vector3f& point, const Cell& view, double stamp) const;
  Eigen::Vector3f vertex(int x, int y, double stamp) const;
  bool isReflection(const Eigen::Vector3f& origin, const Eigen::Vector3f& ray,
                    const Cell& view, double stamp) const;

  FloorFilterParams params_;
  std::unordered_map<Cell, GroundCell, CellHash> ground_;
  std::unordered_map<Cell, SurfaceCell, CellHash> surfaces_;
  double last_stamp_ = -1.0;
  double last_prune_ = -1.0;
};

}  // namespace point_lio_backend
