#pragma once

#include <gz/math/Vector3.hh>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

namespace sim {

class VoxelWorld {
 public:
  bool load(const std::string& path) {
    std::ifstream stream(path, std::ios::binary);
    std::string format;
    if (!std::getline(stream, format) || format != "ORION_VOXELS_1") return false;
    constexpr size_t kMaxCells = size_t{128} * 1024 * 1024 * 8;
    size_t cells = 1;
    for (auto& side : dimensions_) {
      if (!(stream >> side) || side <= 0 || static_cast<size_t>(side) > kMaxCells / cells) {
        return false;
      }
      cells *= static_cast<size_t>(side);
    }
    double x, y, z;
    if (!(stream >> resolution_ >> x >> y >> z) || !std::isfinite(resolution_) ||
        resolution_ <= 0.0 || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      return false;
    }
    origin_.Set(x, y, z);
    stream.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
    occupancy_.resize((cells + 7) / 8);
    if (!stream.read(reinterpret_cast<char*>(occupancy_.data()), occupancy_.size())) {
      occupancy_.clear();
      return false;
    }
    return true;
  }

  bool empty() const { return occupancy_.empty(); }

  double cast(const gz::math::Vector3d& world_origin, const gz::math::Vector3d& direction,
              double max_range) const {
    constexpr double kNoHit = std::numeric_limits<double>::infinity();
    if (empty()) return kNoHit;

    const auto origin = world_origin - origin_;
    double entry = 0.0;
    double exit = max_range;
    for (int axis = 0; axis < 3; ++axis) {
      const double upper = dimensions_[axis] * resolution_;
      if (std::abs(direction[axis]) < 1e-12) {
        if (origin[axis] < 0.0 || origin[axis] >= upper) return kNoHit;
        continue;
      }
      const double first = -origin[axis] / direction[axis];
      const double last = (upper - origin[axis]) / direction[axis];
      entry = std::max(entry, std::min(first, last));
      exit = std::min(exit, std::max(first, last));
    }
    if (entry >= exit) return kNoHit;

    // Walk only the cells crossed by the ray, in depth order.
    std::array<int, 3> cell{}, step{};
    std::array<double, 3> next{}, delta{};
    const auto start = origin + direction * (entry + 1e-9);
    for (int axis = 0; axis < 3; ++axis) {
      cell[axis] = std::clamp(static_cast<int>(std::floor(start[axis] / resolution_)),
                              0, dimensions_[axis] - 1);
      if (std::abs(direction[axis]) < 1e-12) {
        next[axis] = kNoHit;
        continue;
      }
      step[axis] = direction[axis] > 0.0 ? 1 : -1;
      const double boundary = (cell[axis] + (step[axis] > 0)) * resolution_;
      next[axis] = (boundary - origin[axis]) / direction[axis];
      delta[axis] = resolution_ / std::abs(direction[axis]);
    }
    double distance = entry;
    while (distance < exit) {
      const size_t index = static_cast<size_t>(cell[0]) + dimensions_[0] *
          (static_cast<size_t>(cell[1]) + static_cast<size_t>(dimensions_[1]) * cell[2]);
      const double boundary = std::min({next[0], next[1], next[2]});
      if (occupancy_[index / 8] & (1u << (index % 8))) {
        return distance > 0.0 ? distance : boundary;
      }
      if (boundary >= exit) return kNoHit;
      distance = boundary;
      for (int axis = 0; axis < 3; ++axis) {
        if (next[axis] > boundary + 1e-10) continue;
        cell[axis] += step[axis];
        if (cell[axis] < 0 || cell[axis] >= dimensions_[axis]) return kNoHit;
        next[axis] += delta[axis];
      }
    }
    return kNoHit;
  }

 private:
  std::array<int, 3> dimensions_{};
  double resolution_ = 0.0;
  gz::math::Vector3d origin_;
  std::vector<std::uint8_t> occupancy_;
};

}  // namespace sim
