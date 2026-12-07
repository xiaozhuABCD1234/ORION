#include "point_lio_backend/loop_detector.hpp"

#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <small_gicp/registration/registration_helper.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>

namespace point_lio_backend {

namespace {

constexpr double kTwoPi = 2.0 * M_PI;

double wrapAngle(double angle) {
  while (angle > M_PI) {
    angle -= kTwoPi;
  }
  while (angle < -M_PI) {
    angle += kTwoPi;
  }
  return angle;
}

double yawOf(const Eigen::Matrix3d& rotation) {
  return std::atan2(rotation(1, 0), rotation(0, 0));
}

bool validCloud(const PointCloudT::Ptr& cloud) {
  return cloud && !cloud->points.empty();
}

Eigen::VectorXd effectiveRingKey(const ScanContext& scan_context, const Keyframe& keyframe,
                                 int expected_size) {
  if (keyframe.ring_key.size() == expected_size) {
    return keyframe.ring_key;
  }
  if (keyframe.descriptor.rows() > 0) {
    return scan_context.ringKey(keyframe.descriptor);
  }
  if (validCloud(keyframe.cloud)) {
    return scan_context.ringKey(scan_context.describe(*keyframe.cloud));
  }
  return Eigen::VectorXd();
}

// 回环匹配专用降采样（GICP 耗时≈点数×候选数×迭代数），不影响 keyframe.cloud
PointCloudT::Ptr downsampleForMatching(const PointCloudT::ConstPtr& cloud,
                                       const IcpParams& params) {
  if (!cloud || cloud->empty()) {
    return PointCloudT::Ptr(new PointCloudT());
  }
  PointCloudT::Ptr filtered(new PointCloudT());
  if (params.match_voxel > 0.0) {
    const float leaf = static_cast<float>(params.match_voxel);
    pcl::VoxelGrid<PointT> voxel;
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.setInputCloud(cloud);
    voxel.filter(*filtered);
  } else {
    *filtered = *cloud;
  }
  // 极端情况下体素没压下来（子图特别大），再按步长截断。
  const int max_points = std::max(1, params.max_match_points);
  if (static_cast<int>(filtered->size()) > max_points) {
    PointCloudT::Ptr thinned(new PointCloudT());
    thinned->reserve(static_cast<size_t>(max_points));
    const double stride =
        static_cast<double>(filtered->size()) / static_cast<double>(max_points);
    for (double idx = 0.0; idx < static_cast<double>(filtered->size()); idx += stride) {
      thinned->push_back(filtered->points[static_cast<size_t>(idx)]);
    }
    thinned->width = static_cast<uint32_t>(thinned->size());
    thinned->height = 1;
    return thinned;
  }
  filtered->width = static_cast<uint32_t>(filtered->size());
  filtered->height = 1;
  return filtered;
}

std::vector<Eigen::Vector4f> toSmallGicpPoints(const PointCloudT::ConstPtr& cloud) {
  std::vector<Eigen::Vector4f> points;
  if (!cloud) {
    return points;
  }
  points.reserve(cloud->size());
  for (const auto& point : cloud->points) {
    points.emplace_back(point.x, point.y, point.z, 1.0f);
  }
  return points;
}

// 单线程让对应关系和残差计算可复现。
small_gicp::RegistrationSetting makeGicpSetting(double correspondence, int max_iterations) {
  small_gicp::RegistrationSetting setting;
  setting.type = small_gicp::RegistrationSetting::GICP;
  setting.max_correspondence_distance = std::max(1e-3, correspondence);
  setting.max_iterations = std::max(1, max_iterations);
  setting.num_threads = 1;
  return setting;
}

struct MatchQuality {
  double fitness = std::numeric_limits<double>::max();
  double inlier_ratio = 0.0;
};

// 一次最近邻查询计算两项指标：无裁剪的均方距离，以及对应距离内的源点占比。
MatchQuality scoreMatch(const PointCloudT& source, const Eigen::Isometry3d& pose,
                        const pcl::KdTreeFLANN<PointT>& target_tree,
                        double max_correspondence) {
  const Eigen::Matrix3f rotation = pose.linear().cast<float>();
  const Eigen::Vector3f translation = pose.translation().cast<float>();
  const double max_sq = max_correspondence * max_correspondence;
  PointT query;
  std::vector<int> nn_index(1);
  std::vector<float> nn_distance(1);
  double sum_sq = 0.0;
  size_t searched = 0;
  size_t inliers = 0;
  for (const auto& point : source.points) {
    query.getVector3fMap() = rotation * point.getVector3fMap() + translation;
    if (target_tree.nearestKSearch(query, 1, nn_index, nn_distance) != 1) {
      continue;
    }
    const double distance_sq = nn_distance[0];
    sum_sq += distance_sq;
    ++searched;
    if (distance_sq <= max_sq) ++inliers;
  }
  if (searched == 0) return {};
  return {sum_sq / static_cast<double>(searched),
          static_cast<double>(inliers) / static_cast<double>(source.size())};
}

Eigen::MatrixXd effectiveDescriptor(const ScanContext& scan_context, const Keyframe& keyframe) {
  if (keyframe.descriptor.rows() > 0) {
    return keyframe.descriptor;
  }
  if (validCloud(keyframe.cloud)) {
    return scan_context.describe(*keyframe.cloud);
  }
  return Eigen::MatrixXd();
}

}  // namespace

LoopDetector::LoopDetector(const ScanContextParams& sc_params, const IcpParams& icp_params)
    : scan_context_(sc_params), sc_params_(sc_params), icp_params_(icp_params) {}

std::optional<LoopConstraint> LoopDetector::detect(
    const Keyframe& current, const std::vector<Keyframe>& history) const {
  if (!validCloud(current.cloud)) {
    return std::nullopt;
  }

  const Eigen::VectorXd current_ring_key =
      effectiveRingKey(scan_context_, current, sc_params_.rings);
  if (current_ring_key.size() == 0) {
    return std::nullopt;
  }
  const Eigen::MatrixXd current_descriptor = effectiveDescriptor(scan_context_, current);
  if (current_descriptor.rows() == 0) {
    return std::nullopt;
  }

  struct Candidate {
    size_t history_index = 0;
    double ring_key_distance = std::numeric_limits<double>::max();
    double sc_distance = std::numeric_limits<double>::max();
  };
  std::vector<Candidate> candidates;
  candidates.reserve(history.size());
  std::vector<double> travel_to_current;
  if (sc_params_.min_travel_m > 0.0) {
    travel_to_current.resize(history.size());
    double distance = 0.0;
    Eigen::Vector3d next = current.pose_opt.translation();
    for (size_t i = history.size(); i > 0; --i) {
      const Eigen::Vector3d position = history[i - 1].pose_opt.translation();
      distance += (next - position).norm();
      travel_to_current[i - 1] = distance;
      next = position;
    }
  }

  for (size_t i = 0; i < history.size(); ++i) {
    const Keyframe& keyframe = history[i];
    if (!validCloud(keyframe.cloud)) {
      continue;
    }

    // 索引差 / 时间差过滤，避免与相邻帧或刚看过的帧配对。
    if (current.id >= 0 && keyframe.id >= 0) {
      if (std::abs(current.id - keyframe.id) < std::max(0, sc_params_.min_index_gap)) {
        continue;
      }
    }
    if (std::abs(current.stamp - keyframe.stamp) < sc_params_.min_time_gap_sec) {
      continue;
    }
    // 累计行程过滤：静止时 SC 会不停匹配到早期关键帧，产生位移恒等的假回环。
    if (!travel_to_current.empty() && travel_to_current[i] < sc_params_.min_travel_m) {
      continue;
    }

    const Eigen::VectorXd history_ring_key =
        effectiveRingKey(scan_context_, keyframe, sc_params_.rings);
    const double ring_distance =
        scan_context_.ringKeyDistance(current_ring_key, history_ring_key);
    if (ring_distance > sc_params_.ring_key_threshold) {
      continue;
    }
    candidates.push_back(Candidate{i, ring_distance});
  }

  const int top_candidates = std::max(1, sc_params_.top_candidates);
  if (static_cast<int>(candidates.size()) > top_candidates) {
    std::partial_sort(candidates.begin(), candidates.begin() + top_candidates, candidates.end(),
                      [](const Candidate& lhs, const Candidate& rhs) {
                        return lhs.ring_key_distance < rhs.ring_key_distance;
                      });
    candidates.resize(static_cast<size_t>(top_candidates));
  } else {
    std::sort(candidates.begin(), candidates.end(),
              [](const Candidate& lhs, const Candidate& rhs) {
                return lhs.ring_key_distance < rhs.ring_key_distance;
              });
  }

  // 让 SC 距离最小的候选优先跑 GICP。
  struct Verified {
    size_t history_index = 0;
    double sc_distance = std::numeric_limits<double>::max();
    int shift = 0;
  };
  std::vector<Verified> verified;
  verified.reserve(candidates.size());
  for (const Candidate& candidate : candidates) {
    const Eigen::MatrixXd history_descriptor =
        effectiveDescriptor(scan_context_, history[candidate.history_index]);
    if (history_descriptor.rows() == 0) {
      continue;
    }
    int best_shift = 0;
    const double sc_distance =
        scan_context_.distance(current_descriptor, history_descriptor, &best_shift);
    if (sc_distance > sc_params_.sc_distance_threshold) {
      continue;
    }
    verified.push_back(Verified{candidate.history_index, sc_distance, best_shift});
  }
  std::sort(verified.begin(), verified.end(),
            [](const Verified& lhs, const Verified& rhs) {
              return lhs.sc_distance < rhs.sc_distance;
            });

  std::optional<LoopConstraint> best;
  double best_fitness = std::numeric_limits<double>::max();
  if (verified.empty()) {
    return best;
  }

  // 匹配用点云只降采样一次（当前帧），历史帧按需降采样。
  const PointCloudT::Ptr current_match = downsampleForMatching(current.cloud, icp_params_);
  if (!current_match || current_match->size() < 10) {
    return best;
  }
  const auto detect_start = std::chrono::steady_clock::now();
  const double budget_ms = icp_params_.time_budget_ms;
  const double resolution = std::max(1e-3, icp_params_.match_voxel);
  // 沿用 small_gicp 的体素化和协方差参数，源点云的预处理跨候选共享。
  const auto source = small_gicp::preprocess_points(toSmallGicpPoints(current_match), resolution, 10, 1);

  for (const Verified& candidate : verified) {
    if (budget_ms > 0.0) {
      const double elapsed_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - detect_start).count();
      if (elapsed_ms > budget_ms) {
        break;
      }
    }
    const Keyframe& keyframe = history[candidate.history_index];
    const int best_shift = candidate.shift;

    // 初值：前端位姿推出的相对位姿 history^-1 * current。
    Eigen::Isometry3d initial = keyframe.pose_opt.inverse() * current.pose_opt;
    const int sectors = static_cast<int>(current_descriptor.cols());
    if (sectors > 0) {
      // a.col(j) 对齐 b.col(j+shift)，对应相对航向 shift * 360/sectors。
      const double sc_yaw =
          wrapAngle(static_cast<double>(best_shift) * kTwoPi / static_cast<double>(sectors));
      const double yaw_correction = wrapAngle(sc_yaw - yawOf(initial.linear()));
      const Eigen::Matrix3d z_rotation =
          Eigen::AngleAxisd(yaw_correction, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      initial.linear() = z_rotation * initial.linear();
    }

    const PointCloudT::Ptr target_match =
        downsampleForMatching(keyframe.cloud, icp_params_);
    if (!target_match || target_match->size() < 10) {
      continue;
    }

    const auto [target, search] =
        small_gicp::preprocess_points(toSmallGicpPoints(target_match), resolution, 10, 1);

    // 两级 GICP：先用较大的对应距离粗配准吸收累积漂移，再精细配准。
    const double fine_correspondence = icp_params_.max_correspondence;
    const double coarse_correspondence =
        std::max(icp_params_.coarse_correspondence, fine_correspondence);
    Eigen::Isometry3d fine_initial = initial;

    if (coarse_correspondence > fine_correspondence) {
      const small_gicp::RegistrationResult coarse =
          small_gicp::align(*target, *source.first, *search, initial,
                            makeGicpSetting(coarse_correspondence, icp_params_.coarse_iterations));
      // 粗配准只提供初值，达到迭代上限时也可继续精配准。
      if (coarse.num_inliers == 0 || !coarse.T_target_source.matrix().allFinite()) {
        continue;
      }
      fine_initial = coarse.T_target_source;
    }

    const small_gicp::RegistrationResult fine =
        small_gicp::align(*target, *source.first, *search, fine_initial,
                          makeGicpSetting(fine_correspondence, icp_params_.max_iterations));
    if (!fine.converged || fine.num_inliers == 0 ||
        !fine.T_target_source.matrix().allFinite()) {
      continue;
    }
    Eigen::Isometry3d final = fine.T_target_source;

    // 在重力对齐的 odom 系限制 GICP 的旋转修正，保留两个 body 之间的真实俯仰差。
    const Eigen::Matrix3d from_rotation = keyframe.pose_raw.linear();
    const Eigen::Matrix3d to_rotation = current.pose_raw.linear();
    const Eigen::Matrix3d rotation_correction =
        from_rotation * final.linear() * to_rotation.transpose();
    const double raw_tilt_deg = std::atan2(rotation_correction.col(2).head<2>().norm(),
                                           rotation_correction(2, 2)) * 180.0 / M_PI;
    if (icp_params_.lock_roll_pitch) {
      const Eigen::AngleAxisd yaw(yawOf(rotation_correction), Eigen::Vector3d::UnitZ());
      final.linear() = from_rotation.transpose() * yaw.toRotationMatrix() * to_rotation;
    }

    // 门限和排序都使用实际送给位姿图的配准变换。
    pcl::KdTreeFLANN<PointT> target_tree;
    target_tree.setInputCloud(target_match);
    const auto [fitness, inlier_ratio] = scoreMatch(*current_match, final, target_tree,
                                                   fine_correspondence);

    const bool weak_candidate =
        fitness > icp_params_.max_fitness && fitness <= icp_params_.max_fitness_weak;
    if (!std::isfinite(fitness) || (fitness > icp_params_.max_fitness && !weak_candidate)) {
      continue;
    }

    const double inlier_gate =
        weak_candidate ? std::max(icp_params_.min_inlier_ratio, icp_params_.min_inlier_ratio_weak)
                       : icp_params_.min_inlier_ratio;
    if (inlier_ratio < inlier_gate) {
      continue;
    }

    // 相对初值的修正量门限，防止 GICP 把错误候选硬拉到局部极小。
    const Eigen::Isometry3d correction = final * initial.inverse();
    const double correction_trans = correction.translation().norm();
    const double correction_rot_deg =
        Eigen::AngleAxisd(correction.linear()).angle() * 180.0 / M_PI;
    if (correction_trans > icp_params_.max_correction_trans ||
        correction_rot_deg > icp_params_.max_correction_rot_deg) {
      continue;
    }

    // 使用同一个排序分数比较候选，优先保留强回环。
    const double ranked = weak_candidate ? fitness + 10.0 : fitness;
    if (ranked < best_fitness) {
      best_fitness = ranked;
      LoopConstraint constraint;
      constraint.from = keyframe.id;
      constraint.to = current.id;
      constraint.T_from_to = final;
      constraint.fitness = fitness;
      constraint.inlier_ratio = inlier_ratio;
      constraint.raw_tilt_deg = raw_tilt_deg;
      constraint.weak = weak_candidate;
      constraint.active = true;
      best = constraint;
      // 候选按 SC 距离升序，首个通过校验的通常即正确回环
      if (icp_params_.stop_at_first) {
        return best;
      }
    }
  }

  return best;
}

}  // namespace point_lio_backend
