#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

#include "point_lio_backend/loop_detector.hpp"
#include "point_lio_backend/scan_context.hpp"

namespace {

using point_lio_backend::IcpParams;
using point_lio_backend::Keyframe;
using point_lio_backend::LoopDetector;
using point_lio_backend::PointCloudT;
using point_lio_backend::PointT;
using point_lio_backend::ScanContext;
using point_lio_backend::ScanContextParams;

constexpr double kPi = M_PI;

// 4 m 见方的房间：壁面 + 地面，和 test_scan_context.cpp 里的场景一致。
PointCloudT makeRoom(int points_per_wall = 2000, int floor_points = 2000) {
  PointCloudT cloud;
  cloud.reserve(static_cast<size_t>(4 * points_per_wall + floor_points));
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> u(-4.0, 4.0);
  std::uniform_real_distribution<double> h(-1.0, 1.0);
  std::uniform_real_distribution<double> f(-4.0, 4.0);

  for (int i = 0; i < points_per_wall; ++i) {
    PointT p;
    p.x = 4.0f; p.y = static_cast<float>(u(rng)); p.z = static_cast<float>(h(rng));
    cloud.push_back(p);
    p.x = -4.0f;
    cloud.push_back(p);
    p.x = static_cast<float>(u(rng)); p.y = 4.0f; p.z = static_cast<float>(h(rng));
    cloud.push_back(p);
    p.y = -4.0f;
    cloud.push_back(p);
  }
  for (int i = 0; i < floor_points; ++i) {
    PointT p;
    p.x = static_cast<float>(f(rng));
    p.y = static_cast<float>(f(rng));
    p.z = -1.0f;
    cloud.push_back(p);
  }
  return cloud;
}

PointCloudT rotateZ(const PointCloudT& cloud, double degrees) {
  const double rad = degrees * kPi / 180.0;
  const double c = std::cos(rad);
  const double s = std::sin(rad);
  PointCloudT out;
  out.reserve(cloud.size());
  for (const auto& p : cloud.points) {
    PointT q;
    q.x = static_cast<float>(c * p.x - s * p.y);
    q.y = static_cast<float>(s * p.x + c * p.y);
    q.z = p.z;
    q.intensity = p.intensity;
    out.push_back(q);
  }
  return out;
}

// 逐点均匀噪声，用来人为放大 GICP 残差（amplitude 单位 m）。
PointCloudT addNoise(const PointCloudT& cloud, double amplitude, unsigned seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> noise(-amplitude, amplitude);
  PointCloudT out;
  out.reserve(cloud.size());
  for (const auto& p : cloud.points) {
    PointT q = p;
    q.x = static_cast<float>(p.x + noise(rng));
    q.y = static_cast<float>(p.y + noise(rng));
    q.z = static_cast<float>(p.z + noise(rng));
    out.push_back(q);
  }
  return out;
}

ScanContextParams defaultParams() {
  ScanContextParams params;
  params.rings = 20;
  params.sectors = 60;
  params.max_radius = 40.0;
  return params;
}

Eigen::Isometry3d yawPose(double degrees) {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() =
      Eigen::AngleAxisd(degrees * kPi / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return pose;
}

Keyframe makeKeyframe(int id, double stamp, const PointCloudT& cloud,
                      const Eigen::Isometry3d& pose, const ScanContext& sc) {
  Keyframe keyframe;
  keyframe.id = id;
  keyframe.stamp = stamp;
  keyframe.pose_opt = pose;
  keyframe.cloud = PointCloudT::Ptr(new PointCloudT(cloud));
  keyframe.descriptor = sc.describe(cloud);
  keyframe.ring_key = sc.ringKey(keyframe.descriptor);
  return keyframe;
}

}  // namespace

// 回归：后到的弱回环残差更低时，应能替换先到的候选。
TEST(LoopDetector, BetterWeakCandidateReplacesEarlierWeakCandidate) {
  ScanContextParams sc_params = defaultParams();
  sc_params.min_travel_m = 0.0;  // 本用例只验证排序：历史帧行程为 0，关掉行程门限。
  IcpParams icp_params;
  icp_params.stop_at_first = false;  // 必须检查完所有候选才能比较排序
  icp_params.max_fitness = 0.0;      // 所有残差 > 0 的候选都落到 weak 档
  icp_params.max_fitness_weak = 1.0;
  icp_params.min_inlier_ratio = 0.0;
  icp_params.min_inlier_ratio_weak = 0.0;
  icp_params.max_correction_trans = 100.0;
  icp_params.max_correction_rot_deg = 180.0;
  icp_params.time_budget_ms = 0.0;
  icp_params.lock_roll_pitch = false;
  // 给两个候选足够的迭代次数，使排序与收敛无关。
  icp_params.coarse_iterations = 100;
  icp_params.max_iterations = 100;

  ScanContext sc(sc_params);
  const PointCloudT room = makeRoom();

  const Keyframe current = makeKeyframe(25, 30.0, room, Eigen::Isometry3d::Identity(), sc);

  // A：SC 距离 0（descriptor 复用 current 的），最先进入 GICP；点云噪声大、残差大。
  Keyframe worse = makeKeyframe(0, 0.0, addNoise(room, 0.3, 1), Eigen::Isometry3d::Identity(), sc);
  worse.descriptor = current.descriptor;
  worse.ring_key = current.ring_key;

  // B：真实回环（同一房间旋转 37°），SC 距离略大、后进入 GICP，但残差小得多。
  Keyframe better =
      makeKeyframe(1, 1.0, addNoise(rotateZ(room, 37.0), 0.005, 2), yawPose(-37.0), sc);

  // 固定"先 A 后 B"的候选顺序，并用 SC 门限确认两帧都会进入 GICP。
  int shift_a = 0;
  int shift_b = 0;
  const double sc_a = sc.distance(current.descriptor, worse.descriptor, &shift_a);
  const double sc_b = sc.distance(current.descriptor, better.descriptor, &shift_b);
  ASSERT_LT(sc_a, sc_b) << "用例前提：A 的 SC 距离必须更小（先进入 GICP）";
  ASSERT_LT(sc_a, sc_params.sc_distance_threshold);
  ASSERT_LT(sc_b, sc_params.sc_distance_threshold);

  LoopDetector detector(sc_params, icp_params);
  const std::vector<Keyframe> history{worse, better};
  const auto result = detector.detect(current, history);

  ASSERT_TRUE(result.has_value());
  EXPECT_TRUE(result->weak);
  EXPECT_EQ(result->from, better.id);
  EXPECT_LT(result->fitness, 0.02);
  EXPECT_EQ(result->to, current.id);
}
