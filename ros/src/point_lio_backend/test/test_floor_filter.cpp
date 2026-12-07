#include <gtest/gtest.h>

#include "point_lio_backend/floor_filter.hpp"
#include "point_lio_backend/multiview_floor_filter.hpp"

namespace point_lio_backend {
namespace {

void addPoint(PointCloudT& cloud, float x, float y, float z, float intensity = 1.0f) {
  PointT point;
  point.x = x;
  point.y = y;
  point.z = z;
  point.intensity = intensity;
  cloud.push_back(point);
}

PointCloudPtr makeFloor(float slope = 0.0f) {
  PointCloudPtr cloud(new PointCloudT());
  for (int x = -3; x <= 3; ++x) {
    for (int y = -3; y <= 3; ++y) {
      const float dx = 0.1f * x;
      addPoint(*cloud, 2.5f + dx, 0.5f + 0.1f * y, -0.77f + slope * dx);
    }
  }
  return cloud;
}

TEST(FloorFilter, RemovesOnlyRaysThatPassThroughSupportedFloor) {
  auto cloud = makeFloor();
  cloud->header.frame_id = "body";
  const size_t floor_points = cloud->size();
  addPoint(*cloud, 5.0f, 1.0f, -1.54f, 2.0f);   // 穿过 (2.5, 0.5) 的地板
  addPoint(*cloud, 5.0f, 4.0f, -1.54f, 3.0f);   // 地板模型覆盖范围以外
  addPoint(*cloud, 5.8f, 1.0f, -1.54f, 4.0f);   // 同格内的未观测边缘
  addPoint(*cloud, 2.75f, 0.55f, -0.847f, 5.0f); // 低于平面但在容差内
  addPoint(*cloud, 2.5f, 0.5f, -0.4f, 6.0f);    // 平面以上的障碍物

  FloorFilterParams params;
  params.enabled = true;
  FloorFilter filter(params);
  const auto filtered = filter.filter(cloud, Eigen::Isometry3d::Identity(), 1.0);
  ASSERT_EQ(filtered->size(), floor_points + 4);
  EXPECT_EQ(filtered->header.frame_id, "body");
  EXPECT_EQ(filtered->width, filtered->size());
  for (size_t index = 0; index < 4; ++index) {
    EXPECT_FLOAT_EQ((*filtered)[floor_points + index].intensity, 3.0f + index);
  }
  EXPECT_EQ(cloud->size(), floor_points + 5);
}

TEST(FloorFilter, UsesTheGravityAlignedFrame) {
  auto cloud = makeFloor();
  addPoint(*cloud, 5.0f, 1.0f, -1.54f);
  const Eigen::Matrix3f body_to_level =
      Eigen::AngleAxisf(0.32f, Eigen::Vector3f::UnitY()).toRotationMatrix();
  for (auto& point : *cloud) {
    const Eigen::Vector3f body = body_to_level.transpose() * point.getVector3fMap();
    point.getVector3fMap() = body;
  }
  FloorFilterParams params;
  params.enabled = true;
  FloorFilter filter(params);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = body_to_level.cast<double>();
  EXPECT_EQ(filter.filter(cloud, pose, 1.0)->size(), cloud->size() - 1);
}

TEST(FloorFilter, KeepsPointsWhenGroundIsMissingOrSteep) {
  PointCloudPtr missing(new PointCloudT());
  addPoint(*missing, 5.0f, 1.0f, -1.54f);
  auto ramp = makeFloor(0.32f);
  addPoint(*ramp, 5.0f, 1.0f, -1.54f);
  FloorFilterParams params;
  params.enabled = true;
  FloorFilter filter(params);
  EXPECT_EQ(filter.filter(missing, Eigen::Isometry3d::Identity(), 1.0), missing);
  filter.reset();
  EXPECT_EQ(filter.filter(ramp, Eigen::Isometry3d::Identity(), 1.5), ramp);
}

TEST(FloorFilter, ReusesRecentFloorWithCurrentSupportAndExpiresIt) {
  FloorFilterParams params;
  params.enabled = true;
  FloorFilter filter(params);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  const auto floor = makeFloor();
  filter.filter(floor, pose, 1.0);

  pose.translation().x() = 1.0;
  PointCloudPtr sparse(new PointCloudT());
  addPoint(*sparse, 1.45f, 0.48f, -0.77f);
  addPoint(*sparse, 1.55f, 0.53f, -0.77f);
  addPoint(*sparse, 3.0f, 1.0f, -1.54f);
  EXPECT_EQ(filter.filter(sparse, pose, 1.1)->size(), 2u);
  EXPECT_EQ(filter.filter(sparse, pose, 2.0), sparse);

  filter.reset();
  filter.filter(floor, Eigen::Isometry3d::Identity(), 3.0);
  PointCloudPtr missing(new PointCloudT());
  addPoint(*missing, 3.0f, 1.0f, -1.54f);
  EXPECT_EQ(filter.filter(missing, pose, 3.1), missing);
}

Eigen::Isometry3d scanPose(float x, float y = 0.0f) {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(x, y, 0.77);
  return pose;
}

PointCloudPtr observedFloor(const Eigen::Isometry3d& pose, bool include_mirror_object,
                            bool with_step = false) {
  PointCloudPtr cloud(new PointCloudT());
  for (int x = -20; x <= 20; ++x) {
    for (int y = -12; y <= 12; ++y) {
      const float world_x = 0.05f * x;
      if (with_step && world_x >= 0.15f) continue;
      addPoint(*cloud, world_x - pose.translation().x(), 0.05f * y - pose.translation().y(),
               -0.77f);
    }
  }
  if (include_mirror_object) {
    addPoint(*cloud, 0.55f - pose.translation().x(), -pose.translation().y(), -0.37f, 7.0f);
  }
  return cloud;
}

void observeFromThreeViews(MultiviewFloorFilter& filter, bool reflected_object, bool with_step) {
  double stamp = 1.0;
  for (const float x : {-0.7f, -0.2f, 0.3f}) {
    const auto pose = scanPose(x);
    filter.filter(observedFloor(pose, reflected_object, with_step), pose, stamp++);
  }
}

TEST(MultiviewFloorFilter, UsesEarlierViewsForBothFloorAndMirrorEvidence) {
  FloorFilterParams params;
  params.enabled = true;
  MultiviewFloorFilter filter(params);
  observeFromThreeViews(filter, false, false);

  const auto pose = scanPose(0.9f);
  PointCloudPtr query(new PointCloudT());
  addPoint(*query, -0.35f, 0.0f, -1.17f, 2.0f);  // 地板下，应对到 z=+0.40 m 的实物
  addPoint(*query, -0.35f, 0.0f, -0.37f, 3.0f);  // 同帧观测不能提供镜像证据
  EXPECT_EQ(filter.filter(query, pose, 4.0), query);
  EXPECT_EQ(filter.filter(query, pose, 5.0), query);

  filter.reset();
  observeFromThreeViews(filter, true, false);
  const auto result = filter.filter(query, pose, 4.0);
  ASSERT_EQ(result->size(), 1u);
  EXPECT_FLOAT_EQ(result->front().intensity, 3.0f);

  EXPECT_EQ(filter.filter(query, pose, 185.0), query);
  EXPECT_EQ(filter.filter(query, pose, 2.0), query);
}

TEST(MultiviewFloorFilter, KeepsLowerTreadVisibleThroughAnOpening) {
  FloorFilterParams params;
  params.enabled = true;
  MultiviewFloorFilter filter(params);
  observeFromThreeViews(filter, true, true);

  const auto pose = scanPose(-0.3f);
  PointCloudPtr query(new PointCloudT());
  // 射线在 x > 0.15 m 后穿过上一级高度，那里没有上一级踏面。
  addPoint(*query, 0.85f, 0.0f, -1.17f);
  EXPECT_EQ(filter.filter(query, pose, 4.0), query);
}

}  // namespace
}  // namespace point_lio_backend
