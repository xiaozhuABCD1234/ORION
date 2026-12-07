#include <gtest/gtest.h>

#include <algorithm>

#include "point_lio_backend/map_voxel.hpp"
#include "point_lio_backend/wall_alignment.hpp"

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

TEST(WallAlignment, RotatesBothRoomAxesAndRequiresOrthogonalSupport) {
  const double rotation = deg2rad(17.0);
  const Eigen::Rotation2Df orientation(static_cast<float>(rotation));
  PointCloudT cloud;
  for (int i = -25; i <= 25; ++i) {
    const Eigen::Vector2f point = orientation * Eigen::Vector2f(0.12f * i, 3.0f);
    for (int height = 0; height <= 8; ++height) {
      addPoint(cloud, point.x(), point.y(), height * 0.16f - 0.2f);
    }
  }
  EXPECT_FALSE(estimateWallAlignment(cloud));

  for (int i = -25; i <= 25; ++i) {
    const Eigen::Vector2f point = orientation * Eigen::Vector2f(-3.0f, i * 0.12f);
    for (int height = 0; height <= 8; ++height) {
      addPoint(cloud, point.x(), point.y(), height * 0.16f - 0.2f);
    }
  }
  const auto alignment = estimateWallAlignment(cloud);
  ASSERT_TRUE(alignment.has_value());
  EXPECT_NEAR(alignment->yaw_rad, -rotation, deg2rad(0.5));
}

TEST(MapVoxel, PreservesResolutionBeyondPclIndexLimit) {
  auto cloud = std::make_shared<PointCloudT>();
  addPoint(*cloud, 0.01f, 0.01f, 0.01f, 1.0f);
  addPoint(*cloud, 0.07f, 0.05f, 0.06f, 3.0f);
  addPoint(*cloud, 250.0f, -250.0f, 200.0f, 4.0f);
  addPoint(*cloud, -250.0f, 250.0f, -200.0f, 5.0f);
  const auto result = voxelizeMap(cloud, 0.1f);
  ASSERT_EQ(result->size(), 3u);
  const auto centroid = std::find_if(result->begin(), result->end(),
                                     [](const PointT& point) { return std::abs(point.x) < 1.0f; });
  ASSERT_NE(centroid, result->end());
  EXPECT_NEAR(centroid->x, 0.04, 1e-6);
  EXPECT_FLOAT_EQ(centroid->intensity, 2.0f);
}

}  // namespace
}  // namespace point_lio_backend
