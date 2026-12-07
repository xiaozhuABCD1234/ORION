#include <gtest/gtest.h>

#include <Eigen/Core>

#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "ground_segmentation/segmenter.hpp"

namespace {

using ground_segmentation::GroundSegmenter;
using ground_segmentation::LineFitGroundSegmenter;
using ground_segmentation::LineFitParams;
using ground_segmentation::PatchworkGroundSegmenter;
using ground_segmentation::PatchworkParams;
using ground_segmentation::PointCloudT;
using ground_segmentation::PointT;
using ground_segmentation::PolarGroundSegmenter;
using ground_segmentation::PolarParams;
using ground_segmentation::SegmentationResult;

const std::vector<std::string> kAlgorithms = {"polar", "linefit", "patchwork"};

std::unique_ptr<GroundSegmenter> makeSegmenter(const std::string& name) {
  if (name == "polar") return std::make_unique<PolarGroundSegmenter>(PolarParams{});
  if (name == "linefit") return std::make_unique<LineFitGroundSegmenter>(LineFitParams{});
  return std::make_unique<PatchworkGroundSegmenter>(PatchworkParams{});
}

void addPoint(PointCloudT* cloud, float x, float y, float z, int intensity = 0) {
  PointT point;
  point.x = x;
  point.y = y;
  point.z = z;
  point.intensity = static_cast<float>(intensity);
  cloud->push_back(point);
}

void finalize(PointCloudT* cloud) {
  cloud->width = static_cast<uint32_t>(cloud->size());
  cloud->height = 1;
  cloud->is_dense = false;
}

// 平坦地面(z=0, x∈[1,10], y∈[-5,5], 0.1m 栅格)+ 立方障碍(x∈[3,4],
// y∈[-0.5,0.5], z∈[0.5,1.5])。
PointCloudT makeFlatSceneWithCube(size_t* ground_count, size_t* obstacle_count) {
  PointCloudT cloud;
  size_t ground = 0;
  for (double x = 1.0; x <= 10.0 + 1e-9; x += 0.1) {
    for (double y = -5.0; y <= 5.0 + 1e-9; y += 0.1) {
      addPoint(&cloud, static_cast<float>(x), static_cast<float>(y), 0.0f);
      ++ground;
    }
  }
  size_t obstacle = 0;
  for (double x = 3.0; x <= 4.0 + 1e-9; x += 0.1) {
    for (double y = -0.5; y <= 0.5 + 1e-9; y += 0.1) {
      for (double z = 0.5; z <= 1.5 + 1e-9; z += 0.1) {
        addPoint(&cloud, static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
        ++obstacle;
      }
    }
  }
  finalize(&cloud);
  if (ground_count != nullptr) *ground_count = ground;
  if (obstacle_count != nullptr) *obstacle_count = obstacle;
  return cloud;
}

// 5° 坡面:z = x * tan(5°),所有点都有地面语义。
PointCloudT makeSlopeScene(size_t* point_count) {
  const double slope = std::tan(5.0 * M_PI / 180.0);
  PointCloudT cloud;
  for (double x = 2.0; x <= 10.0 + 1e-9; x += 0.1) {
    for (double y = -4.0; y <= 4.0 + 1e-9; y += 0.1) {
      addPoint(&cloud, static_cast<float>(x), static_cast<float>(y),
               static_cast<float>(x * slope));
    }
  }
  finalize(&cloud);
  if (point_count != nullptr) *point_count = cloud.size();
  return cloud;
}

PointCloudT makeAllZeroCloud() {
  PointCloudT cloud;
  for (int i = 0; i < 100; ++i) addPoint(&cloud, 0.0f, 0.0f, 0.0f, i);
  finalize(&cloud);
  return cloud;
}

PointCloudT makeNanCloud() {
  PointCloudT cloud;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (int i = 0; i < 50; ++i) {
    addPoint(&cloud, nan, 2.0f, 0.0f);
    addPoint(&cloud, 2.0f + 0.1f * static_cast<float>(i), nan, 0.0f);
    addPoint(&cloud, 3.0f, 2.0f, nan);
  }
  // 再混入少量合法地面点,保证 finite_points 非零。
  for (int i = 0; i < 20; ++i) {
    addPoint(&cloud, 1.0f + 0.1f * static_cast<float>(i), 0.0f, 0.0f);
  }
  finalize(&cloud);
  return cloud;
}

size_t countGroundAtZ(const SegmentationResult& result, double z, double tolerance = 1e-4) {
  size_t count = 0;
  for (const PointT& point : result.ground->points) {
    if (std::abs(static_cast<double>(point.z) - z) <= tolerance) ++count;
  }
  return count;
}

size_t countNongroundAboveZ(const SegmentationResult& result, double z) {
  size_t count = 0;
  for (const PointT& point : result.nonground->points) {
    if (static_cast<double>(point.z) > z) ++count;
  }
  return count;
}

}  // namespace

TEST(GroundSegmentationTest, flatGroundWithCubeSeparatesClasses) {
  size_t ground_count = 0;
  size_t obstacle_count = 0;
  const PointCloudT cloud = makeFlatSceneWithCube(&ground_count, &obstacle_count);
  ASSERT_GT(ground_count, 0u);
  ASSERT_GT(obstacle_count, 0u);

  for (const std::string& name : kAlgorithms) {
    SCOPED_TRACE(name);
    std::unique_ptr<GroundSegmenter> segmenter = makeSegmenter(name);
    const SegmentationResult result = segmenter->segment(cloud, Eigen::Matrix3d::Identity());
    ASSERT_GT(result.finite_points, 0u);

    const size_t ground_hits = countGroundAtZ(result, 0.0);
    const size_t obstacle_hits = countNongroundAboveZ(result, 0.4);
    EXPECT_GE(static_cast<double>(ground_hits) / static_cast<double>(ground_count), 0.75)
        << name << " 地面点判 ground 比例过低";
    EXPECT_GE(static_cast<double>(obstacle_hits) / static_cast<double>(obstacle_count), 0.75)
        << name << " 障碍点判 nonground 比例过低";

    // 障碍物上的点不应大量落入 ground。
    size_t obstacle_as_ground = 0;
    for (const PointT& point : result.ground->points) {
      if (point.z > 0.2f) ++obstacle_as_ground;
    }
    EXPECT_LE(static_cast<double>(obstacle_as_ground) / static_cast<double>(obstacle_count), 0.25)
        << name << " 过多障碍点被误判为 ground";
  }
}

TEST(GroundSegmentationTest, fiveDegreeSlopeStaysMostlyGround) {
  size_t point_count = 0;
  const PointCloudT cloud = makeSlopeScene(&point_count);
  ASSERT_GT(point_count, 0u);

  for (const std::string& name : kAlgorithms) {
    SCOPED_TRACE(name);
    std::unique_ptr<GroundSegmenter> segmenter = makeSegmenter(name);
    const SegmentationResult result = segmenter->segment(cloud, Eigen::Matrix3d::Identity());
    ASSERT_GT(result.finite_points, 0u);
    const size_t ground = result.ground->size();
    EXPECT_GE(static_cast<double>(ground) / static_cast<double>(result.finite_points), 0.6)
        << name << " 5° 坡面地面点比例过低";
  }
}

TEST(GroundSegmentationTest, degenerateCloudsAreSafe) {
  const PointCloudT empty;
  const PointCloudT zeros = makeAllZeroCloud();
  const PointCloudT nan_cloud = makeNanCloud();
  for (const std::string& name : kAlgorithms) {
    SCOPED_TRACE(name);
    std::unique_ptr<GroundSegmenter> segmenter = makeSegmenter(name);

    const SegmentationResult empty_result = segmenter->segment(empty, Eigen::Matrix3d::Identity());
    EXPECT_EQ(empty_result.finite_points, 0u);
    EXPECT_TRUE(empty_result.ground->empty());
    EXPECT_TRUE(empty_result.nonground->empty());

    // 全零云:全部半径 0 < min_range,应被忽略且不崩。
    const SegmentationResult zero_result = segmenter->segment(zeros, Eigen::Matrix3d::Identity());
    EXPECT_LE(zero_result.ground->size() + zero_result.nonground->size(), zeros.size());

    // NaN 点被 isfinite 过滤,合法点仍参与分类,输出尺寸不得超过输入。
    const SegmentationResult nan_result = segmenter->segment(nan_cloud, Eigen::Matrix3d::Identity());
    EXPECT_LE(nan_result.ground->size() + nan_result.nonground->size(), nan_cloud.size());
    EXPECT_GT(nan_result.finite_points, 0u);
  }
}

TEST(GroundSegmentationTest, allAlgorithmsSmokeWithRatioBounds) {
  size_t ground_count = 0;
  size_t obstacle_count = 0;
  const PointCloudT cloud = makeFlatSceneWithCube(&ground_count, &obstacle_count);

  for (const std::string& name : kAlgorithms) {
    SCOPED_TRACE(name);
    std::unique_ptr<GroundSegmenter> segmenter = makeSegmenter(name);
    const SegmentationResult result = segmenter->segment(cloud, Eigen::Matrix3d::Identity());
    ASSERT_EQ(result.finite_points, cloud.size()) << "本场景所有点都应在 min/max range 内";

    const size_t ground_hits = countGroundAtZ(result, 0.0);
    const size_t obstacle_hits = countNongroundAboveZ(result, 0.4);
    EXPECT_GE(static_cast<double>(ground_hits) / static_cast<double>(ground_count), 0.8);
    EXPECT_GE(static_cast<double>(obstacle_hits) / static_cast<double>(obstacle_count), 0.8);
    EXPECT_LE(result.ground->size() + result.nonground->size(), cloud.size());
  }
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
