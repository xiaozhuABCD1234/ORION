#include <gtest/gtest.h>

#include <Eigen/Core>

#include <cmath>
#include <utility>
#include <vector>

#include "costmap_core/costmap.hpp"

namespace {

using costmap_2d::CostmapParams;
using costmap_2d::CostmapSnapshot;
using costmap_2d::PointCloudT;
using costmap_2d::RollingCostmap;

CostmapParams makeParams() {
  CostmapParams params;
  params.resolution = 0.1;
  params.width = 10.0;
  params.height = 10.0;
  params.recenter_distance = 0.6;
  params.max_range = 8.0;
  params.blind_hold_sec = 1.0;
  params.raycast_dedupe_deg = 0.0;
  params.min_component_cells = 1;
  // 绝大多数用例直接给绝对高度带;地面相对高度带单独测。
  params.ground_relative = false;
  return params;
}

bool cellAt(const CostmapSnapshot& snapshot, double x, double y, int8_t* value) {
  const int cx = static_cast<int>(std::floor((x - snapshot.origin_x) / snapshot.resolution));
  const int cy = static_cast<int>(std::floor((y - snapshot.origin_y) / snapshot.resolution));
  if (cx < 0 || cy < 0 || cx >= snapshot.width || cy >= snapshot.height) return false;
  *value = snapshot.cells[static_cast<size_t>(cy) * static_cast<size_t>(snapshot.width) +
                          static_cast<size_t>(cx)];
  return true;
}

PointCloudT makeGround(double z) {
  PointCloudT cloud;
  for (int i = -12; i <= 12; ++i) {
    for (int j = -12; j <= 12; ++j) {
      pcl::PointXYZI point;
      point.x = static_cast<float>(0.2 * i);
      point.y = static_cast<float>(0.2 * j);
      point.z = static_cast<float>(z);
      point.intensity = 1.0f;
      cloud.push_back(point);
    }
  }
  return cloud;
}

PointCloudT makePlane(double a, double gx, double gy, double half_extent = 4.0) {
  PointCloudT cloud;
  const int steps = static_cast<int>(std::lround(half_extent / 0.2));
  for (int i = -steps; i <= steps; ++i) {
    for (int j = -steps; j <= steps; ++j) {
      const double x = 0.2 * i;
      const double y = 0.2 * j;
      pcl::PointXYZI point;
      point.x = static_cast<float>(x);
      point.y = static_cast<float>(y);
      point.z = static_cast<float>(a + gx * x + gy * y);
      point.intensity = 1.0f;
      cloud.push_back(point);
    }
  }
  return cloud;
}

PointCloudT makeWall(double x, double y_from, double y_to, double z, double step = 0.1) {
  PointCloudT cloud;
  const int steps = static_cast<int>(std::lround((y_to - y_from) / step));
  for (int i = 0; i <= steps; ++i) {
    const double y = y_from + i * step;
    pcl::PointXYZI point;
    point.x = static_cast<float>(x);
    point.y = static_cast<float>(y);
    point.z = static_cast<float>(z);
    point.intensity = 1.0f;
    cloud.push_back(point);
  }
  cloud.width = static_cast<uint32_t>(cloud.size());
  cloud.height = 1;
  return cloud;
}

int countValues(const nav_msgs::msg::OccupancyGrid& message, int from, int to) {
  int count = 0;
  for (const int8_t value : message.data) {
    if (value >= from && value <= to) ++count;
  }
  return count;
}

}

TEST(CostmapTest, obstacleIsMarkedAndRayIsCleared) {
  CostmapParams params = makeParams();
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  PointCloudT ground;
  const PointCloudT wall = makeWall(3.0, -1.0, 1.0, 0.5);
  const Eigen::Isometry3d sensor = Eigen::Isometry3d::Identity();
  costmap.update(ground, wall, sensor, 0.0);

  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);

  int8_t wall_value = -1;
  int8_t ahead_value = -1;
  ASSERT_TRUE(cellAt(snapshot, 3.05, 0.0, &wall_value));
  ASSERT_TRUE(cellAt(snapshot, 1.5, 0.0, &ahead_value));
  EXPECT_GT(wall_value, 50);
  EXPECT_EQ(ahead_value, 47) << "同一帧的多条射线只提供一次空闲证据";

  for (int frame = 0; frame < 6; ++frame) {
    costmap.update(ground, wall, sensor, 0.1 * (frame + 1));
  }
  costmap.takeSnapshot(&snapshot);
  ASSERT_TRUE(cellAt(snapshot, 1.5, 0.0, &ahead_value));
  EXPECT_EQ(ahead_value, 30);
}

TEST(CostmapTest, floorPointsMisclassifiedAsNonGroundStayFree) {
  // 地图系带 ~1° 倾斜(以及坡道)时,地面点在绝对 z 上能高出 10 cm 以上。
  // 旧实现用单一 ground_z + 绝对高度带,会把这类点当障碍;现在按“离地高度”判断。
  CostmapParams params = makeParams();
  params.ground_relative = true;
  params.ground_radius = 5.0;
  params.ground_max_step = 1.0;
  params.ground_smoothing = 1.0;
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  // 墙前的地面点:没有遮挡,in-band 点投出的射线本来就会把墙格清掉,
  // 所以用例只保留墙前方的点,集中验证“地面点不会被当成障碍”。
  const PointCloudT ground = makePlane(0.10, 0.02, -0.015, 2.5);
  PointCloudT nonground;
  for (const auto& point : ground.points) {
    pcl::PointXYZI lifted = point;
    lifted.z += 0.02f;  // 地面分割偶尔把地面点漏成 nonground
    nonground.push_back(lifted);
  }
  const PointCloudT wall = makeWall(3.0, -1.0, 1.0, 0.10 + 0.02 * 3.0 + 0.5);
  for (const auto& point : wall.points) nonground.push_back(point);

  costmap.update(ground, nonground, Eigen::Isometry3d::Identity(), 0.0);
  ASSERT_TRUE(costmap.hasGround());

  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);
  int8_t wall_value = -1;
  ASSERT_TRUE(cellAt(snapshot, 3.05, 0.0, &wall_value));
  EXPECT_GT(wall_value, 50) << "离地 0.5 m 的墙必须标记";
  for (const auto& spot : std::vector<std::pair<double, double>>{{1.5, 1.4}, {-2.5, 2.5}, {2.0, -2.0}}) {
    int8_t floor_value = -1;
    ASSERT_TRUE(cellAt(snapshot, spot.first, spot.second, &floor_value));
    EXPECT_LT(floor_value, 50) << "地面上的点(" << spot.first << "," << spot.second << ")不是障碍";
  }
}

TEST(CostmapTest, obstaclesOutsideHeightBandAreIgnored) {
  CostmapParams params = makeParams();
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  PointCloudT ground;
  const PointCloudT ceiling = makeWall(3.0, -1.0, 1.0, 2.2);
  costmap.update(ground, ceiling, Eigen::Isometry3d::Identity(), 0.0);

  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);
  int8_t value = 0;
  ASSERT_TRUE(cellAt(snapshot, 3.05, 0.0, &value));
  EXPECT_EQ(value, -1) << "高出障碍带的天花板不应进入代价地图";
}

TEST(CostmapTest, rayAboveClearanceDoesNotMarkFree) {
  CostmapParams params = makeParams();
  params.obstacle_min_z = -2.0;
  params.obstacle_max_z = 3.0;
  params.clear_min_z = -0.3;
  params.clear_max_z = 0.4;
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  PointCloudT ground;
  const PointCloudT high = makeWall(4.0, -0.4, 0.4, 2.0);
  costmap.update(ground, high, Eigen::Isometry3d::Identity(), 0.0);

  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);
  int8_t value = 0;
  ASSERT_TRUE(cellAt(snapshot, 2.0, 0.0, &value));
  EXPECT_EQ(value, -1) << "高于机器人净空的射线不应把格子标成空闲";
}

TEST(CostmapTest, blindCellsStayUnknown) {
  CostmapParams params = makeParams();
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  PointCloudT cloud;
  costmap.update(cloud, cloud, Eigen::Isometry3d::Identity(), 0.0);

  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);
  int8_t value = 0;
  ASSERT_TRUE(cellAt(snapshot, 0.0, 0.0, &value));
  EXPECT_EQ(value, -1) << "从未观测的格子必须是未知";
}

TEST(CostmapTest, staleObstacleDecaysAfterHold) {
  CostmapParams params = makeParams();
  params.blind_hold_sec = 0.5;
  params.occupied_decay = 1.0;
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  PointCloudT ground;
  const PointCloudT wall = makeWall(2.0, -0.5, 0.5, 0.5);
  costmap.update(ground, wall, Eigen::Isometry3d::Identity(), 0.0);

  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);
  int8_t value = -1;
  ASSERT_TRUE(cellAt(snapshot, 2.05, 0.0, &value));
  EXPECT_GT(value, 50);

  costmap.decay(0.2);
  costmap.takeSnapshot(&snapshot);
  ASSERT_TRUE(cellAt(snapshot, 2.05, 0.0, &value));
  EXPECT_GT(value, 50) << "保持窗口内不应衰减";

  for (int step = 0; step < 20; ++step) costmap.decay(1.0 + 0.1 * step);
  costmap.takeSnapshot(&snapshot);
  ASSERT_TRUE(cellAt(snapshot, 2.05, 0.0, &value));
  EXPECT_LT(value, 30) << "超过保持窗口后陈旧障碍应被侵蚀";
}

TEST(CostmapTest, recenterKeepsObservedCells) {
  CostmapParams params = makeParams();
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  PointCloudT ground;
  const PointCloudT wall = makeWall(1.5, -0.5, 0.5, 0.5);
  costmap.update(ground, wall, Eigen::Isometry3d::Identity(), 0.0);

  EXPECT_FALSE(costmap.needsRecenter(0.2, 0.0));
  EXPECT_FALSE(costmap.needsRecenter(0.55, 0.0));
  EXPECT_TRUE(costmap.needsRecenter(0.7, 0.0));
  EXPECT_TRUE(costmap.needsRecenter(3.0, 0.0));
  costmap.recenter(1.0, 0.0);

  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);
  int8_t value = -1;
  ASSERT_TRUE(cellAt(snapshot, 1.55, 0.0, &value));
  EXPECT_GT(value, 50) << "滚动窗口平移后已观测的障碍应保留";
}

TEST(CostmapTest, slopeTrackingKeepsObstaclesInsideBand) {
  CostmapParams params = makeParams();
  params.ground_relative = true;
  params.ground_smoothing = 1.0;
  params.ground_radius = 6.0;
  params.ground_max_step = 1.0;
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  // 雷达在 map 系 z=-1.8,地面在 -2.0(即 body 系 -0.2),墙在地面上方 0.5 m。
  Eigen::Isometry3d sensor = Eigen::Isometry3d::Identity();
  sensor.translation().z() = -1.8;
  const PointCloudT slope = makePlane(-0.2, 0.0, 0.0);
  const PointCloudT wall = makeWall(3.0, -1.0, 1.0, 0.3);
  costmap.update(slope, wall, sensor, 0.0);
  EXPECT_NEAR(costmap.groundZ(), -2.0, 0.05);

  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);
  int8_t wall_value = -1;
  int8_t floor_value = -1;
  ASSERT_TRUE(cellAt(snapshot, 3.05, 0.0, &wall_value));
  ASSERT_TRUE(cellAt(snapshot, 1.0, 0.0, &floor_value));
  EXPECT_GT(wall_value, 50);
  EXPECT_LT(floor_value, 50);
}

TEST(CostmapTest, groundLevelCannotJumpInOneFrame) {
  CostmapParams params = makeParams();
  params.ground_relative = true;
  params.ground_smoothing = 1.0;
  params.ground_radius = 6.0;
  params.ground_max_step = 0.25;
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  const PointCloudT ground = makeGround(0.0);
  costmap.update(ground, PointCloudT(), Eigen::Isometry3d::Identity(), 0.0);
  ASSERT_TRUE(costmap.hasGround());
  const double before = costmap.groundZ();

  const PointCloudT high = makeGround(0.5);
  costmap.update(high, PointCloudT(), Eigen::Isometry3d::Identity(), 0.1);
  EXPECT_NEAR(costmap.groundZ() - before, 0.25, 1e-6);
}

TEST(CostmapTest, groundPlaneTracksTilt) {
  CostmapParams params = makeParams();
  params.ground_relative = true;
  params.ground_smoothing = 1.0;
  params.ground_radius = 5.0;
  params.ground_max_step = 1.0;
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  const PointCloudT tilted = makePlane(0.05, 0.03, -0.02);
  costmap.update(tilted, PointCloudT(), Eigen::Isometry3d::Identity(), 0.0);
  EXPECT_NEAR(costmap.groundHeight(0.0, 0.0), 0.05, 0.02);
  EXPECT_NEAR(costmap.groundHeight(2.0, 0.0), 0.05 + 0.06, 0.03);
  EXPECT_NEAR(costmap.groundHeight(0.0, -2.0), 0.05 + 0.04, 0.03);
}

TEST(CostmapTest, throughScanClearsStaleOccupiedCells) {
  // 障碍被移走/是鬼影时,后续扫描射线穿过该格必须能把它清掉;
  // 只在第一次观测时记得很死的格子会永久挡路。
  CostmapParams params = makeParams();
  params.max_log_odds = 3.5;
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  PointCloudT ground;
  const PointCloudT wall = makeWall(2.0, -0.5, 0.5, 0.5);
  for (int frame = 0; frame < 8; ++frame) {
    costmap.update(ground, wall, Eigen::Isometry3d::Identity(), 0.1 * frame);
  }
  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);
  int8_t value = -1;
  ASSERT_TRUE(cellAt(snapshot, 2.05, 0.0, &value));
  EXPECT_GT(value, 95);

  PointCloudT through;
  pcl::PointXYZI far_point;
  far_point.x = 4.0f;
  far_point.y = 0.0f;
  far_point.z = 0.5f;
  through.push_back(far_point);
  for (int frame = 0; frame < 12; ++frame) {
    costmap.update(ground, through, Eigen::Isometry3d::Identity(), 1.0 + 0.1 * frame);
  }
  costmap.takeSnapshot(&snapshot);
  ASSERT_TRUE(cellAt(snapshot, 2.05, 0.0, &value));
  EXPECT_LT(value, 65) << "射线穿过时陈旧障碍格应被清空";
  ASSERT_TRUE(cellAt(snapshot, 3.0, 0.0, &value));
  EXPECT_LT(value, 50) << "没有本帧命中的旧障碍不能截断后方实测射线";
}

TEST(CostmapTest, raysBeyondWindowStillClearInsideWindow) {
  // 5 m 窗口外的点(8 m 内的墙/地面)也要投清障射线,把窗口内到边界的
  // 空闲区域清出来;否则窗口外一圈永远未知,局部图边缘就会长出一圈假障碍。
  CostmapParams params = makeParams();
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  PointCloudT ground;
  PointCloudT nonground;
  pcl::PointXYZI point;
  point.x = 6.0f;
  point.y = 0.0f;
  point.z = 0.5f;
  nonground.push_back(point);
  costmap.update(ground, nonground, Eigen::Isometry3d::Identity(), 0.0);

  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);
  int8_t near_edge = -1;
  int8_t outside = -1;
  ASSERT_TRUE(cellAt(snapshot, 4.5, 0.0, &near_edge));
  ASSERT_FALSE(cellAt(snapshot, 6.0, 0.0, &outside));
  EXPECT_GE(near_edge, 0) << "窗口内的射线路径应被观测过";
  EXPECT_LT(near_edge, 65) << "窗口内的射线路径不应是障碍";
}

TEST(CostmapTest, groundOutsideWindowClearsOnlyWithinRangingDistance) {
  RollingCostmap costmap(makeParams());
  PointCloudT ground;
  ground.emplace_back(6.0f, 0.0f, 0.0f, 0.0f);
  ground.emplace_back(0.0f, 9.0f, 0.0f, 0.0f);
  costmap.update(ground, {}, Eigen::Isometry3d::Identity(), 0.0);

  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);
  int8_t value = 0;
  ASSERT_TRUE(cellAt(snapshot, 4.5, 0.0, &value));
  EXPECT_EQ(value, 47);
  ASSERT_TRUE(cellAt(snapshot, 0.0, 4.5, &value));
  EXPECT_EQ(value, -1);
}

TEST(CostmapTest, startsOnGroundBelowSensorAndUsesMeasuredTerrain) {
  CostmapParams params = makeParams();
  params.ground_relative = true;
  params.ground_radius = 2.5;
  params.ground_fit_band = 1.2;
  RollingCostmap costmap(params);
  PointCloudT ground = makeGround(-0.8);
  ground.emplace_back(3.25f, 0.05f, -0.62f, 0.0f);
  PointCloudT nonground;
  nonground.emplace_back(3.25f, 0.05f, -0.60f, 0.0f);
  nonground.emplace_back(3.25f, 0.15f, -0.48f, 0.0f);
  costmap.update(ground, nonground, Eigen::Isometry3d::Identity(), 0.0);

  ASSERT_TRUE(costmap.hasGround());
  EXPECT_NEAR(costmap.groundZ(), -0.8, 0.01);
  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);
  int8_t value = 0;
  ASSERT_TRUE(cellAt(snapshot, 3.25, 0.05, &value));
  EXPECT_LT(value, 50);
  ASSERT_TRUE(cellAt(snapshot, 3.25, 0.15, &value));
  EXPECT_GE(value, 65) << "路面附近的凸起仍标为障碍";
}

TEST(CostmapTest, obstacleGridIsNotInflated) {
  CostmapParams params = makeParams();
  params.ground_relative = false;
  params.inflation_radius = 0.5;
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  PointCloudT ground;
  const PointCloudT wall = makeWall(2.0, -1.0, 1.0, 0.5);
  costmap.update(ground, wall, Eigen::Isometry3d::Identity(), 0.0);
  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);

  const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);
  const auto cost = RollingCostmap::toMessage(snapshot, "map", stamp);
  const auto obstacle = RollingCostmap::toObstacleMessage(snapshot, "map", stamp);
  EXPECT_GT(countValues(cost, 1, 99), 0) << "显示用代价图应包含膨胀层";
  EXPECT_EQ(countValues(cost, 100, 100), countValues(obstacle, 100, 100))
      << "两张图应基于同一份致命格集合";
  EXPECT_EQ(countValues(obstacle, 1, 99), 0) << "ESDF 用的障碍图不能有膨胀代价";
  EXPECT_GT(countValues(obstacle, 100, 100), 0);
}

TEST(CostmapTest, sameFrameHitIsNotErasedByThroughRay) {
  // 灌木/绿植:激光一部分打在叶片上,一部分从枝叶缝隙穿透到后方。
  // 拧在同一帧里,“穿过后方点的射线”不能把本帧刚命中的那格擦回去。
  CostmapParams params = makeParams();
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  PointCloudT nonground;
  for (const float x : {2.0f, 3.0f}) {  // 近处“灌木” + 后方“穿透过来的点”
    pcl::PointXYZI point;
    point.x = x;
    point.y = 0.0f;
    point.z = 0.5f;
    point.intensity = 1.0f;
    nonground.push_back(point);
  }
  costmap.update(PointCloudT(), nonground, Eigen::Isometry3d::Identity(), 0.0);

  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);
  int8_t bush_value = -1;
  int8_t behind_value = -1;
  ASSERT_TRUE(cellAt(snapshot, 2.05, 0.0, &bush_value));
  ASSERT_TRUE(cellAt(snapshot, 3.05, 0.0, &behind_value));
  EXPECT_GT(bush_value, 65) << "本帧命中的格不能被穿过后方点的射线扣掉";
  EXPECT_GT(behind_value, 50) << "后方点本身也是障碍";
}

TEST(CostmapTest, nearRangeSinglePointIsNotObstacle) {
  // 室外草尖/落叶/飞虫:近距离单格里只落 1 个点时不当作障碍;
  // 同格出现 >=2 个点或距离超出 near_range 时照旧。
  CostmapParams params = makeParams();
  params.obstacle_near_range = 3.0;
  params.obstacle_min_points_near = 2;
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  PointCloudT nonground;
  auto add = [&nonground](float x, float y, float z) {
      pcl::PointXYZI point;
      point.x = x;
      point.y = y;
      point.z = z;
      point.intensity = 1.0f;
      nonground.push_back(point);
    };
  add(1.00f, 0.00f, 0.5f);  // 单点:应被过滤
  add(1.00f, 0.50f, 0.5f);  // 另一个格的单点:应被过滤
  add(1.50f, 0.00f, 0.5f);  // 同格两点:应标记
  add(1.52f, 0.02f, 0.5f);
  add(4.00f, 0.00f, 0.5f);  // near_range 外单点:应标记
  costmap.update(PointCloudT(), nonground, Eigen::Isometry3d::Identity(), 0.0);

  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);
  int8_t single_near = 0;
  int8_t single_near_other = 0;
  int8_t dense_near = 0;
  int8_t single_far = 0;
  ASSERT_TRUE(cellAt(snapshot, 1.05, 0.05, &single_near));
  ASSERT_TRUE(cellAt(snapshot, 1.05, 0.55, &single_near_other));
  ASSERT_TRUE(cellAt(snapshot, 1.55, 0.05, &dense_near));
  ASSERT_TRUE(cellAt(snapshot, 4.05, 0.05, &single_far));
  EXPECT_LT(single_near, 65) << "3 m 内单格 1 个点不能成为障碍";
  EXPECT_LT(single_near_other, 65) << "3 m 内单格 1 个点不能成为障碍";
  EXPECT_GT(dense_near, 50) << "同格 >=2 个点仍是真障碍";
  EXPECT_GT(single_far, 50) << "远处点云稀疏,单点仍按障碍处理";
}

TEST(CostmapTest, clearResetsToUnknown) {
  CostmapParams params = makeParams();
  RollingCostmap costmap(params);
  costmap.reset(0.0, 0.0);

  PointCloudT ground;
  const PointCloudT wall = makeWall(2.0, -0.5, 0.5, 0.5);
  costmap.update(ground, wall, Eigen::Isometry3d::Identity(), 0.0);
  costmap.reset(0.0, 0.0);

  CostmapSnapshot snapshot;
  costmap.takeSnapshot(&snapshot);
  int8_t value = 0;
  ASSERT_TRUE(cellAt(snapshot, 2.05, 0.0, &value));
  EXPECT_EQ(value, -1);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
