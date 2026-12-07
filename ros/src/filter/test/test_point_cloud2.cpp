#include <gtest/gtest.h>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <cstring>
#include <vector>

#include "filter/point_cloud_utils.hpp"

namespace {

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

PointField makeField(const std::string& name, uint32_t offset, uint8_t datatype) {
  PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = 1;
  return field;
}

template <typename T>
void writeValue(PointCloud2* cloud, size_t index, uint32_t offset, T value) {
  std::memcpy(cloud->data.data() + index * cloud->point_step + offset, &value, sizeof(T));
}

template <typename T>
T readValue(const PointCloud2& cloud, size_t index, uint32_t offset) {
  T value{};
  std::memcpy(&value, cloud.data.data() + index * cloud.point_step + offset, sizeof(T));
  return value;
}

// 故意把 x/y/z 放在 intensity 之后(offset 4/8/12),而不是常见的 0/4/8,
// 用来验证解析按字段名而不是按硬编码字节偏移。
PointCloud2 makeShuffledCloud() {
  PointCloud2 cloud;
  cloud.height = 1;
  cloud.width = 4;
  cloud.point_step = 24;
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.fields = {makeField("intensity", 0, PointField::FLOAT32),
                  makeField("x", 4, PointField::FLOAT32),
                  makeField("y", 8, PointField::FLOAT32),
                  makeField("z", 12, PointField::FLOAT32),
                  makeField("timestamp", 16, PointField::FLOAT64)};
  cloud.data.resize(static_cast<size_t>(cloud.width) * cloud.point_step);
  for (size_t index = 0; index < cloud.width; ++index) {
    writeValue<float>(&cloud, index, 0, static_cast<float>(index) * 10.0f);
    writeValue<float>(&cloud, index, 4, static_cast<float>(index) + 0.5f);
    writeValue<float>(&cloud, index, 8, static_cast<float>(index) + 1.5f);
    writeValue<float>(&cloud, index, 12, static_cast<float>(index) + 2.5f);
    writeValue<double>(&cloud, index, 16, 100.0 + static_cast<double>(index));
  }
  return cloud;
}

}  // namespace

TEST(PointCloud2UtilsTest, parsesXyzRegardlessOfFieldOrder) {
  const PointCloud2 cloud = makeShuffledCloud();
  std::vector<Eigen::Vector3f> points;
  ASSERT_TRUE(filter::parsePointCloud2Xyz(cloud, &points));
  ASSERT_EQ(points.size(), 4u);
  for (size_t index = 0; index < points.size(); ++index) {
    EXPECT_FLOAT_EQ(points[index].x(), static_cast<float>(index) + 0.5f);
    EXPECT_FLOAT_EQ(points[index].y(), static_cast<float>(index) + 1.5f);
    EXPECT_FLOAT_EQ(points[index].z(), static_cast<float>(index) + 2.5f);
  }
}

TEST(PointCloud2UtilsTest, maskedCloudKeepsAllFieldsAndLayout) {
  const PointCloud2 cloud = makeShuffledCloud();
  const std::vector<uint8_t> state = {1, 0, 2, 0};  // 只保留 wanted == 0 的 1、3 行
  PointCloud2 output;
  ASSERT_TRUE(filter::buildMaskedPointCloud2(cloud, state.data(), 0, &output));
  ASSERT_EQ(output.width, 2u);
  ASSERT_EQ(output.height, 1u);
  EXPECT_EQ(output.point_step, cloud.point_step);
  EXPECT_EQ(output.row_step, output.width * output.point_step);
  ASSERT_EQ(output.data.size(), static_cast<size_t>(output.width) * output.point_step);
  ASSERT_EQ(output.fields.size(), cloud.fields.size());
  for (size_t index = 0; index < cloud.fields.size(); ++index) {
    EXPECT_EQ(output.fields[index].name, cloud.fields[index].name);
    EXPECT_EQ(output.fields[index].offset, cloud.fields[index].offset);
    EXPECT_EQ(output.fields[index].datatype, cloud.fields[index].datatype);
  }

  sensor_msgs::PointCloud2ConstIterator<float> it_x(output, "x");
  sensor_msgs::PointCloud2ConstIterator<float> it_y(output, "y");
  sensor_msgs::PointCloud2ConstIterator<float> it_z(output, "z");
  sensor_msgs::PointCloud2ConstIterator<float> it_intensity(output, "intensity");
  sensor_msgs::PointCloud2ConstIterator<double> it_timestamp(output, "timestamp");
  for (size_t slot = 0; slot < output.width; ++slot, ++it_x, ++it_y, ++it_z, ++it_intensity,
              ++it_timestamp) {
    const size_t source = slot == 0 ? 1u : 3u;
    EXPECT_FLOAT_EQ(*it_x, static_cast<float>(source) + 0.5f);
    EXPECT_FLOAT_EQ(*it_y, static_cast<float>(source) + 1.5f);
    EXPECT_FLOAT_EQ(*it_z, static_cast<float>(source) + 2.5f);
    EXPECT_FLOAT_EQ(*it_intensity, static_cast<float>(source) * 10.0f);
    EXPECT_DOUBLE_EQ(*it_timestamp, 100.0 + static_cast<double>(source));
  }
}

TEST(PointCloud2UtilsTest, nullStateCopiesEveryRow) {
  const PointCloud2 cloud = makeShuffledCloud();
  PointCloud2 output;
  ASSERT_TRUE(filter::buildMaskedPointCloud2(cloud, nullptr, 0, &output));
  EXPECT_EQ(output.width, cloud.width);
  EXPECT_EQ(output.data.size(), cloud.data.size());
  sensor_msgs::PointCloud2ConstIterator<double> it_timestamp(output, "timestamp");
  for (size_t index = 0; index < output.width; ++index, ++it_timestamp) {
    EXPECT_DOUBLE_EQ(*it_timestamp, 100.0 + static_cast<double>(index));
  }
}

TEST(PointCloud2UtilsTest, missingXyzFieldIsRejected) {
  PointCloud2 cloud;
  cloud.height = 1;
  cloud.width = 2;
  cloud.point_step = 8;
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.is_bigendian = false;
  cloud.fields = {makeField("intensity", 0, PointField::FLOAT32),
                  makeField("timestamp", 4, PointField::FLOAT32)};
  cloud.data.resize(static_cast<size_t>(cloud.width) * cloud.point_step);
  std::vector<Eigen::Vector3f> points{{1.0f, 2.0f, 3.0f}};
  EXPECT_FALSE(filter::parsePointCloud2Xyz(cloud, &points));
  EXPECT_TRUE(points.empty());
}

TEST(PointCloud2UtilsTest, emptyCloudIsRejected) {
  PointCloud2 cloud;
  cloud.height = 0;
  cloud.width = 0;
  PointCloud2 output;
  std::vector<Eigen::Vector3f> points;
  EXPECT_FALSE(filter::parsePointCloud2Xyz(cloud, &points));
  EXPECT_TRUE(filter::buildMaskedPointCloud2(cloud, nullptr, 0, &output));
  EXPECT_EQ(output.width, 0u);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
