#ifndef FILTER__POINT_CLOUD_UTILS_HPP_
#define FILTER__POINT_CLOUD_UTILS_HPP_

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace filter {

// PointCloud2 读写工具:按字段名而不是字节偏移访问,兼容 x/y/z 不在 0/4/8
// 字节的布局(如 livox/mid360 的 x,y,z,intensity,timestamp 顺序被打乱),
// 输出云保留输入云的全部字段(含 intensity/timestamp 等),不丢字段。

inline const sensor_msgs::msg::PointField* findPointField(
    const sensor_msgs::msg::PointCloud2& cloud, const std::string& name) {
  for (const auto& field : cloud.fields) {
    if (field.name == name) return &field;
  }
  return nullptr;
}

inline bool hasFloat32Field(const sensor_msgs::msg::PointCloud2& cloud, const std::string& name) {
  const sensor_msgs::msg::PointField* field = findPointField(cloud, name);
  if (field == nullptr) return false;
  if (field->datatype != sensor_msgs::msg::PointField::FLOAT32) return false;
  if (field->count < 1) return false;
  return static_cast<size_t>(field->offset) + sizeof(float) <= cloud.point_step;
}

// 按字段名解析 x/y/z。成功返回 true;布局不是 float32 xyz 或数据截断时返回
// false(调用方应退化为“原样发布”),不抛异常。
inline bool parsePointCloud2Xyz(const sensor_msgs::msg::PointCloud2& cloud,
                                std::vector<Eigen::Vector3f>* points) {
  if (points == nullptr) return false;
  points->clear();
  if (cloud.is_bigendian) return false;
  const size_t total = static_cast<size_t>(cloud.width) * static_cast<size_t>(cloud.height);
  if (total == 0 || cloud.point_step == 0) return false;
  if (cloud.data.size() < total * static_cast<size_t>(cloud.point_step)) return false;
  if (!hasFloat32Field(cloud, "x") || !hasFloat32Field(cloud, "y") ||
      !hasFloat32Field(cloud, "z")) {
    return false;
  }
  try {
    sensor_msgs::PointCloud2ConstIterator<float> it_x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(cloud, "z");
    points->resize(total);
    for (size_t index = 0; index < total; ++index, ++it_x, ++it_y, ++it_z) {
      (*points)[index] = Eigen::Vector3f(*it_x, *it_y, *it_z);
    }
  } catch (const std::exception&) {
    points->clear();
    return false;
  }
  return true;
}

namespace detail {

template <typename T>
void copyFieldRows(const sensor_msgs::msg::PointCloud2& source, const uint8_t* state,
                   uint8_t wanted, sensor_msgs::msg::PointCloud2* target,
                   const sensor_msgs::msg::PointField& field) {
  sensor_msgs::PointCloud2ConstIterator<T> in(source, field.name);
  sensor_msgs::PointCloud2Iterator<T> out(*target, field.name);
  const size_t total = static_cast<size_t>(source.width) * static_cast<size_t>(source.height);
  for (size_t index = 0; index < total; ++index, ++in) {
    if (state != nullptr && state[index] != wanted) continue;
    for (uint32_t element = 0; element < field.count; ++element) {
      out[element] = in[element];
    }
    ++out;
  }
}

inline bool copyFieldRows(const sensor_msgs::msg::PointCloud2& source, const uint8_t* state,
                          uint8_t wanted, sensor_msgs::msg::PointCloud2* target,
                          const sensor_msgs::msg::PointField& field) {
  if (field.count < 1) return false;
  switch (field.datatype) {
    case sensor_msgs::msg::PointField::FLOAT32:
      copyFieldRows<float>(source, state, wanted, target, field);
      return true;
    case sensor_msgs::msg::PointField::FLOAT64:
      copyFieldRows<double>(source, state, wanted, target, field);
      return true;
    case sensor_msgs::msg::PointField::INT8:
      copyFieldRows<int8_t>(source, state, wanted, target, field);
      return true;
    case sensor_msgs::msg::PointField::UINT8:
      copyFieldRows<uint8_t>(source, state, wanted, target, field);
      return true;
    case sensor_msgs::msg::PointField::INT16:
      copyFieldRows<int16_t>(source, state, wanted, target, field);
      return true;
    case sensor_msgs::msg::PointField::UINT16:
      copyFieldRows<uint16_t>(source, state, wanted, target, field);
      return true;
    case sensor_msgs::msg::PointField::INT32:
      copyFieldRows<int32_t>(source, state, wanted, target, field);
      return true;
    case sensor_msgs::msg::PointField::UINT32:
      copyFieldRows<uint32_t>(source, state, wanted, target, field);
      return true;
    default:
      return false;
  }
}

}  // namespace detail

// 按 state/wanted 过滤行,保留输入云的全部字段与 point_step。
// state == nullptr 表示保留所有行;state[i] == wanted 的行被复制。
// PointCloud2Modifier 负责输出云尺寸/row_step,PointCloud2Iterator 按字段名
// 复制字段值,不再手算 0/4/8 字节偏移。
inline bool buildMaskedPointCloud2(const sensor_msgs::msg::PointCloud2& cloud,
                                   const uint8_t* state, uint8_t wanted,
                                   sensor_msgs::msg::PointCloud2* output) {
  if (output == nullptr || cloud.is_bigendian) return false;
  output->header = cloud.header;
  output->height = 1;
  output->width = 0;
  output->fields = cloud.fields;
  output->point_step = cloud.point_step;
  output->is_bigendian = cloud.is_bigendian;
  output->is_dense = cloud.is_dense;

  const size_t total = static_cast<size_t>(cloud.width) * static_cast<size_t>(cloud.height);
  size_t count = 0;
  for (size_t index = 0; index < total; ++index) {
    if (state == nullptr || state[index] == wanted) ++count;
  }

  sensor_msgs::PointCloud2Modifier modifier(*output);
  modifier.resize(count);
  if (count == 0 || cloud.point_step == 0) {
    output->row_step = 0;
    return true;
  }

  for (const auto& field : cloud.fields) {
    if (!detail::copyFieldRows(cloud, state, wanted, output, field)) return false;
  }
  return true;
}

}  // namespace filter

#endif
