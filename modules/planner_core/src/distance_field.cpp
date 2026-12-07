#include "planner_core/distance_field.hpp"

#include <algorithm>
#include <cmath>

#include "esdf_core/edt.hpp"

namespace planner {

void DistanceField::update(const std::vector<float>& distance, int width, int height,
                           double resolution, double origin_x, double origin_y,
                           double max_distance) {
  if (width <= 0 || height <= 0 || distance.size() != static_cast<std::size_t>(width) *
                                                     static_cast<std::size_t>(height)) {
    reset();
    return;
  }
  distance_ = distance;
  width_ = width;
  height_ = height;
  resolution_ = resolution > 0.0 ? resolution : 0.05;
  origin_x_ = origin_x;
  origin_y_ = origin_y;
  max_distance_ = max_distance > 0.0 ? max_distance : 3.0;
  esdf::gradient(distance_, width_, height_, resolution_, max_distance_, &gradient_x_,
                 &gradient_y_);
}

void DistanceField::reset() {
  distance_.clear();
  gradient_x_.clear();
  gradient_y_.clear();
  width_ = 0;
  height_ = 0;
}

bool DistanceField::empty() const { return width_ <= 0 || height_ <= 0 || distance_.empty(); }

int DistanceField::width() const { return width_; }

int DistanceField::height() const { return height_; }

double DistanceField::resolution() const { return resolution_; }

double DistanceField::maxDistance() const { return max_distance_; }

double DistanceField::originX() const { return origin_x_; }

double DistanceField::originY() const { return origin_y_; }

// ESDF 生产端(esdf_node)约定: 数组下标 i 对应世界坐标 origin + (i + 0.5) * res,
// 即单元格中心。(x-origin)/res 得到的是以“单元格角点”为 0 的连续坐标,
// 必须再减 0.5 才是与数组下标对齐的坐标, 否则所有查询整体偏移半格。
bool DistanceField::inside(double x, double y) const {
  if (empty()) return false;
  const double gx = (x - origin_x_) / resolution_ - 0.5;
  const double gy = (y - origin_y_) / resolution_ - 0.5;
  return gx >= -0.5 && gy >= -0.5 && gx <= static_cast<double>(width_) - 0.5 &&
         gy <= static_cast<double>(height_) - 0.5;
}

double DistanceField::distance(double x, double y) const {
  if (empty()) return max_distance_;
  if (!inside(x, y)) return max_distance_;
  const double gx = (x - origin_x_) / resolution_ - 0.5;
  const double gy = (y - origin_y_) / resolution_ - 0.5;
  return esdf::bilinear(distance_, width_, height_, gx, gy, static_cast<float>(max_distance_));
}

bool DistanceField::gradient(double x, double y, double* gradient_x,
                             double* gradient_y) const {
  if (gradient_x == nullptr || gradient_y == nullptr) return false;
  if (empty() || !inside(x, y)) {
    *gradient_x = 0.0;
    *gradient_y = 0.0;
    return false;
  }
  const double gx = (x - origin_x_) / resolution_ - 0.5;
  const double gy = (y - origin_y_) / resolution_ - 0.5;
  *gradient_x = esdf::bilinear(gradient_x_, width_, height_, gx, gy, 0.0f);
  *gradient_y = esdf::bilinear(gradient_y_, width_, height_, gx, gy, 0.0f);
  return true;
}

bool DistanceField::clear(double x, double y, double clearance) const {
  return distance(x, y) >= clearance;
}

}
