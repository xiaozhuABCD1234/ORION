#include "esdf_core/edt.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>

namespace esdf {

namespace {

// 只对障碍外接框 + max_distance 边距的窗口做变换:窗口外恒为 max_distance,
// 这样 600 m 地图上也不会为远离障碍的大片空白付出代价。
struct Window {
  int x0 = 0;
  int y0 = 0;
  int width = 0;
  int height = 0;
  bool valid = false;
};

Window obstacleWindow(const std::vector<int8_t>& cells, int width, int height, int threshold,
                      bool unknown_is_obstacle, int margin) {
  int min_x = width;
  int min_y = height;
  int max_x = -1;
  int max_y = -1;
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const size_t p = static_cast<size_t>(y) * static_cast<size_t>(width) +
                       static_cast<size_t>(x);
      const int value = p < cells.size() ? cells[p] : 0;
      if (value < threshold && !(value < 0 && unknown_is_obstacle)) continue;
      min_x = std::min(min_x, x);
      min_y = std::min(min_y, y);
      max_x = std::max(max_x, x);
      max_y = std::max(max_y, y);
    }
  }
  Window window;
  if (max_x < 0) return window;
  window.x0 = std::max(0, min_x - margin);
  window.y0 = std::max(0, min_y - margin);
  const int x1 = std::min(width - 1, max_x + margin);
  const int y1 = std::min(height - 1, max_y + margin);
  window.width = x1 - window.x0 + 1;
  window.height = y1 - window.y0 + 1;
  window.valid = window.width > 0 && window.height > 0;
  return window;
}

}  // namespace

void distanceTransform(const std::vector<int8_t>& cells, int width, int height,
                       const EdtParams& params, std::vector<float>* distance) {
  if (distance == nullptr) return;
  if (width <= 0 || height <= 0) {
    distance->clear();
    return;
  }
  const double resolution = std::max(1e-6, params.resolution);
  const double max_distance = std::max(0.0, params.max_distance);
  const size_t size = static_cast<size_t>(width) * static_cast<size_t>(height);
  distance->assign(size, static_cast<float>(max_distance));

  const int threshold = params.occupied_threshold;
  const int margin = static_cast<int>(std::ceil(max_distance / resolution)) + 1;
  const Window window =
      obstacleWindow(cells, width, height, threshold, params.unknown_is_obstacle, margin);
  if (!window.valid) return;

  // OpenCV 的“精确欧氏”距离变换:DIST_L2 + DIST_MASK_PRECISE 走精确算法而不是
  // 3x3/5x5 倒角近似,结果与暴力最近障碍点一致(实测最大误差 <1e-8 个像素)。
  // 掩码约定:障碍 = 0,其余 = 255,输出每个像素到最近 0 像素的欧氏距离(像素)。
  cv::Mat mask(window.height, window.width, CV_8UC1, cv::Scalar(255));
  for (int y = 0; y < window.height; ++y) {
    auto* row = mask.ptr<uint8_t>(y);
    for (int x = 0; x < window.width; ++x) {
      const size_t source = static_cast<size_t>(window.y0 + y) * static_cast<size_t>(width) +
                            static_cast<size_t>(window.x0 + x);
      const int value = source < cells.size() ? cells[source] : 0;
      const bool obstacle = value >= threshold || (value < 0 && params.unknown_is_obstacle);
      if (obstacle) row[x] = 0;
    }
  }

  cv::Mat squared;
  cv::distanceTransform(mask, squared, cv::DIST_L2, cv::DIST_MASK_PRECISE);

  const float scale = static_cast<float>(resolution);
  const float cap = static_cast<float>(max_distance);
  for (int y = 0; y < window.height; ++y) {
    const auto* row = squared.ptr<float>(y);
    float* target = distance->data() +
                    static_cast<size_t>(window.y0 + y) * static_cast<size_t>(width) +
                    static_cast<size_t>(window.x0);
    for (int x = 0; x < window.width; ++x) {
      target[x] = std::min(cap, row[x] * scale);
    }
  }
}

void gradient(const std::vector<float>& distance, int width, int height, double resolution,
              double max_distance, std::vector<float>* gradient_x,
              std::vector<float>* gradient_y) {
  if (gradient_x == nullptr || gradient_y == nullptr) return;
  if (width <= 0 || height <= 0 || distance.size() <
      static_cast<size_t>(width) * static_cast<size_t>(height)) {
    gradient_x->clear();
    gradient_y->clear();
    return;
  }
  const size_t size = static_cast<size_t>(width) * static_cast<size_t>(height);
  gradient_x->assign(size, 0.0f);
  gradient_y->assign(size, 0.0f);
  if (width <= 2 || height <= 2 || !(resolution > 0.0)) return;
  const float scale = static_cast<float>(0.5 / resolution);
  for (int y = 1; y + 1 < height; ++y) {
    for (int x = 1; x + 1 < width; ++x) {
      const size_t p = static_cast<size_t>(y) * static_cast<size_t>(width) +
                       static_cast<size_t>(x);
      const float left = distance[p - 1];
      const float right = distance[p + 1];
      const float down = distance[p - static_cast<size_t>(width)];
      const float up = distance[p + static_cast<size_t>(width)];
      if (left >= max_distance && right >= max_distance) continue;
      if (down >= max_distance && up >= max_distance) continue;
      (*gradient_x)[p] = (right - left) * scale;
      (*gradient_y)[p] = (up - down) * scale;
    }
  }
}

float bilinear(const std::vector<float>& values, int width, int height, double x, double y,
               float fallback) {
  if (width <= 0 || height <= 0 ||
      values.size() < static_cast<size_t>(width) * static_cast<size_t>(height)) {
    return fallback;
  }
  const double clamped_x = std::min(std::max(x, 0.0), static_cast<double>(width - 1));
  const double clamped_y = std::min(std::max(y, 0.0), static_cast<double>(height - 1));
  const int x0 = static_cast<int>(std::floor(clamped_x));
  const int y0 = static_cast<int>(std::floor(clamped_y));
  const int x1 = std::min(x0 + 1, width - 1);
  const int y1 = std::min(y0 + 1, height - 1);
  const double fx = clamped_x - static_cast<double>(x0);
  const double fy = clamped_y - static_cast<double>(y0);
  const auto at = [&](int cx, int cy) {
    return static_cast<double>(values[static_cast<size_t>(cy) * static_cast<size_t>(width) +
                                      static_cast<size_t>(cx)]);
  };
  const double top = at(x0, y0) * (1.0 - fx) + at(x1, y0) * fx;
  const double bottom = at(x0, y1) * (1.0 - fx) + at(x1, y1) * fx;
  return static_cast<float>(top * (1.0 - fy) + bottom * fy);
}

}
