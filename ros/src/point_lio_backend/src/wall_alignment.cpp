#include "point_lio_backend/wall_alignment.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

namespace point_lio_backend {
namespace {

constexpr float kColumnSize = 0.15f;
constexpr int kHalfGrid = 80;  // 启动位置周围 12 m
constexpr int kGridSize = 2 * kHalfGrid;
constexpr float kMinWallSpan = 1.8f;
constexpr float kLineDistance = 0.13f;
constexpr size_t kMinLineColumns = 10;

struct Column {
  Eigen::Vector2f sum = Eigen::Vector2f::Zero();
  float low = std::numeric_limits<float>::infinity();
  float high = -std::numeric_limits<float>::infinity();
  int count = 0;
};

struct Line {
  double angle;
  size_t count;
};

std::vector<Eigen::Vector2f> verticalColumns(const PointCloudT& cloud) {
  std::vector<Column> columns(kGridSize * kGridSize);
  for (const auto& point : cloud) {
    if (!(point.z >= -0.35f && point.z <= 1.75f &&
          std::abs(point.x) < kHalfGrid * kColumnSize &&
          std::abs(point.y) < kHalfGrid * kColumnSize)) continue;
    const int x = static_cast<int>(std::floor(point.x / kColumnSize)) + kHalfGrid;
    const int y = static_cast<int>(std::floor(point.y / kColumnSize)) + kHalfGrid;
    if (x < 0 || x >= kGridSize || y < 0 || y >= kGridSize) continue;
    auto& column = columns[y * kGridSize + x];
    column.sum += Eigen::Vector2f(point.x, point.y);
    column.low = std::min(column.low, point.z);
    column.high = std::max(column.high, point.z);
    ++column.count;
  }

  std::vector<Eigen::Vector2f> result;
  for (const auto& column : columns) {
    if (column.count >= 3 && column.high - column.low >= 0.45f) {
      result.emplace_back(column.sum / static_cast<float>(column.count));
    }
  }
  return result;
}

std::optional<Line> extractWall(std::vector<Eigen::Vector2f>& points, std::mt19937& rng) {
  if (points.size() < kMinLineColumns) return std::nullopt;
  std::uniform_int_distribution<size_t> sample(0, points.size() - 1);
  size_t best_support = 0;
  Eigen::Vector2f origin = Eigen::Vector2f::Zero();
  Eigen::Vector2f normal = Eigen::Vector2f::Zero();
  for (int i = 0; i < 300; ++i) {
    const Eigen::Vector2f& a = points[sample(rng)];
    const Eigen::Vector2f delta = points[sample(rng)] - a;
    if (delta.squaredNorm() < kMinWallSpan * kMinWallSpan * 0.25f) continue;
    const Eigen::Vector2f candidate = Eigen::Vector2f(-delta.y(), delta.x()).normalized();
    const auto support = static_cast<size_t>(std::count_if(points.begin(), points.end(),
        [&](const auto& p) { return std::abs(candidate.dot(p - a)) <= kLineDistance; }));
    if (support > best_support) {
      best_support = support;
      origin = a;
      normal = candidate;
    }
  }
  if (best_support < kMinLineColumns) return std::nullopt;

  const auto inlier = [&origin, &normal](const Eigen::Vector2f& p) {
    return std::abs(normal.dot(p - origin)) <= kLineDistance;
  };
  Eigen::Vector2f mean = Eigen::Vector2f::Zero();
  for (const auto& point : points) {
    if (inlier(point)) mean += point;
  }
  mean /= static_cast<float>(best_support);
  Eigen::Matrix2f covariance = Eigen::Matrix2f::Zero();
  for (const auto& point : points) {
    if (!inlier(point)) continue;
    const Eigen::Vector2f delta = point - mean;
    covariance += delta * delta.transpose();
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2f> solver(covariance);
  if (solver.info() != Eigen::Success) return std::nullopt;
  const Eigen::Vector2f direction = solver.eigenvectors().col(1);
  std::vector<float> distances;
  distances.reserve(best_support);
  for (const auto& point : points) {
    if (inlier(point)) distances.push_back(direction.dot(point - mean));
  }
  points.erase(std::remove_if(points.begin(), points.end(), inlier), points.end());
  std::sort(distances.begin(), distances.end());
  // 单段连续支撑，避免把两端少量分离的物体当成一面墙。
  for (size_t start = 0, end = 1; end < distances.size(); ++end) {
    if (distances[end] - distances[end - 1] > 0.45f) start = end;
    if (distances[end] - distances[start] >= kMinWallSpan && end + 1 - start >= kMinLineColumns) {
      return Line{std::atan2(direction.y(), direction.x()), best_support};
    }
  }
  return std::nullopt;
}

}  // namespace

std::optional<WallAlignment> estimateWallAlignment(const PointCloudT& cloud) {
  auto points = verticalColumns(cloud);
  std::mt19937 rng(127);
  std::vector<Line> lines;
  size_t total_support = 0;
  for (int i = 0; i < 6 && points.size() >= kMinLineColumns; ++i) {
    const auto line = extractWall(points, rng);
    if (line) {
      lines.push_back(*line);
      total_support += line->count;
    }
  }

  constexpr double kOrthogonal = M_PI / 2.0;
  const double tolerance = deg2rad(7.0);
  std::optional<WallAlignment> best;
  for (const auto& reference : lines) {
    size_t parallel = 0, perpendicular = 0;
    double cosine = 0.0, sine = 0.0;
    for (const auto& line : lines) {
      const double theta = std::abs(std::remainder(line.angle - reference.angle, M_PI));
      if (theta <= tolerance) {
        parallel += line.count;
      } else if (std::abs(theta - kOrthogonal) <= tolerance) {
        perpendicular += line.count;
      } else {
        continue;
      }
      cosine += line.count * std::cos(4 * line.angle);
      sine += line.count * std::sin(4 * line.angle);
    }
    const size_t support = parallel + perpendicular;
    if (parallel < kMinLineColumns || perpendicular < kMinLineColumns ||
        support < 0.6 * total_support || (best && support <= best->support)) continue;
    // 四倍角折叠正交墙面。旋转量选离原始朝向最近的 ±45° 解。
    best = WallAlignment{-std::atan2(sine, cosine) / 4.0, support};
  }
  return best;
}

}  // namespace point_lio_backend
