#include "nav_web/map_store.hpp"

#include <openssl/evp.h>

#include <algorithm>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "nav_web/png.hpp"

namespace nav_web {
namespace {

Json meta_to_json(const MapMeta& meta) {
  Json json;
  json["version"] = meta.version;
  json["width"] = meta.width;
  json["height"] = meta.height;
  json["resolution"] = meta.resolution;
  json["origin_x"] = meta.origin_x;
  json["origin_y"] = meta.origin_y;
  json["frame_id"] = meta.frame_id;
  json["ready"] = meta.ready;
  return json;
}

/** 尽量接近 Python str(float)：最短往返表示，整数补 ".0"。 */
std::string format_decimal(double value) {
  char buffer[64];
  const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
  if (result.ec != std::errc{}) {
    return std::to_string(value);
  }
  std::string text(buffer, result.ptr);
  if (text.find_first_of(".eE") == std::string::npos &&
      text.find_first_of("ni") == std::string::npos) {
    text += ".0";
  }
  return text;
}

/** 几何字符串：width:height:resolution:origin_x:origin_y:frame_id（同 Python 版）。 */
std::string geometry_key(const MapMeta& meta) {
  std::string geometry;
  geometry.reserve(96);
  geometry += std::to_string(meta.width);
  geometry.push_back(':');
  geometry += std::to_string(meta.height);
  geometry.push_back(':');
  geometry += format_decimal(meta.resolution);
  geometry.push_back(':');
  geometry += format_decimal(meta.origin_x);
  geometry.push_back(':');
  geometry += format_decimal(meta.origin_y);
  geometry.push_back(':');
  geometry += meta.frame_id;
  return geometry;
}

/**
 * 内容寻址 key：`<level>/<x/512>/<y/512>/<24 位十六进制>`。
 * 摘要 = SHA-256(geometry + 分块像素原始字节) 前 12 字节；与 Python blake2b 不同，
 * 但同样只由几何 + 内容决定，内容不变则 key 稳定。
 */
std::string make_tile_key(int level, int tile_x, int tile_y, const std::string& geometry,
                          const std::vector<std::int8_t>& pixels) {
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int digest_length = 0;

  EVP_MD_CTX* context = EVP_MD_CTX_new();
  if (context == nullptr) {
    throw std::runtime_error("map_store: EVP_MD_CTX_new failed");
  }
  const bool ok = EVP_DigestInit_ex(context, EVP_sha256(), nullptr) == 1 &&
                  EVP_DigestUpdate(context, geometry.data(), geometry.size()) == 1 &&
                  EVP_DigestUpdate(context, pixels.data(), pixels.size()) == 1 &&
                  EVP_DigestFinal_ex(context, digest, &digest_length) == 1;
  EVP_MD_CTX_free(context);
  if (!ok || digest_length < 12) {
    throw std::runtime_error("map_store: SHA-256 digest failed");
  }

  static constexpr char kHexDigits[] = "0123456789abcdef";
  std::string hex;
  hex.reserve(24);
  for (int index = 0; index < 12; ++index) {
    hex.push_back(kHexDigits[digest[index] >> 4]);
    hex.push_back(kHexDigits[digest[index] & 0x0F]);
  }

  std::string key;
  key.reserve(40);
  key += std::to_string(level);
  key.push_back('/');
  key += std::to_string(tile_x);
  key.push_back('/');
  key += std::to_string(tile_y);
  key.push_back('/');
  key += hex;
  return key;
}

/** 2x2 最大值池化；奇数行列时最后一列/行单独成组（等价 np.maximum.reduceat）。 */
std::vector<std::int8_t> max_pool_2x2(const std::vector<std::int8_t>& image, int width,
                                      int height, int* out_width, int* out_height) {
  const int pooled_width = (width + 1) / 2;
  const int pooled_height = (height + 1) / 2;
  std::vector<std::int8_t> pooled(static_cast<std::size_t>(pooled_width) *
                                  static_cast<std::size_t>(pooled_height));
  for (int pooled_y = 0; pooled_y < pooled_height; ++pooled_y) {
    const int y0 = pooled_y * 2;
    const int y1 = std::min(y0 + 2, height);
    for (int pooled_x = 0; pooled_x < pooled_width; ++pooled_x) {
      const int x0 = pooled_x * 2;
      const int x1 = std::min(x0 + 2, width);
      std::int8_t maximum = image[static_cast<std::size_t>(y0) * width + x0];
      for (int y = y0; y < y1; ++y) {
        for (int x = x0; x < x1; ++x) {
          maximum = std::max(maximum, image[static_cast<std::size_t>(y) * width + x]);
        }
      }
      pooled[static_cast<std::size_t>(pooled_y) * pooled_width + pooled_x] = maximum;
    }
  }
  *out_width = pooled_width;
  *out_height = pooled_height;
  return pooled;
}

}  // namespace

void MapStore::update(int width, int height, double resolution, double origin_x, double origin_y,
                      const std::string& frame_id, const std::vector<std::int8_t>& data) {
  if (width <= 0 || height <= 0) {
    return;
  }
  const std::size_t expected =
      static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  if (data.size() != expected) {
    return;
  }

  std::lock_guard<std::mutex> lock(state_mutex_);
  data_ = data;
  grid_width_ = width;
  grid_height_ = height;
  meta_.version += 1;
  meta_.width = width;
  meta_.height = height;
  meta_.resolution = resolution;
  meta_.origin_x = origin_x;
  meta_.origin_y = origin_y;
  meta_.frame_id = frame_id.empty() ? "map" : frame_id;
  meta_.ready = true;
}

Json MapStore::meta() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return meta_to_json(meta_);
}

MapSnapshot MapStore::snapshot() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  MapSnapshot snapshot;
  snapshot.meta = meta_;
  snapshot.data = data_;
  return snapshot;
}

Json MapStore::manifest() {
  // 与 Python 一致：准备阶段串行，编码/金字塔生成不持有实时状态锁。
  std::lock_guard<std::mutex> prepare_lock(prepare_mutex_);

  MapMeta meta;
  {
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    meta = meta_;
  }

  // 缓存命中时只读元数据，不拷贝整幅栅格（大数据量地图的常见路径）。
  if (has_manifest_ && manifest_.value("version", std::uint64_t{0}) == meta.version) {
    return manifest_;
  }

  std::vector<std::int8_t> data;
  int grid_width = 0;
  int grid_height = 0;
  {
    // 若两次取锁之间地图又更新，这里取到的是更新后的版本，缓存版本保持一致。
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    meta = meta_;
    data = data_;
    grid_width = grid_width_;
    grid_height = grid_height_;
  }

  if (data.empty() || grid_width <= 0 || grid_height <= 0) {
    Json empty = meta_to_json(meta);
    empty["tile_size"] = kTileSize;
    empty["levels"] = Json::array();
    return empty;
  }

  const std::string geometry = geometry_key(meta);
  std::map<std::string, TileData> new_tiles;
  Json levels = Json::array();

  std::vector<std::int8_t> image = std::move(data);
  int width = grid_width;
  int height = grid_height;
  int level = 0;

  while (true) {
    Json entries = Json::array();
    for (int y = 0; y < height; y += kTileSize) {
      for (int x = 0; x < width; x += kTileSize) {
        const int tile_width = std::min(kTileSize, width - x);
        const int tile_height = std::min(kTileSize, height - y);
        std::vector<std::int8_t> tile(static_cast<std::size_t>(tile_width) *
                                      static_cast<std::size_t>(tile_height));
        bool empty = true;
        for (int row = 0; row < tile_height; ++row) {
          const std::int8_t* source =
              image.data() + static_cast<std::size_t>(y + row) * width + x;
          std::int8_t* destination =
              tile.data() + static_cast<std::size_t>(row) * tile_width;
          std::copy(source, source + tile_width, destination);
          for (int column = 0; column < tile_width; ++column) {
            if (destination[column] >= 0) {
              empty = false;
            }
          }
        }

        const std::string key =
            make_tile_key(level, x / kTileSize, y / kTileSize, geometry, tile);
        Json entry;
        entry["x"] = x;
        entry["y"] = y;
        entry["width"] = tile_width;
        entry["height"] = tile_height;
        entry["key"] = key;
        entry["empty"] = empty;
        entries.push_back(std::move(entry));

        // 内容未变（同 key）的分块沿用旧数据与已编码 PNG。
        auto previous = tiles_.find(key);
        if (previous != tiles_.end()) {
          new_tiles.emplace(key, std::move(previous->second));
        } else {
          TileData tile_data;
          tile_data.data = std::move(tile);
          tile_data.width = tile_width;
          tile_data.height = tile_height;
          new_tiles.emplace(key, std::move(tile_data));
        }
      }
    }

    Json level_entry;
    level_entry["level"] = level;
    level_entry["scale"] = static_cast<std::uint64_t>(1) << level;
    level_entry["tiles"] = std::move(entries);
    levels.push_back(std::move(level_entry));

    if (std::max(width, height) <= kTileSize) {
      break;
    }
    int pooled_width = 0;
    int pooled_height = 0;
    image = max_pool_2x2(image, width, height, &pooled_width, &pooled_height);
    width = pooled_width;
    height = pooled_height;
    ++level;
  }

  tiles_ = std::move(new_tiles);
  Json result = meta_to_json(meta);
  result["tile_size"] = kTileSize;
  result["levels"] = std::move(levels);
  manifest_ = result;
  has_manifest_ = true;
  return result;
}

std::optional<std::string> MapStore::tile_png(const std::string& key) {
  std::lock_guard<std::mutex> prepare_lock(prepare_mutex_);
  auto tile = tiles_.find(key);
  if (tile == tiles_.end()) {
    return std::nullopt;
  }
  TileData& tile_data = tile->second;
  if (!tile_data.png.has_value()) {
    tile_data.png = render_png_i8(tile_data.data.data(), static_cast<std::size_t>(tile_data.width),
                                  static_cast<std::size_t>(tile_data.height));
  }
  return tile_data.png;
}

std::pair<std::uint64_t, std::optional<std::string>> MapStore::png() {
  std::lock_guard<std::mutex> prepare_lock(prepare_mutex_);

  MapMeta meta;
  std::vector<std::int8_t> data;
  int grid_width = 0;
  int grid_height = 0;
  {
    // 缓存命中时只读元数据，不拷贝整幅栅格。
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    meta = meta_;
    if (!has_png_ || png_version_ != meta.version) {
      data = data_;
      grid_width = grid_width_;
      grid_height = grid_height_;
    }
  }
  if (has_png_ && png_version_ == meta.version) {
    return {png_version_, png_bytes_};
  }
  if (data.empty() || grid_width <= 0 || grid_height <= 0) {
    return {meta.version, std::nullopt};
  }

  png_bytes_ = render_png_i8(data.data(), static_cast<std::size_t>(grid_width),
                             static_cast<std::size_t>(grid_height));
  png_version_ = meta.version;
  has_png_ = true;
  return {png_version_, png_bytes_};
}

}  // namespace nav_web
