#include <gtest/gtest.h>
#include <png.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "nav_web/json_util.hpp"
#include "nav_web/map_store.hpp"

namespace {

struct MemoryReader {
  const unsigned char* data{nullptr};
  std::size_t size{0};
  std::size_t offset{0};
};

void read_from_memory(png_structp png_ptr, png_bytep out, png_size_t length) {
  auto* reader = static_cast<MemoryReader*>(png_get_io_ptr(png_ptr));
  if (reader->offset + length > reader->size) {
    png_error(png_ptr, "unexpected end of PNG stream");
  }
  std::memcpy(out, reader->data + reader->offset, length);
  reader->offset += length;
}

/** libpng 读回内存 PNG 并展开为 RGB。 */
struct DecodedPng {
  png_uint_32 width{0};
  png_uint_32 height{0};
  std::vector<png_byte> rgb;

  bool read(const std::string& bytes) {
    if (bytes.size() < 8) {
      return false;
    }
    MemoryReader reader{reinterpret_cast<const unsigned char*>(bytes.data()), bytes.size(), 0};
    png_structp png_ptr =
        png_create_read_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
    if (png_ptr == nullptr) {
      return false;
    }
    png_infop info_ptr = png_create_info_struct(png_ptr);
    if (info_ptr == nullptr) {
      png_destroy_read_struct(&png_ptr, nullptr, nullptr);
      return false;
    }
    std::vector<png_bytep> rows;
    if (setjmp(png_jmpbuf(png_ptr)) != 0) {
      png_destroy_read_struct(&png_ptr, &info_ptr, nullptr);
      return false;
    }

    png_set_read_fn(png_ptr, &reader, read_from_memory);
    png_read_info(png_ptr, info_ptr);
    png_uint_32 parsed_width = 0;
    png_uint_32 parsed_height = 0;
    int parsed_depth = 0;
    int parsed_color_type = 0;
    png_get_IHDR(png_ptr, info_ptr, &parsed_width, &parsed_height, &parsed_depth,
                 &parsed_color_type, nullptr, nullptr, nullptr);
    width = parsed_width;
    height = parsed_height;

    png_set_palette_to_rgb(png_ptr);
    png_read_update_info(png_ptr, info_ptr);
    const std::size_t row_bytes = png_get_rowbytes(png_ptr, info_ptr);
    rgb.assign(row_bytes * static_cast<std::size_t>(height), 0);
    rows.resize(static_cast<std::size_t>(height));
    for (png_uint_32 y = 0; y < height; ++y) {
      rows[y] = rgb.data() + static_cast<std::size_t>(y) * row_bytes;
    }
    png_read_image(png_ptr, rows.data());
    png_read_end(png_ptr, nullptr);
    png_destroy_read_struct(&png_ptr, &info_ptr, nullptr);
    return true;
  }

  std::array<png_byte, 3> pixel(png_uint_32 x, png_uint_32 y) const {
    const std::size_t offset =
        (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) + x) * 3;
    return {rgb[offset], rgb[offset + 1], rgb[offset + 2]};
  }
};

constexpr std::array<png_byte, 3> kUnknown{34, 41, 51};
constexpr std::array<png_byte, 3> kFree{232, 237, 243};
constexpr std::array<png_byte, 3> kOccupied{16, 20, 26};

constexpr int kSize = 1025;
constexpr int kTileSize = 512;

std::size_t tile_count_per_side(int length) {
  return static_cast<std::size_t>((length + kTileSize - 1) / kTileSize);
}

}  // namespace

TEST(MapStoreManifest, LevelsTilesAndChangedRegionOnly) {
  nav_web::MapStore store;
  std::vector<std::int8_t> grid(static_cast<std::size_t>(kSize) * kSize, 0);
  store.update(kSize, kSize, 0.1, -250.0, -250.0, "map", grid);

  const nav_web::Json first = store.manifest();
  EXPECT_EQ(first["version"].get<std::uint64_t>(), 1u);
  EXPECT_EQ(first["ready"].get<bool>(), true);
  EXPECT_EQ(first["tile_size"].get<int>(), kTileSize);

  const std::size_t side = tile_count_per_side(kSize);  // ceil(1025/512) == 3
  ASSERT_EQ(side, 3u);
  ASSERT_GE(first["levels"].size(), 2u);
  // 1025 -> 513 -> 257，共 3 层。
  ASSERT_EQ(first["levels"].size(), 3u);

  const auto& level0 = first["levels"][0];
  EXPECT_EQ(level0["level"].get<int>(), 0);
  EXPECT_EQ(level0["scale"].get<std::uint64_t>(), 1u);
  ASSERT_EQ(level0["tiles"].size(), side * side);

  const auto& tile0 = level0["tiles"][0];
  EXPECT_EQ(tile0["x"].get<int>(), 0);
  EXPECT_EQ(tile0["y"].get<int>(), 0);
  EXPECT_EQ(tile0["width"].get<int>(), kTileSize);
  EXPECT_EQ(tile0["height"].get<int>(), kTileSize);
  EXPECT_FALSE(tile0["empty"].get<bool>());

  const auto& last_tile = level0["tiles"][side * side - 1];
  EXPECT_EQ(last_tile["x"].get<int>(), 1024);
  EXPECT_EQ(last_tile["y"].get<int>(), 1024);
  EXPECT_EQ(last_tile["width"].get<int>(), 1);
  EXPECT_EQ(last_tile["height"].get<int>(), 1);

  const auto& edge_tile = level0["tiles"][2];  // x = 1024, y = 0
  EXPECT_EQ(edge_tile["x"].get<int>(), 1024);
  EXPECT_EQ(edge_tile["width"].get<int>(), 1);
  EXPECT_EQ(edge_tile["height"].get<int>(), kTileSize);

  const std::string key0 = tile0["key"].get<std::string>();
  const auto first_png = store.tile_png(key0);
  ASSERT_TRUE(first_png.has_value());
  DecodedPng decoded;
  ASSERT_TRUE(decoded.read(*first_png));
  EXPECT_EQ(decoded.width, 512u);
  EXPECT_EQ(decoded.height, 512u);
  EXPECT_EQ(decoded.pixel(0, 0), kFree);
  EXPECT_EQ(decoded.pixel(511, 511), kFree);

  // 改动右下角一个像素（ROS 行 1024 列 1024）。
  grid[static_cast<std::size_t>(kSize) * kSize - 1] = 100;
  store.update(kSize, kSize, 0.1, -250.0, -250.0, "map", grid);

  const nav_web::Json second = store.manifest();
  EXPECT_EQ(second["version"].get<std::uint64_t>(), 2u);
  ASSERT_EQ(second["levels"].size(), first["levels"].size());

  for (std::size_t level = 0; level < first["levels"].size(); ++level) {
    const auto& before = first["levels"][level]["tiles"];
    const auto& after = second["levels"][level]["tiles"];
    ASSERT_EQ(before.size(), after.size()) << "level " << level;
    int changed = 0;
    for (std::size_t index = 0; index < before.size(); ++index) {
      if (before[index]["key"] != after[index]["key"]) {
        ++changed;
      }
    }
    EXPECT_EQ(changed, 1) << "level " << level;
  }

  // 未变化分块沿用已编码 PNG。
  const auto reused_png = store.tile_png(key0);
  ASSERT_TRUE(reused_png.has_value());
  EXPECT_EQ(*reused_png, *first_png);

  // 最粗层（257x257 单块）的障碍像素在 PNG 顶部右侧，颜色为占据色。
  const auto& overview = second["levels"].back()["tiles"][0];
  ASSERT_EQ(second["levels"].back()["tiles"].size(), 1u);
  EXPECT_EQ(overview["width"].get<int>(), 257);
  const auto overview_png = store.tile_png(overview["key"].get<std::string>());
  ASSERT_TRUE(overview_png.has_value());
  DecodedPng overview_image;
  ASSERT_TRUE(overview_image.read(*overview_png));
  EXPECT_EQ(overview_image.width, 257u);
  EXPECT_EQ(overview_image.height, 257u);
  EXPECT_EQ(overview_image.pixel(overview_image.width - 1, 0), kOccupied);

  // 快照保持 int8 数据。
  const nav_web::MapSnapshot snapshot = store.snapshot();
  EXPECT_EQ(snapshot.meta.version, 2u);
  ASSERT_EQ(snapshot.data.size(), static_cast<std::size_t>(kSize) * kSize);
  EXPECT_EQ(snapshot.data[static_cast<std::size_t>(kSize) * kSize - 1], 100);
}

TEST(MapStoreManifest, EmptyFlagAndFrameIdFallback) {
  nav_web::MapStore store;
  std::vector<std::int8_t> unknown(40 * 40, -1);
  store.update(40, 40, 0.05, 0.0, 0.0, "", unknown);

  nav_web::Json manifest = store.manifest();
  EXPECT_EQ(manifest["frame_id"].get<std::string>(), "map");
  ASSERT_EQ(manifest["levels"].size(), 1u);
  const auto& tiles = manifest["levels"][0]["tiles"];
  ASSERT_EQ(tiles.size(), 1u);
  EXPECT_TRUE(tiles[0]["empty"].get<bool>());

  DecodedPng decoded;
  const auto png = store.tile_png(tiles[0]["key"].get<std::string>());
  ASSERT_TRUE(png.has_value());
  ASSERT_TRUE(decoded.read(*png));
  EXPECT_EQ(decoded.pixel(0, 0), kUnknown);
  EXPECT_EQ(decoded.pixel(39, 39), kUnknown);

  std::vector<std::int8_t> mixed(40 * 40, -1);
  mixed[0] = 0;
  store.update(40, 40, 0.05, 0.0, 0.0, "map", mixed);
  manifest = store.manifest();
  EXPECT_FALSE(manifest["levels"][0]["tiles"][0]["empty"].get<bool>());

  // 未知 key 返回 nullopt。
  EXPECT_FALSE(store.tile_png("no/such/key").has_value());
}

TEST(MapStoreManifest, VerticalCoordinatesAndGeometryInvalidation) {
  nav_web::MapStore store;
  // 行 0 是底部：[100, 0]；行 1 是顶部：[0, 0]。
  const std::vector<std::int8_t> grid = {100, 0, 0, 0};
  store.update(2, 2, 0.1, 0.0, 0.0, "map", grid);

  const nav_web::Json manifest = store.manifest();
  ASSERT_EQ(manifest["levels"].size(), 1u);
  ASSERT_EQ(manifest["levels"][0]["tiles"].size(), 1u);
  const std::string key = manifest["levels"][0]["tiles"][0]["key"].get<std::string>();

  const auto png = store.tile_png(key);
  ASSERT_TRUE(png.has_value());
  DecodedPng image;
  ASSERT_TRUE(image.read(*png));
  EXPECT_EQ(image.width, 2u);
  EXPECT_EQ(image.height, 2u);
  EXPECT_EQ(image.pixel(0, 0), kFree);      // PNG 行 0 = 栅格行 1
  EXPECT_EQ(image.pixel(0, 1), kOccupied);  // PNG 行 1 = 栅格行 0

  // 几何（origin）变化 -> key 变化。
  store.update(2, 2, 0.1, 1.0, 0.0, "map", grid);
  const nav_web::Json moved = store.manifest();
  EXPECT_NE(moved["levels"][0]["tiles"][0]["key"].get<std::string>(), key);
  // 旧 key 已随分块清单失效。
  EXPECT_FALSE(store.tile_png(key).has_value());
}

TEST(MapStoreManifest, MetaAndWholeMapPngVersions) {
  nav_web::MapStore store;
  EXPECT_EQ(store.meta()["version"].get<std::uint64_t>(), 0u);
  EXPECT_FALSE(store.meta()["ready"].get<bool>());
  EXPECT_EQ(store.meta()["frame_id"].get<std::string>(), "map");

  const auto [empty_version, empty_png] = store.png();
  EXPECT_EQ(empty_version, 0u);
  EXPECT_FALSE(empty_png.has_value());

  std::vector<std::int8_t> grid(40 * 40, 0);
  store.update(40, 40, 0.05, 1.5, 2.5, "odom", grid);
  const nav_web::Json meta1 = store.meta();
  EXPECT_EQ(meta1["version"].get<std::uint64_t>(), 1u);
  EXPECT_EQ(meta1["width"].get<int>(), 40);
  EXPECT_EQ(meta1["height"].get<int>(), 40);
  EXPECT_DOUBLE_EQ(meta1["resolution"].get<double>(), 0.05);
  EXPECT_DOUBLE_EQ(meta1["origin_x"].get<double>(), 1.5);
  EXPECT_DOUBLE_EQ(meta1["origin_y"].get<double>(), 2.5);
  EXPECT_EQ(meta1["frame_id"].get<std::string>(), "odom");
  EXPECT_TRUE(meta1["ready"].get<bool>());

  const auto [version1, png1] = store.png();
  EXPECT_EQ(version1, 1u);
  ASSERT_TRUE(png1.has_value());
  const std::string first_bytes = *png1;

  // 同一 version 复用整图 PNG。
  const auto [version1_again, png1_again] = store.png();
  EXPECT_EQ(version1_again, 1u);
  ASSERT_TRUE(png1_again.has_value());
  EXPECT_EQ(*png1_again, first_bytes);

  grid[0] = 100;
  store.update(40, 40, 0.05, 1.5, 2.5, "odom", grid);
  EXPECT_EQ(store.meta()["version"].get<std::uint64_t>(), 2u);

  const auto [version2, png2] = store.png();
  EXPECT_EQ(version2, 2u);
  ASSERT_TRUE(png2.has_value());
  EXPECT_NE(*png2, first_bytes);

  // 非法数据（尺寸不匹配）被忽略，version 不变。
  const std::vector<std::int8_t> too_small(3, 0);
  store.update(40, 40, 0.05, 1.5, 2.5, "odom", too_small);
  EXPECT_EQ(store.meta()["version"].get<std::uint64_t>(), 2u);
  store.update(0, 40, 0.05, 1.5, 2.5, "odom", grid);
  EXPECT_EQ(store.meta()["version"].get<std::uint64_t>(), 2u);
  EXPECT_EQ(store.snapshot().meta.version, 2u);
}
