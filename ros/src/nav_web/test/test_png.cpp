#include <gtest/gtest.h>
#include <png.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav_web/png.hpp"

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

/** 用系统 libpng 读回内存 PNG，并展开为 RGB 便于逐像素断言。 */
struct DecodedPng {
  png_uint_32 width{0};
  png_uint_32 height{0};
  int bit_depth{0};
  int color_type{-1};
  std::vector<std::array<png_byte, 3>> palette;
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
    bit_depth = parsed_depth;
    color_type = parsed_color_type;

    png_colorp entries = nullptr;
    int entry_count = 0;
    palette.clear();
    if (png_get_PLTE(png_ptr, info_ptr, &entries, &entry_count) != 0 && entries != nullptr) {
      palette.reserve(static_cast<std::size_t>(entry_count));
      for (int index = 0; index < entry_count; ++index) {
        palette.push_back(std::array<png_byte, 3>{entries[index].red, entries[index].green,
                                                  entries[index].blue});
      }
    }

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
constexpr std::array<png_byte, 3> kMid{120, 132, 148};
constexpr std::array<png_byte, 3> kCost1{194, 203, 214};
constexpr std::array<png_byte, 3> kBlack{0, 0, 0};

bool has_png_signature(const std::string& bytes) {
  static const unsigned char kSignature[8] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1A, '\n'};
  return bytes.size() >= 8 && std::memcmp(bytes.data(), kSignature, 8) == 0;
}

}  // namespace

TEST(PngRender, PaletteAndVerticalFlip) {
  // 行 0 是 ROS 底部；最后一行（1,49,50,100）在 PNG 顶部。
  const std::int8_t values[12] = {
      -1, 0,   1,  49,   // 输入第 0 行（底部）
      50, 100, -1, 0,    // 中间行
      1,  49,  50, 100,  // 输入最后一行（顶部）
  };

  const std::string png = nav_web::render_png_i8(values, 4, 3);
  ASSERT_FALSE(png.empty());
  EXPECT_TRUE(has_png_signature(png));

  DecodedPng image;
  ASSERT_TRUE(image.read(png));
  EXPECT_EQ(image.width, 4u);
  EXPECT_EQ(image.height, 3u);
  EXPECT_EQ(image.color_type, PNG_COLOR_TYPE_PALETTE);
  EXPECT_EQ(image.bit_depth, 8);

  ASSERT_GE(image.palette.size(), 52u);
  EXPECT_EQ(image.palette[0], kUnknown);
  EXPECT_EQ(image.palette[1], kFree);
  EXPECT_EQ(image.palette[2], kOccupied);
  EXPECT_EQ(image.palette[3], kCost1);   // cost 1 -> LOW 起点的截断值
  EXPECT_EQ(image.palette[51], kMid);    // cost 49 -> MID
  EXPECT_EQ(image.palette[52], kBlack);  // 其余补黑

  // PNG 第 0 行 = 输入最后一行。
  EXPECT_EQ(image.pixel(0, 0), kCost1);    // 1
  EXPECT_EQ(image.pixel(1, 0), kMid);      // 49
  EXPECT_EQ(image.pixel(2, 0), kOccupied); // 50
  EXPECT_EQ(image.pixel(3, 0), kOccupied); // 100

  // PNG 第 1 行 = 输入中间行。
  EXPECT_EQ(image.pixel(0, 1), kOccupied); // 50
  EXPECT_EQ(image.pixel(1, 1), kOccupied); // 100
  EXPECT_EQ(image.pixel(2, 1), kUnknown);  // -1
  EXPECT_EQ(image.pixel(3, 1), kFree);     // 0

  // PNG 第 2 行 = 输入第 0 行。
  EXPECT_EQ(image.pixel(0, 2), kUnknown);
  EXPECT_EQ(image.pixel(1, 2), kFree);
  EXPECT_EQ(image.pixel(2, 2), kCost1);
  EXPECT_EQ(image.pixel(3, 2), kMid);
}

TEST(PngRender, Int16OverloadAndSinglePixel) {
  const std::int16_t values[2] = {49, 50};
  const std::string png = nav_web::render_png(values, 2, 1);
  DecodedPng image;
  ASSERT_TRUE(image.read(png));
  EXPECT_EQ(image.width, 2u);
  EXPECT_EQ(image.height, 1u);
  EXPECT_EQ(image.pixel(0, 0), kMid);
  EXPECT_EQ(image.pixel(1, 0), kOccupied);

  const std::int8_t unknown = -1;
  const std::string single = nav_web::render_png_i8(&unknown, 1, 1);
  DecodedPng one;
  ASSERT_TRUE(one.read(single));
  EXPECT_EQ(one.width, 1u);
  EXPECT_EQ(one.height, 1u);
  EXPECT_EQ(one.pixel(0, 0), kUnknown);
}

TEST(PngRender, RejectsEmptyRaster) {
  const std::int8_t value = 0;
  EXPECT_THROW(nav_web::render_png_i8(nullptr, 0, 0), std::runtime_error);
  EXPECT_THROW(nav_web::render_png_i8(nullptr, 1, 1), std::runtime_error);
  EXPECT_THROW(nav_web::render_png_i8(&value, 0, 1), std::runtime_error);
  EXPECT_THROW(nav_web::render_png_i8(&value, 1, 0), std::runtime_error);
  EXPECT_THROW(nav_web::render_png(nullptr, 2, 2), std::runtime_error);
}
