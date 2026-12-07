#include "nav_web/png.hpp"

#include <png.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace nav_web {
namespace {

constexpr std::size_t kPaletteSize = 256;
constexpr int kCostMin = 1;
constexpr int kCostMax = 49;
constexpr int kOccupiedThreshold = 50;

/** 与 Python `_render` 的调色板完全一致：前 52 项有效，其余补黑到 256 项。 */
std::array<png_color, kPaletteSize> make_palette() {
  std::array<png_color, kPaletteSize> palette{};

  const int unknown[3] = {34, 41, 51};
  const int free_color[3] = {232, 237, 243};
  const int occupied[3] = {16, 20, 26};
  const int low[3] = {196, 205, 216};
  const int mid[3] = {120, 132, 148};

  palette[0].red = static_cast<png_byte>(unknown[0]);
  palette[0].green = static_cast<png_byte>(unknown[1]);
  palette[0].blue = static_cast<png_byte>(unknown[2]);
  palette[1].red = static_cast<png_byte>(free_color[0]);
  palette[1].green = static_cast<png_byte>(free_color[1]);
  palette[1].blue = static_cast<png_byte>(free_color[2]);
  palette[2].red = static_cast<png_byte>(occupied[0]);
  palette[2].green = static_cast<png_byte>(occupied[1]);
  palette[2].blue = static_cast<png_byte>(occupied[2]);

  // index 3..51 <-> cost 1..49：LOW -> MID 线性插值，与 Python 的 int() 截断一致。
  for (int value = kCostMin; value <= kCostMax; ++value) {
    png_color& color = palette[static_cast<std::size_t>(value) + 2];
    const int channels[3] = {
        static_cast<int>(low[0] + (mid[0] - low[0]) * value / 49.0),
        static_cast<int>(low[1] + (mid[1] - low[1]) * value / 49.0),
        static_cast<int>(low[2] + (mid[2] - low[2]) * value / 49.0),
    };
    color.red = static_cast<png_byte>(channels[0]);
    color.green = static_cast<png_byte>(channels[1]);
    color.blue = static_cast<png_byte>(channels[2]);
  }
  return palette;
}

/** 调色板索引：未知 0、空闲 1、占据 2、代价 1..49 -> 3..51。 */
png_byte palette_index(long value) {
  if (value < 0) {
    return 0;
  }
  if (value >= kOccupiedThreshold) {
    return 2;
  }
  if (value == 0) {
    return 1;
  }
  return static_cast<png_byte>(value + 2);
}

void write_to_string(png_structp png_ptr, png_bytep data, png_size_t length) {
  auto* output = static_cast<std::string*>(png_get_io_ptr(png_ptr));
  output->append(reinterpret_cast<const char*>(data), static_cast<std::size_t>(length));
}

void flush_string(png_structp /*png_ptr*/) {}

template <typename T>
std::string render_impl(const T* values, std::size_t width, std::size_t height) {
  if (values == nullptr || width == 0 || height == 0) {
    throw std::runtime_error("render_png: empty raster (nullptr or zero size)");
  }
  if (width > std::numeric_limits<std::size_t>::max() / height) {
    throw std::runtime_error("render_png: raster size overflows size_t");
  }
  if (width > std::numeric_limits<png_uint_32>::max() ||
      height > std::numeric_limits<png_uint_32>::max()) {
    throw std::runtime_error("render_png: raster exceeds PNG dimension limit");
  }

  const std::size_t pixel_count = width * height;
  std::vector<png_byte> indices(pixel_count);
  for (std::size_t y = 0; y < height; ++y) {
    const T* src = values + y * width;
    png_byte* dst = indices.data() + y * width;
    for (std::size_t x = 0; x < width; ++x) {
      dst[x] = palette_index(static_cast<long>(src[x]));
    }
  }

  // ROS 栅格行 0 在底部，PNG 行 0 在顶部：输出时用反向行指针翻一次。
  std::vector<png_bytep> rows(height);
  for (std::size_t y = 0; y < height; ++y) {
    rows[y] = indices.data() + (height - 1 - y) * width;
  }

  const std::array<png_color, kPaletteSize> palette = make_palette();
  std::string output;
  output.reserve(pixel_count / 2 + 1024);

  png_structp png_ptr =
      png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
  if (png_ptr == nullptr) {
    throw std::runtime_error("render_png: png_create_write_struct failed");
  }
  png_infop info_ptr = png_create_info_struct(png_ptr);
  if (info_ptr == nullptr) {
    png_destroy_write_struct(&png_ptr, nullptr);
    throw std::runtime_error("render_png: png_create_info_struct failed");
  }

  if (setjmp(png_jmpbuf(png_ptr)) != 0) {
    // 所有 C++ 对象都在 setjmp 之前构造，长跳转不会跳过析构。
    png_destroy_write_struct(&png_ptr, &info_ptr);
    throw std::runtime_error("render_png: libpng failed to encode PNG");
  }

  png_set_write_fn(png_ptr, &output, write_to_string, flush_string);
  png_set_IHDR(png_ptr, info_ptr, static_cast<png_uint_32>(width),
               static_cast<png_uint_32>(height), 8, PNG_COLOR_TYPE_PALETTE,
               PNG_INTERLACE_NONE, PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
  png_set_PLTE(png_ptr, info_ptr, palette.data(), static_cast<int>(kPaletteSize));
  png_set_compression_level(png_ptr, 3);
  png_set_filter(png_ptr, 0, PNG_FILTER_NONE);
  png_write_info(png_ptr, info_ptr);
  png_write_image(png_ptr, rows.data());
  png_write_end(png_ptr, nullptr);
  png_destroy_write_struct(&png_ptr, &info_ptr);

  return output;
}

}  // namespace

std::string render_png(const std::int16_t* values, std::size_t width, std::size_t height) {
  return render_impl(values, width, height);
}

std::string render_png_i8(const std::int8_t* values, std::size_t width, std::size_t height) {
  return render_impl(values, width, height);
}

}  // namespace nav_web
