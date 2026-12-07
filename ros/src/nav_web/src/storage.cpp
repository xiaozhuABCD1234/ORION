#include "nav_web/storage.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <mutex>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include <sys/stat.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>
#include <zip.h>

#include "nav_web/errors.hpp"
#include "nav_web/png.hpp"

namespace nav_web {
namespace {

namespace fs = std::filesystem;

// 这些函数只读写文件系统；一把静态互斥量串行化即可（Python 版同样由 GIL 串行）。
std::mutex& storage_mutex() {
  static std::mutex mutex;
  return mutex;
}

constexpr const char* kInvalidMapName =
    "地图名称限 1-64 个字符，可用中文、字母、数字、空格、_ 和 -";
constexpr const char* kMapYamlMissing = "地图 YAML 不存在";
constexpr const char* kMapYamlParseError = "地图 YAML 解析失败";
constexpr const char* kMapYamlResolutionInvalid = "地图 YAML 的 resolution 不是标量";
constexpr const char* kMapYamlOriginInvalid = "地图 YAML 的 origin 不是列表或标量";
constexpr const char* kMapPgmMissing = "地图 PGM 不存在";
constexpr const char* kInvalidImagePath = "地图 YAML 的图像路径无效";
constexpr const char* kIncompleteImageData = "地图 PGM 图像数据不完整";

/** 与 Python str.strip() 对齐的 ASCII 空白集合。 */
constexpr std::string_view kWhitespace = " \t\r\n\v\f";

std::string_view trim_view(std::string_view text) {
  const std::size_t first = text.find_first_not_of(kWhitespace);
  if (first == std::string_view::npos) {
    return {};
  }
  const std::size_t last = text.find_last_not_of(kWhitespace);
  return text.substr(first, last - first + 1);
}

std::string trim(std::string_view text) { return std::string(trim_view(text)); }

/** Python str.strip(chars)：两端去掉任意属于 chars 的字符。 */
std::string_view trim_chars_view(std::string_view text, std::string_view chars) {
  const std::size_t first = text.find_first_not_of(chars);
  if (first == std::string_view::npos) {
    return {};
  }
  const std::size_t last = text.find_last_not_of(chars);
  return text.substr(first, last - first + 1);
}

std::string trim_chars(std::string_view text, std::string_view chars) {
  return std::string(trim_chars_view(text, chars));
}

std::string join_lines(const std::vector<std::string>& lines) {
  std::string text;
  for (const auto& line : lines) {
    text += line;
    text += '\n';
  }
  return text;
}

/** Python str.splitlines() 的常见语义（\r\n、\r、\n）。 */
std::vector<std::string> split_lines(const std::string& text) {
  std::string normalized;
  normalized.reserve(text.size());
  for (std::size_t i = 0; i < text.size(); ++i) {
    const char c = text[i];
    if (c == '\r') {
      if (i + 1 < text.size() && text[i + 1] == '\n') {
        ++i;
      }
      normalized += '\n';
    } else {
      normalized += c;
    }
  }
  std::vector<std::string> lines;
  std::string current;
  for (const char c : normalized) {
    if (c == '\n') {
      lines.push_back(current);
      current.clear();
    } else {
      current += c;
    }
  }
  if (!normalized.empty() && normalized.back() != '\n') {
    lines.push_back(current);
  }
  return lines;
}

/** 解析整个字符串为浮点（Python float() 语义，含 inf/nan 拼写）。 */
bool parse_double(std::string_view text, double& value) {
  if (text.empty()) {
    return false;
  }
  std::string buffer(text);
  char* end = nullptr;
  const double parsed = std::strtod(buffer.c_str(), &end);
  if (end == buffer.c_str()) {
    return false;
  }
  while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n' || *end == '\v' ||
         *end == '\f') {
    ++end;
  }
  if (*end != '\0') {
    return false;
  }
  value = parsed;
  return true;
}

/** Python int(bytes) 的常见语义：可选正负号 + 十进制数字，必须整串消费。 */
bool parse_int(std::string_view text, long long& value) {
  if (text.empty()) {
    return false;
  }
  std::size_t position = 0;
  bool negative = false;
  if (text[position] == '+' || text[position] == '-') {
    negative = text[position] == '-';
    ++position;
  }
  if (position >= text.size()) {
    return false;
  }
  unsigned long long magnitude = 0;
  for (; position < text.size(); ++position) {
    const char c = text[position];
    if (c < '0' || c > '9') {
      return false;
    }
    magnitude = magnitude * 10U + static_cast<unsigned long long>(c - '0');
    if (magnitude > (1ULL << 40)) {
      return false;
    }
  }
  value = negative ? -static_cast<long long>(magnitude) : static_cast<long long>(magnitude);
  return true;
}

/** 解码 UTF-8 并返回码点；非法 UTF-8 返回 false。 */
bool decode_utf8(std::string_view text, std::vector<char32_t>& codepoints) {
  std::size_t position = 0;
  while (position < text.size()) {
    const auto lead = static_cast<unsigned char>(text[position]);
    char32_t codepoint = 0;
    std::size_t extra = 0;
    if (lead < 0x80) {
      codepoint = lead;
    } else if ((lead & 0xE0) == 0xC0) {
      codepoint = lead & 0x1F;
      extra = 1;
    } else if ((lead & 0xF0) == 0xE0) {
      codepoint = lead & 0x0F;
      extra = 2;
    } else if ((lead & 0xF8) == 0xF0) {
      codepoint = lead & 0x07;
      extra = 3;
    } else {
      return false;
    }
    if (position + extra >= text.size()) {
      return false;
    }
    for (std::size_t offset = 1; offset <= extra; ++offset) {
      const auto continuation = static_cast<unsigned char>(text[position + offset]);
      if ((continuation & 0xC0) != 0x80) {
        return false;
      }
      codepoint = (codepoint << 6) | (continuation & 0x3F);
    }
    if ((extra == 1 && codepoint < 0x80) || (extra == 2 && codepoint < 0x800) ||
        (extra == 3 && codepoint < 0x10000)) {
      return false;
    }
    if (codepoint > 0x10FFFF || (codepoint >= 0xD800 && codepoint <= 0xDFFF)) {
      return false;
    }
    codepoints.push_back(codepoint);
    position += extra + 1;
  }
  return true;
}

bool is_map_name_codepoint(char32_t codepoint) {
  if (codepoint == U' ' || codepoint == U'_' || codepoint == U'-') {
    return true;
  }
  if (codepoint >= U'0' && codepoint <= U'9') {
    return true;
  }
  if (codepoint >= U'A' && codepoint <= U'Z') {
    return true;
  }
  if (codepoint >= U'a' && codepoint <= U'z') {
    return true;
  }
  return codepoint >= 0x4E00 && codepoint <= 0x9FFF;  // CJK 统一表意文字
}

std::string safe_map_name_impl(const std::string& raw_name) {
  const std::string name = trim(raw_name);
  std::vector<char32_t> codepoints;
  if (!decode_utf8(name, codepoints) || codepoints.empty() || codepoints.size() > 64) {
    throw bad_request(kInvalidMapName);
  }
  for (const char32_t codepoint : codepoints) {
    if (!is_map_name_codepoint(codepoint)) {
      throw bad_request(kInvalidMapName);
    }
  }
  if (name == "." || name == "..") {
    throw bad_request(kInvalidMapName);
  }
  return name;
}

bool is_pgm_whitespace(unsigned char c) {
  return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\v' || c == '\f';
}

struct PgmHeader {
  int width{0};
  int height{0};
  std::size_t offset{0};  // 首像素在文件中的偏移
};

/** 解析 P5 PGM 头；失败抛 std::runtime_error（对齐 Python ValueError）。 */
PgmHeader read_pgm_header(std::string_view data) {
  std::size_t position = 0;
  std::array<std::string_view, 4> tokens{};
  for (auto& token : tokens) {
    while (position < data.size()) {
      const auto c = static_cast<unsigned char>(data[position]);
      if (is_pgm_whitespace(c)) {
        ++position;
      } else if (c == '#') {
        const std::size_t newline = data.find('\n', position);
        if (newline == std::string_view::npos) {
          throw std::runtime_error("PGM header comment is incomplete");
        }
        position = newline + 1;
      } else {
        break;
      }
    }
    const std::size_t start = position;
    while (position < data.size()) {
      const auto c = static_cast<unsigned char>(data[position]);
      if (is_pgm_whitespace(c) || c == '#') {
        break;
      }
      ++position;
    }
    if (start == position) {
      throw std::runtime_error("PGM header is incomplete");
    }
    token = data.substr(start, position - start);
  }
  if (tokens[0] != "P5") {
    throw std::runtime_error("only binary P5 PGM maps are supported");
  }
  long long width = 0;
  long long height = 0;
  long long max_value = 0;
  if (!parse_int(tokens[1], width) || !parse_int(tokens[2], height) ||
      !parse_int(tokens[3], max_value)) {
    throw std::runtime_error("unsupported PGM dimensions or pixel depth");
  }
  if (width < 1 || height < 1 || max_value != 255) {
    throw std::runtime_error("unsupported PGM dimensions or pixel depth");
  }
  if (position >= data.size() || !is_pgm_whitespace(static_cast<unsigned char>(data[position]))) {
    throw std::runtime_error("PGM header has no image-data separator");
  }
  if (position + 1 < data.size() && data[position] == '\r' && data[position + 1] == '\n') {
    position += 2;
  } else {
    position += 1;
  }
  PgmHeader header;
  header.width = static_cast<int>(width);
  header.height = static_cast<int>(height);
  header.offset = position;
  return header;
}

std::string format_time(std::time_t stamp, const char* format) {
  std::tm broken_down{};
  localtime_r(&stamp, &broken_down);
  char buffer[64] = {0};
  std::strftime(buffer, sizeof(buffer), format, &broken_down);
  return std::string(buffer);
}

std::string format_now(const char* format) { return format_time(std::time(nullptr), format); }

struct FileStat {
  std::uint64_t size{0};
  std::time_t mtime{0};
  bool ok{false};
};

FileStat stat_file(const fs::path& path) {
  FileStat result;
  struct stat info {};
  if (::stat(path.c_str(), &info) != 0) {
    return result;
  }
  result.size = static_cast<std::uint64_t>(info.st_size);
  result.mtime = info.st_mtime;
  result.ok = true;
  return result;
}

fs::path resolve_directory(const std::string& directory) {
  std::error_code error;
  const fs::path resolved = fs::weakly_canonical(fs::path(directory), error);
  if (error) {
    return fs::path(directory);
  }
  return resolved;
}

bool path_exists(const fs::path& path) {
  std::error_code error;
  return fs::exists(path, error);
}

struct MapFiles {
  std::string name;
  fs::path yaml_path;
  fs::path image_path;
  MapInfo info;
};

/** 地图 YAML 中本服务关心的字段（其余键如 negate/thresholds 原样忽略）。 */
struct MapYamlFields {
  std::string image_name;
  double resolution{0.0};
  std::array<double, 3> origin{0.0, 0.0, 0.0};
};

/** 旧实现（Python float()）的数值转换失败文案，保持逐字节一致。 */
ApiError float_conversion_error(const std::string& text) {
  return bad_request("could not convert string to float: '" + text + "'");
}

/** 旧格式容错：origin 写成 "[a, b, c]" / "a, b, c" 标量时按逗号拆分。 */
std::array<double, 3> parse_origin_scalar(const std::string& text) {
  std::array<double, 3> origin{0.0, 0.0, 0.0};
  const std::string inner = trim_chars(text, "[]");
  std::size_t start = 0;
  std::size_t index = 0;
  while (true) {
    const std::size_t comma = inner.find(',', start);
    const std::string part = trim(std::string_view(inner).substr(
        start, comma == std::string::npos ? std::string::npos : comma - start));
    double number = 0.0;
    if (!parse_double(part, number)) {
      throw float_conversion_error(part);
    }
    if (index < origin.size()) {
      origin[index] = number;
    }
    ++index;
    if (comma == std::string::npos) {
      break;
    }
    start = comma + 1;
  }
  return origin;
}

/** origin 支持 YAML 列表（含多行），也容忍旧格式的标量写法。 */
std::array<double, 3> parse_origin(const YAML::Node& node) {
  if (node.IsSequence()) {
    if (node.size() == 0) {
      throw float_conversion_error("");  // 旧实现：origin: [] 报 float('')
    }
    std::array<double, 3> origin{0.0, 0.0, 0.0};
    std::size_t index = 0;
    for (const auto& item : node) {
      if (!item.IsScalar()) {
        throw bad_request(kMapYamlOriginInvalid);
      }
      const std::string text = trim(item.Scalar());
      double number = 0.0;
      if (!parse_double(text, number)) {
        throw float_conversion_error(text);  // 与旧实现一致：多余元素也会逐个校验
      }
      if (index < origin.size()) {
        origin[index] = number;
      }
      ++index;
    }
    return origin;
  }
  if (node.IsNull()) {
    throw float_conversion_error("");  // 旧实现：`origin:` 空值报 float('')
  }
  if (!node.IsScalar()) {
    throw bad_request(kMapYamlOriginInvalid);
  }
  return parse_origin_scalar(trim(node.Scalar()));
}

/**
 * 用 yaml-cpp 解析地图 YAML 的 image/resolution/origin。
 *
 * 错误分类保持旧实现的语义与文案：YAML 读不到 -> 404；语法错误 / 数值无法
 * 转换 / 图像路径非法 -> 400。空文件与非映射根节点沿用旧实现的容错：
 * image 默认 "<name>.pgm"，resolution/origin 取默认值。
 */
MapYamlFields parse_map_yaml(const fs::path& yaml_path, const std::string& default_image) {
  MapYamlFields fields;
  fields.image_name = default_image;

  YAML::Node root;
  try {
    root = YAML::LoadFile(yaml_path.string());
  } catch (const YAML::BadFile&) {
    throw not_found_api(kMapYamlMissing);
  } catch (const YAML::ParserException& error) {
    throw bad_request(std::string(kMapYamlParseError) + ": " + error.what());
  } catch (const YAML::Exception& error) {
    throw bad_request(std::string(kMapYamlParseError) + ": " + error.what());
  }

  if (!root.IsMap()) {
    return fields;
  }

  if (const YAML::Node image = root["image"]) {
    if (!image.IsScalar()) {
      throw bad_request(kInvalidImagePath);
    }
    // yaml-cpp 已经去掉了标量两侧的引号；再 trim 一次兼容手写文件的空格。
    fields.image_name = trim(image.Scalar());
  }

  if (const YAML::Node resolution = root["resolution"]) {
    if (resolution.IsNull()) {
      throw float_conversion_error("");  // 旧实现：`resolution:` 空值报 float('')
    }
    if (!resolution.IsScalar()) {
      throw bad_request(kMapYamlResolutionInvalid);
    }
    const std::string text = trim(resolution.Scalar());
    if (!parse_double(text, fields.resolution)) {
      throw float_conversion_error(text);
    }
  }

  if (const YAML::Node origin = root["origin"]) {
    fields.origin = parse_origin(origin);
  }

  return fields;
}

/** 对齐 Python `_map_files`：不存在抛 404，内容非法抛 400。 */
MapFiles map_files_impl(const std::string& directory, const std::string& raw_name) {
  const std::string name = safe_map_name_impl(raw_name);
  const fs::path root = resolve_directory(directory);
  const fs::path yaml_path = root / (name + ".yaml");
  std::error_code error;
  if (fs::is_symlink(yaml_path, error) || !fs::is_regular_file(yaml_path, error)) {
    throw not_found_api(kMapYamlMissing);
  }

  const MapYamlFields fields = parse_map_yaml(yaml_path, name + ".pgm");
  const std::string& image_name = fields.image_name;
  const double resolution = fields.resolution;
  const std::array<double, 3>& origin = fields.origin;

  if (image_name.empty() || image_name.find('/') != std::string::npos) {
    throw bad_request(kInvalidImagePath);
  }
  std::string lowered = image_name;
  std::transform(lowered.begin(), lowered.end(), lowered.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  if (lowered.size() < 4 || lowered.compare(lowered.size() - 4, 4, ".pgm") != 0) {
    throw bad_request(kInvalidImagePath);
  }

  const fs::path image_path = root / image_name;
  if (fs::is_symlink(image_path, error) || !fs::is_regular_file(image_path, error)) {
    throw not_found_api(kMapPgmMissing);
  }

  std::string head;
  {
    std::ifstream image_handle(image_path, std::ios::binary);
    if (!image_handle) {
      throw not_found_api(kMapPgmMissing);
    }
    head.resize(4096);
    image_handle.read(head.data(), static_cast<std::streamsize>(head.size()));
    head.resize(static_cast<std::size_t>(image_handle.gcount()));
  }
  PgmHeader header;
  try {
    header = read_pgm_header(head);
  } catch (const std::exception& error) {
    throw bad_request(error.what());
  }

  const FileStat yaml_stat = stat_file(yaml_path);
  const FileStat image_stat = stat_file(image_path);
  MapInfo info;
  info.name = name;
  info.image = image_name;
  info.width = header.width;
  info.height = header.height;
  info.resolution = resolution;
  info.origin = origin;
  info.bytes = yaml_stat.size + image_stat.size;
  info.modified = format_time(yaml_stat.mtime, "%Y-%m-%d %H:%M");

  MapFiles files;
  files.name = name;
  files.yaml_path = yaml_path;
  files.image_path = image_path;
  files.info = std::move(info);
  return files;
}

std::string read_binary_file(const fs::path& path) {
  std::ifstream handle(path, std::ios::binary);
  if (!handle) {
    throw ApiError(500, "读取文件失败: " + path.string());
  }
  std::string data((std::istreambuf_iterator<char>(handle)), std::istreambuf_iterator<char>());
  if (handle.bad()) {
    throw ApiError(500, "读取文件失败: " + path.string());
  }
  return data;
}

void write_binary_file(const fs::path& path, std::string_view data, const char* failure_message) {
  std::ofstream handle(path, std::ios::binary | std::ios::trunc);
  if (!handle) {
    throw ApiError(500, failure_message);
  }
  handle.write(data.data(), static_cast<std::streamsize>(data.size()));
  if (!handle) {
    throw ApiError(500, failure_message);
  }
}

/** 临时文件：libzip 只能按路径写归档；成功、失败都保证删除。 */
class TempFile {
 public:
  TempFile() {
    std::error_code error;
    const fs::path directory = fs::temp_directory_path(error);
    if (error) {
      throw ApiError(500, "地图打包失败: 无法定位临时目录");
    }
    std::string pattern = (directory / "nav_web_zip_XXXXXX").string();
    std::vector<char> buffer(pattern.begin(), pattern.end());
    buffer.push_back('\0');
    const int handle = ::mkstemp(buffer.data());
    if (handle < 0) {
      throw ApiError(500, "地图打包失败: 无法创建临时文件");
    }
    ::close(handle);
    path_ = buffer.data();
  }

  ~TempFile() {
    std::error_code error;
    fs::remove(path_, error);
  }

  TempFile(const TempFile&) = delete;
  TempFile& operator=(const TempFile&) = delete;

  const fs::path& path() const { return path_; }

 private:
  fs::path path_;
};

std::string zip_error_message(int code) {
  zip_error_t error;
  zip_error_init_with_code(&error, code);
  std::string message = zip_error_strerror(&error);
  zip_error_fini(&error);
  return message;
}

/**
 * 用 libzip 打包：deflate 压缩，ZIP64 由库在偏移超过 4 GiB 时自动升级，
 * 文件名按 UTF-8 标记。源文件直接由 libzip 从磁盘流式读取并压缩，
 * 不再把整张 PGM 读进内存后手拼本地头/中央目录。
 */
std::string make_zip_archive(const std::vector<fs::path>& files) {
  if (files.empty()) {
    throw ApiError(500, "地图打包失败: 没有可打包的文件");
  }

  const TempFile temporary;
  int error_code = 0;
  zip_t* archive = zip_open(temporary.path().c_str(), ZIP_CREATE | ZIP_TRUNCATE, &error_code);
  if (archive == nullptr) {
    throw ApiError(500, "地图打包失败: " + zip_error_message(error_code));
  }

  try {
    for (const fs::path& file : files) {
      const std::string path = file.string();
      zip_source_t* source = zip_source_file(archive, path.c_str(), 0, -1);
      if (source == nullptr) {
        throw ApiError(500, "地图打包失败: " + std::string(zip_strerror(archive)));
      }
      const std::string name = file.filename().string();
      const zip_int64_t index =
          zip_file_add(archive, name.c_str(), source, ZIP_FL_ENC_UTF_8);
      if (index < 0) {
        zip_source_free(source);
        throw ApiError(500, "地图打包失败: " + std::string(zip_strerror(archive)));
      }
      const int compressed = zip_set_file_compression(
          archive, static_cast<zip_uint64_t>(index), ZIP_CM_DEFLATE, 6);
      if (compressed < 0) {
        throw ApiError(500, "地图打包失败: " + std::string(zip_strerror(archive)));
      }
    }

    if (zip_close(archive) != 0) {
      const std::string message = zip_strerror(archive);
      zip_discard(archive);
      archive = nullptr;
      throw ApiError(500, "地图打包失败: " + message);
    }
    archive = nullptr;
  } catch (...) {
    if (archive != nullptr) {
      zip_discard(archive);
    }
    throw;
  }

  return read_binary_file(temporary.path());
}

}  // namespace

std::string safe_map_name(const std::string& name) {
  std::lock_guard<std::mutex> lock(storage_mutex());
  return safe_map_name_impl(name);
}

Json MapInfo::json() const {
  Json result = Json::object();
  result["name"] = name;
  result["image"] = image;
  result["width"] = width;
  result["height"] = height;
  result["resolution"] = resolution;
  result["origin"] = Json::array({origin[0], origin[1], origin[2]});
  result["bytes"] = bytes;
  result["modified"] = modified;
  return result;
}

std::vector<MapInfo> list_maps(const std::string& directory) {
  std::lock_guard<std::mutex> lock(storage_mutex());
  std::vector<MapInfo> result;
  std::error_code error;
  if (!fs::is_directory(directory, error)) {
    return result;
  }
  fs::directory_iterator iterator(directory, error);
  if (error) {
    return result;
  }
  for (const auto& entry : iterator) {
    const std::string filename = entry.path().filename().string();
    if (filename.size() <= 5 || filename.compare(filename.size() - 5, 5, ".yaml") != 0) {
      continue;
    }
    try {
      result.push_back(map_files_impl(directory, filename.substr(0, filename.size() - 5)).info);
    } catch (const std::exception&) {
      continue;  // 与 Python 一致：坏 YAML/PGM 静默忽略
    }
  }
  std::stable_sort(result.begin(), result.end(), [](const MapInfo& left, const MapInfo& right) {
    return left.modified > right.modified;
  });
  return result;
}

std::string map_preview_png(const std::string& directory, const std::string& name) {
  std::lock_guard<std::mutex> lock(storage_mutex());
  const MapFiles files = map_files_impl(directory, name);
  const std::string data = read_binary_file(files.image_path);
  PgmHeader header;
  try {
    header = read_pgm_header(data);
  } catch (const std::exception& error) {
    throw bad_request(error.what());
  }
  const std::size_t pixels =
      static_cast<std::size_t>(header.width) * static_cast<std::size_t>(header.height);
  if (header.offset > data.size() || pixels > data.size() - header.offset) {
    throw bad_request(kIncompleteImageData);
  }
  std::vector<std::int16_t> occupancy(pixels);
  const auto* gray = reinterpret_cast<const unsigned char*>(data.data()) + header.offset;
  for (std::size_t i = 0; i < pixels; ++i) {
    const unsigned char value = gray[i];
    occupancy[i] = value >= 240 ? 0 : (value <= 50 ? 100 : -1);
  }
  return render_png(occupancy.data(), static_cast<std::size_t>(header.width),
                    static_cast<std::size_t>(header.height));
}

std::string download_map_zip(const std::string& directory, const std::string& name) {
  std::lock_guard<std::mutex> lock(storage_mutex());
  const MapFiles files = map_files_impl(directory, name);
  return make_zip_archive({files.yaml_path, files.image_path});
}

Json rename_map(const std::string& directory, const std::string& old_name,
                const std::string& new_name) {
  std::lock_guard<std::mutex> lock(storage_mutex());
  const std::string source_name = safe_map_name_impl(old_name);
  const std::string target_name = safe_map_name_impl(new_name);
  if (source_name == target_name) {
    return Json{{"ok", true}, {"name", target_name}};
  }
  const MapFiles files = map_files_impl(directory, source_name);
  const fs::path root = resolve_directory(directory);
  const fs::path new_yaml = root / (target_name + ".yaml");
  const fs::path new_image = root / (target_name + ".pgm");
  if (path_exists(new_yaml) || path_exists(new_image)) {
    return Json{{"ok", false}, {"message", "该地图名称已存在"}};
  }

  const std::string yaml_text = read_binary_file(files.yaml_path);
  std::vector<std::string> lines = split_lines(yaml_text);
  bool image_updated = false;
  for (auto& line : lines) {
    const std::size_t separator = line.find(':');
    if (separator != std::string::npos &&
        trim(std::string_view(line).substr(0, separator)) == "image" && !image_updated) {
      line = "image: " + target_name + ".pgm";
      image_updated = true;
    }
  }
  if (!image_updated) {
    lines.insert(lines.begin(), "image: " + target_name + ".pgm");
  }

  const fs::path temp_yaml = fs::path(new_yaml.string() + ".tmp");
  write_binary_file(temp_yaml, join_lines(lines), "写入地图 YAML 失败");

  std::error_code error;
  fs::rename(files.image_path, new_image, error);
  if (error) {
    fs::remove(temp_yaml, error);
    throw ApiError(500, "重命名地图失败: " + error.message());
  }
  fs::rename(temp_yaml, new_yaml, error);
  if (error) {
    std::error_code rollback_error;
    fs::rename(new_image, files.image_path, rollback_error);
    fs::remove(temp_yaml, rollback_error);
    throw ApiError(500, "重命名地图失败: " + error.message());
  }
  fs::remove(files.yaml_path, error);
  if (error) {
    throw ApiError(500, "删除旧地图 YAML 失败: " + error.message());
  }
  return Json{{"ok", true}, {"name", target_name}};
}

Json delete_map(const std::string& directory, const std::string& name) {
  std::lock_guard<std::mutex> lock(storage_mutex());
  const MapFiles files = map_files_impl(directory, name);
  std::error_code error;
  fs::remove(files.yaml_path, error);
  if (error) {
    throw ApiError(500, "删除地图 YAML 失败: " + error.message());
  }
  fs::remove(files.image_path, error);
  if (error) {
    throw ApiError(500, "删除地图 PGM 失败: " + error.message());
  }
  return Json{{"ok", true}, {"name", files.name}};
}

Json save_map(const MapSnapshot& snapshot, const std::string& directory,
              const std::string& name) {
  std::lock_guard<std::mutex> lock(storage_mutex());
  if (!snapshot.meta.ready) {
    return Json{{"ok", false}, {"message", "地图尚未收到"}};
  }
  if (snapshot.data.empty() || snapshot.meta.width <= 0 || snapshot.meta.height <= 0 ||
      snapshot.data.size() != static_cast<std::size_t>(snapshot.meta.width) *
                                    static_cast<std::size_t>(snapshot.meta.height)) {
    return Json{{"ok", false}, {"message", "地图数据为空"}};
  }

  std::error_code error;
  fs::create_directories(directory, error);
  if (error) {
    throw ApiError(500, "创建地图目录失败: " + error.message());
  }

  std::string map_name;
  if (!name.empty()) {
    try {
      map_name = safe_map_name_impl(name);
    } catch (const ApiError& error_info) {
      return Json{{"ok", false}, {"message", error_info.what()}};
    }
  } else {
    const std::string base = "occ_" + format_now("%Y%m%d_%H%M%S");
    map_name = base;
    int suffix = 2;
    while (path_exists(fs::path(directory) / (map_name + ".yaml")) ||
           path_exists(fs::path(directory) / (map_name + ".pgm"))) {
      map_name = base + "_" + std::to_string(suffix);
      ++suffix;
    }
  }

  const fs::path prefix = fs::path(directory) / map_name;
  if (path_exists(fs::path(prefix.string() + ".yaml")) ||
      path_exists(fs::path(prefix.string() + ".pgm"))) {
    return Json{{"ok", false}, {"message", "该地图名称已存在"}};
  }

  const int width = snapshot.meta.width;
  const int height = snapshot.meta.height;
  std::string pgm;
  pgm.reserve(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) + 32);
  pgm += "P5\n" + std::to_string(width) + " " + std::to_string(height) + "\n255\n";
  for (int y = height - 1; y >= 0; --y) {  // 写入前上下翻转
    const std::size_t row = static_cast<std::size_t>(y) * static_cast<std::size_t>(width);
    for (int x = 0; x < width; ++x) {
      const std::int8_t cell = snapshot.data[row + static_cast<std::size_t>(x)];
      const unsigned char value = cell < 0 ? 205 : (cell >= 50 ? 0 : 254);
      pgm.push_back(static_cast<char>(value));
    }
  }
  const fs::path pgm_path = fs::path(prefix.string() + ".pgm");
  write_binary_file(pgm_path, pgm, "写入地图 PGM 失败");

  char yaml_buffer[512];
  const int yaml_length = std::snprintf(
      yaml_buffer, sizeof(yaml_buffer),
      "image: %s.pgm\nresolution: %.6f\norigin: [%.6f, %.6f, 0.0]\n"
      "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n",
      map_name.c_str(), snapshot.meta.resolution, snapshot.meta.origin_x,
      snapshot.meta.origin_y);
  if (yaml_length < 0 || static_cast<std::size_t>(yaml_length) >= sizeof(yaml_buffer)) {
    throw ApiError(500, "生成地图 YAML 失败");
  }
  const fs::path yaml_path = fs::path(prefix.string() + ".yaml");
  write_binary_file(yaml_path, std::string_view(yaml_buffer, static_cast<std::size_t>(yaml_length)),
                    "写入地图 YAML 失败");

  return Json{{"ok", true}, {"message", prefix.string()}, {"name", map_name}};
}

}  // namespace nav_web
