#include <gtest/gtest.h>
#include <zip.h>

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <set>
#include <string>
#include <vector>

#include <unistd.h>

#include "nav_web/errors.hpp"
#include "nav_web/storage.hpp"
#include "nav_web/types.hpp"

namespace {

namespace fs = std::filesystem;
using nav_web::ApiError;
using nav_web::MapInfo;
using nav_web::MapSnapshot;

constexpr const char* kInvalidNameMessage =
    "地图名称限 1-64 个字符，可用中文、字母、数字、空格、_ 和 -";

class TempDir {
 public:
  TempDir() {
    static std::atomic<int> counter{0};
    path_ = fs::temp_directory_path() /
            ("nav_web_storage_test_" + std::to_string(::getpid()) + "_" +
             std::to_string(counter.fetch_add(1)));
    std::error_code error;
    fs::remove_all(path_, error);
    fs::create_directories(path_);
  }

  ~TempDir() {
    std::error_code error;
    fs::remove_all(path_, error);
  }

  TempDir(const TempDir&) = delete;
  TempDir& operator=(const TempDir&) = delete;

  const fs::path& path() const { return path_; }

 private:
  fs::path path_;
};

/** 4x3 栅格（行 0 为地图最小 y），覆盖 -1 / 0 / 49 / 50 / 100 各分支。 */
MapSnapshot make_snapshot() {
  MapSnapshot snapshot;
  snapshot.meta.ready = true;
  snapshot.meta.width = 4;
  snapshot.meta.height = 3;
  snapshot.meta.resolution = 0.05;
  snapshot.meta.origin_x = 1.5;
  snapshot.meta.origin_y = -2.25;
  // 行 0..2
  const std::vector<int> values = {
      -1, 0, 100, 49,
      50, 1, -1,  100,
      0, 24, 25, -1,
  };
  snapshot.data.assign(values.begin(), values.end());
  return snapshot;
}

std::string read_file(const fs::path& path) {
  std::ifstream handle(path, std::ios::binary);
  EXPECT_TRUE(handle.good()) << path;
  return std::string((std::istreambuf_iterator<char>(handle)), std::istreambuf_iterator<char>());
}

const MapInfo& single_map(const std::vector<MapInfo>& maps) {
  EXPECT_EQ(maps.size(), 1U);
  return maps.front();
}

constexpr const char* kMapYamlMissingMessage = "地图 YAML 不存在";
constexpr const char* kMapPgmMissingMessage = "地图 PGM 不存在";
constexpr const char* kMapYamlParseErrorMessage = "地图 YAML 解析失败";
constexpr const char* kInvalidImagePathMessage = "地图 YAML 的图像路径无效";

/** 写一个合法的 1x1（默认）P5 PGM。 */
void write_pgm(const fs::path& path, int width = 1, int height = 1) {
  std::ofstream handle(path, std::ios::binary | std::ios::trunc);
  handle << "P5\n" << width << ' ' << height << "\n255\n";
  const std::string pixels(static_cast<std::size_t>(width) * static_cast<std::size_t>(height),
                           '\xfe');
  handle.write(pixels.data(), static_cast<std::streamsize>(pixels.size()));
}

void write_text(const fs::path& path, const std::string& text) {
  std::ofstream handle(path, std::ios::binary | std::ios::trunc);
  handle << text;
}

/** 执行 action 并返回它抛出的 ApiError；没有抛出则让当前测试失败。 */
ApiError expect_api_error(const std::function<void()>& action) {
  try {
    action();
  } catch (const ApiError& error) {
    return error;
  }
  ADD_FAILURE() << "expected ApiError";
  return ApiError(0, "");
}

}  // namespace

TEST(storage, save_then_list_reports_metadata_and_pixels) {
  TempDir dir;
  const MapSnapshot snapshot = make_snapshot();
  const nav_web::Json saved = nav_web::save_map(snapshot, dir.path().string(), "");
  ASSERT_TRUE(saved["ok"].get<bool>()) << saved.dump();
  const std::string name = saved["name"].get<std::string>();
  EXPECT_EQ(saved["message"].get<std::string>(), (dir.path() / name).string());
  EXPECT_EQ(name.rfind("occ_", 0), 0U);

  const std::vector<MapInfo> maps = nav_web::list_maps(dir.path().string());
  const MapInfo& info = single_map(maps);
  EXPECT_EQ(info.name, name);
  EXPECT_EQ(info.image, name + ".pgm");
  EXPECT_EQ(info.width, 4);
  EXPECT_EQ(info.height, 3);
  EXPECT_DOUBLE_EQ(info.resolution, 0.05);
  EXPECT_DOUBLE_EQ(info.origin[0], 1.5);
  EXPECT_DOUBLE_EQ(info.origin[1], -2.25);
  EXPECT_DOUBLE_EQ(info.origin[2], 0.0);
  EXPECT_GT(info.bytes, 0U);
  EXPECT_EQ(info.modified.size(), 16U);
  EXPECT_EQ(info.modified[4], '-');
  EXPECT_EQ(info.modified[7], '-');
  EXPECT_EQ(info.modified[10], ' ');
  EXPECT_EQ(info.modified[13], ':');

  // PGM 头 + 上下翻转 + 占据值映射（<0 -> 205，>=50 -> 0，其余 -> 254）。
  const std::string pgm = read_file(dir.path() / (name + ".pgm"));
  const std::string header = "P5\n4 3\n255\n";
  ASSERT_GE(pgm.size(), header.size() + 12U);
  EXPECT_EQ(pgm.substr(0, header.size()), header);
  const std::string pixels = pgm.substr(header.size(), 12);
  // 期望来自行 2、行 1、行 0（翻转后）
  const std::string expected = {
      static_cast<char>(254), static_cast<char>(254), static_cast<char>(254),
      static_cast<char>(205),  // row2: 0,24,25,-1
      static_cast<char>(0),   static_cast<char>(254), static_cast<char>(205),
      static_cast<char>(0),  // row1: 50,1,-1,100
      static_cast<char>(205), static_cast<char>(254), static_cast<char>(0),
      static_cast<char>(254),  // row0: -1,0,100,49
  };
  EXPECT_EQ(pixels, expected);

  // YAML 关键字段。
  const std::string yaml = read_file(dir.path() / (name + ".yaml"));
  EXPECT_NE(yaml.find("image: " + name + ".pgm\n"), std::string::npos) << yaml;
  EXPECT_NE(yaml.find("resolution: 0.050000\n"), std::string::npos) << yaml;
  EXPECT_NE(yaml.find("origin: [1.500000, -2.250000, 0.0]\n"), std::string::npos) << yaml;
  EXPECT_NE(yaml.find("negate: 0\n"), std::string::npos) << yaml;
  EXPECT_NE(yaml.find("occupied_thresh: 0.65\n"), std::string::npos) << yaml;
  EXPECT_NE(yaml.find("free_thresh: 0.196\n"), std::string::npos) << yaml;
}

TEST(storage, list_maps_missing_directory_is_empty) {
  TempDir dir;
  EXPECT_TRUE(nav_web::list_maps((dir.path() / "absent").string()).empty());
}

TEST(storage, save_map_auto_name_avoids_collision_and_explicit_duplicate_fails) {
  TempDir dir;
  const MapSnapshot snapshot = make_snapshot();
  const nav_web::Json first = nav_web::save_map(snapshot, dir.path().string(), "");
  const nav_web::Json second = nav_web::save_map(snapshot, dir.path().string(), "");
  ASSERT_TRUE(first["ok"].get<bool>());
  ASSERT_TRUE(second["ok"].get<bool>());
  EXPECT_NE(first["name"].get<std::string>(), second["name"].get<std::string>());

  const nav_web::Json duplicate =
      nav_web::save_map(snapshot, dir.path().string(), first["name"].get<std::string>());
  EXPECT_FALSE(duplicate["ok"].get<bool>());
  EXPECT_EQ(duplicate["message"].get<std::string>(), "该地图名称已存在");

  nav_web::MapSnapshot not_ready;
  const nav_web::Json rejected = nav_web::save_map(not_ready, dir.path().string(), "");
  EXPECT_FALSE(rejected["ok"].get<bool>());
  EXPECT_EQ(rejected["message"].get<std::string>(), "地图尚未收到");
}

TEST(storage, map_name_validation) {
  const std::vector<std::string> rejected = {
      "",       ".",      "..",     "../x",   "a/b",   "a\\b",
      "a.b",    std::string(65, 'a'), "a\nb", "😀",
  };
  for (const std::string& name : rejected) {
    EXPECT_THROW(
        {
          try {
            nav_web::safe_map_name(name);
          } catch (const ApiError& error) {
            EXPECT_EQ(error.status(), 400);
            EXPECT_EQ(std::string(error.what()), kInvalidNameMessage);
            throw;
          }
        },
        ApiError)
        << "should reject: " << name;
  }

  EXPECT_EQ(nav_web::safe_map_name("中文 地图-1_A"), "中文 地图-1_A");
  EXPECT_EQ(nav_web::safe_map_name("  abc  "), "abc");
  EXPECT_EQ(nav_web::safe_map_name(std::string(64, 'a')), std::string(64, 'a'));
}

std::string read_zip_entry(zip_t* archive, const std::string& name) {
  const zip_int64_t index = zip_name_locate(archive, name.c_str(), ZIP_FL_ENC_UTF_8);
  EXPECT_GE(index, 0) << name;
  if (index < 0) {
    return {};
  }
  zip_stat_t stat;
  EXPECT_EQ(zip_stat_index(archive, static_cast<zip_uint64_t>(index), 0, &stat), 0);
  EXPECT_EQ(stat.comp_method, ZIP_CM_DEFLATE) << name;
  zip_file_t* file = zip_fopen_index(archive, static_cast<zip_uint64_t>(index), 0);
  EXPECT_NE(file, nullptr) << name;
  if (file == nullptr) {
    return {};
  }
  std::string data(static_cast<std::size_t>(stat.size), '\0');
  const zip_int64_t bytes = zip_fread(file, data.data(), data.size());
  EXPECT_EQ(bytes, static_cast<zip_int64_t>(data.size())) << name;
  zip_fclose(file);
  return data;
}

TEST(storage, download_zip_is_deflate_archive_with_both_files) {
  TempDir dir;
  const nav_web::Json saved = nav_web::save_map(make_snapshot(), dir.path().string(), "仓库图 1");
  ASSERT_TRUE(saved["ok"].get<bool>()) << saved.dump();
  const std::string name = saved["name"].get<std::string>();
  const std::string archive = nav_web::download_map_zip(dir.path().string(), name);
  ASSERT_GE(archive.size(), 4U);
  EXPECT_EQ(archive.substr(0, 4), std::string("PK\x03\x04"));

  // libzip 只能按路径读归档：把内存字节落到临时目录后再逐项核对。
  const fs::path archive_path = dir.path() / "download.zip";
  {
    std::ofstream handle(archive_path, std::ios::binary | std::ios::trunc);
    ASSERT_TRUE(handle.good());
    handle.write(archive.data(), static_cast<std::streamsize>(archive.size()));
    ASSERT_TRUE(handle.good());
  }

  int error_code = 0;
  zip_t* zip = zip_open(archive_path.c_str(), ZIP_RDONLY, &error_code);
  ASSERT_NE(zip, nullptr) << "zip_open failed: " << error_code;
  EXPECT_EQ(zip_get_num_entries(zip, 0), 2);

  const std::string yaml_name = name + ".yaml";
  const std::string pgm_name = name + ".pgm";
  EXPECT_EQ(read_zip_entry(zip, yaml_name), read_file(dir.path() / yaml_name));
  EXPECT_EQ(read_zip_entry(zip, pgm_name), read_file(dir.path() / pgm_name));
  zip_close(zip);
}

TEST(storage, download_zip_compresses_large_pgm) {
  TempDir dir;
  MapSnapshot snapshot = make_snapshot();
  snapshot.meta.width = 1024;
  snapshot.meta.height = 1024;
  snapshot.data.assign(static_cast<std::size_t>(snapshot.meta.width) * snapshot.meta.height, 0);
  const nav_web::Json saved = nav_web::save_map(snapshot, dir.path().string(), "big");
  ASSERT_TRUE(saved["ok"].get<bool>()) << saved.dump();
  const std::string name = saved["name"].get<std::string>();

  const std::string archive = nav_web::download_map_zip(dir.path().string(), name);
  const std::uintmax_t pgm_size = fs::file_size(dir.path() / (name + ".pgm"));
  ASSERT_GT(archive.size(), 0U);
  // 旧实现 store 打包会原样变大；deflate 后统一栅格只剩千字节级。
  EXPECT_LT(archive.size(), pgm_size / 4);
}

TEST(storage, preview_png_has_png_signature_and_reports_errors) {
  TempDir dir;
  const nav_web::Json saved = nav_web::save_map(make_snapshot(), dir.path().string(), "preview");
  ASSERT_TRUE(saved["ok"].get<bool>());
  const std::string png = nav_web::map_preview_png(dir.path().string(), "preview");
  ASSERT_GE(png.size(), 8U);
  EXPECT_EQ(png.substr(0, 8), std::string("\x89PNG\r\n\x1a\n"));

  EXPECT_THROW(nav_web::map_preview_png(dir.path().string(), "missing"), ApiError);

  // 损坏的 PGM：YAML 合法但图像头不是 P5。
  {
    std::ofstream yaml(dir.path() / "broken.yaml");
    yaml << "image: broken.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n";
  }
  {
    std::ofstream pgm(dir.path() / "broken.pgm", std::ios::binary);
    pgm << "not a pgm";
  }
  try {
    nav_web::map_preview_png(dir.path().string(), "broken");
    FAIL() << "expected ApiError for corrupt PGM";
  } catch (const ApiError& error) {
    EXPECT_EQ(error.status(), 400);
  }
  // list_maps 忽略解析失败的地图。
  EXPECT_EQ(nav_web::list_maps(dir.path().string()).size(), 1U);
}

TEST(storage, rename_and_delete_paths) {
  TempDir dir;
  const nav_web::Json saved = nav_web::save_map(make_snapshot(), dir.path().string(), "old");
  ASSERT_TRUE(saved["ok"].get<bool>());
  ASSERT_TRUE(nav_web::save_map(make_snapshot(), dir.path().string(), "other")["ok"].get<bool>());

  const nav_web::Json renamed = nav_web::rename_map(dir.path().string(), "old", "新 地图_2");
  EXPECT_TRUE(renamed["ok"].get<bool>()) << renamed.dump();
  EXPECT_EQ(renamed["name"].get<std::string>(), "新 地图_2");
  EXPECT_FALSE(fs::exists(dir.path() / "old.yaml"));
  EXPECT_FALSE(fs::exists(dir.path() / "old.pgm"));
  ASSERT_TRUE(fs::exists(dir.path() / "新 地图_2.yaml"));
  const std::string yaml = read_file(dir.path() / "新 地图_2.yaml");
  EXPECT_NE(yaml.find("image: 新 地图_2.pgm\n"), std::string::npos) << yaml;

  // 同名重命名直接成功。
  EXPECT_TRUE(nav_web::rename_map(dir.path().string(), "新 地图_2", "新 地图_2")["ok"].get<bool>());

  // 目标已存在：失败且不破坏任何文件。
  const nav_web::Json conflict = nav_web::rename_map(dir.path().string(), "新 地图_2", "other");
  EXPECT_FALSE(conflict["ok"].get<bool>());
  EXPECT_EQ(conflict["message"].get<std::string>(), "该地图名称已存在");
  EXPECT_TRUE(fs::exists(dir.path() / "新 地图_2.yaml"));
  EXPECT_TRUE(fs::exists(dir.path() / "other.yaml"));

  // 非法新名称 -> 400。
  EXPECT_THROW(nav_web::rename_map(dir.path().string(), "新 地图_2", "a/b"), ApiError);

  const nav_web::Json deleted = nav_web::delete_map(dir.path().string(), "other");
  EXPECT_TRUE(deleted["ok"].get<bool>());
  EXPECT_EQ(deleted["name"].get<std::string>(), "other");
  EXPECT_FALSE(fs::exists(dir.path() / "other.yaml"));
  EXPECT_FALSE(fs::exists(dir.path() / "other.pgm"));
  EXPECT_THROW(nav_web::delete_map(dir.path().string(), "other"), ApiError);
}

TEST(storage, yaml_missing_or_invalid_is_classified_400_or_404) {
  TempDir dir;
  const std::string directory = dir.path().string();

  // YAML 文件不存在 -> 404。
  ApiError error = expect_api_error([&] { nav_web::map_preview_png(directory, "absent"); });
  EXPECT_EQ(error.status(), 404);
  EXPECT_EQ(std::string(error.what()), kMapYamlMissingMessage);

  // YAML 语法错误 -> 400（旧实现会静默忽略坏行，新实现明确归类）。
  write_text(dir.path() / "bad_syntax.yaml", "image: [unclosed\nresolution: 0.05\n");
  write_pgm(dir.path() / "bad_syntax.pgm");
  error = expect_api_error([&] { nav_web::map_preview_png(directory, "bad_syntax"); });
  EXPECT_EQ(error.status(), 400);
  EXPECT_EQ(std::string(error.what()).rfind(kMapYamlParseErrorMessage, 0), 0U) << error.what();

  // resolution 不是数字 -> 400，文案与旧实现逐字节一致。
  write_text(dir.path() / "bad_number.yaml", "resolution: not-a-number\n");
  write_pgm(dir.path() / "bad_number.pgm");
  error = expect_api_error([&] { nav_web::map_preview_png(directory, "bad_number"); });
  EXPECT_EQ(error.status(), 400);
  EXPECT_EQ(std::string(error.what()), "could not convert string to float: 'not-a-number'");

  // origin 的某个元素不是数字 -> 400，文案带具体元素。
  write_text(dir.path() / "bad_origin.yaml", "origin: [0.0, nope, 0.0]\n");
  write_pgm(dir.path() / "bad_origin.pgm");
  error = expect_api_error([&] { nav_web::map_preview_png(directory, "bad_origin"); });
  EXPECT_EQ(error.status(), 400);
  EXPECT_EQ(std::string(error.what()), "could not convert string to float: 'nope'");

  // image 带子目录 / 非 .pgm 后缀 -> 400。
  write_text(dir.path() / "bad_image.yaml", "image: maps/bad_image.pgm\n");
  error = expect_api_error([&] { nav_web::map_preview_png(directory, "bad_image"); });
  EXPECT_EQ(error.status(), 400);
  EXPECT_EQ(std::string(error.what()), kInvalidImagePathMessage);

  write_text(dir.path() / "bad_ext.yaml", "image: bad_ext.png\n");
  error = expect_api_error([&] { nav_web::map_preview_png(directory, "bad_ext"); });
  EXPECT_EQ(error.status(), 400);
  EXPECT_EQ(std::string(error.what()), kInvalidImagePathMessage);

  // YAML 合法但 PGM 缺失 -> 404（与旧实现一致）。
  write_text(dir.path() / "no_pgm.yaml", "image: no_pgm.pgm\nresolution: 0.05\n");
  error = expect_api_error([&] { nav_web::map_preview_png(directory, "no_pgm"); });
  EXPECT_EQ(error.status(), 404);
  EXPECT_EQ(std::string(error.what()), kMapPgmMissingMessage);

  // list_maps 对坏 YAML/PGM 仍静默忽略，不因新解析器抛错而失败。
  EXPECT_TRUE(nav_web::list_maps(directory).empty());
}

TEST(storage, yaml_accepts_standard_and_legacy_forms) {
  TempDir dir;

  // 标准 ROS 地图 YAML：注释、引号、flow origin、额外键。
  const fs::path standard = dir.path() / "standard";
  fs::create_directories(standard);
  write_text(standard / "standard.yaml",
             "# ROS map\n"
             "image: \"standard.pgm\"  # 引号 + 行尾注释\n"
             "resolution: 0.05\n"
             "origin: [1.5, -2.25, 0.5]\n"
             "negate: 0\n"
             "occupied_thresh: 0.65\n");
  write_pgm(standard / "standard.pgm");

  // 多行 origin 列表。
  const fs::path multiline = dir.path() / "multiline";
  fs::create_directories(multiline);
  write_text(multiline / "multiline.yaml",
             "image: multiline.pgm\nresolution: 0.1\norigin:\n  - 1\n  - 2\n  - 3\n");
  write_pgm(multiline / "multiline.pgm");

  // 旧格式容错：origin 是带方括号的标量、image 缺省（默认 <name>.pgm）、CRLF 行尾。
  const fs::path legacy = dir.path() / "legacy";
  fs::create_directories(legacy);
  write_text(legacy / "legacy.yaml", "origin: '1.0, 2.0, 3.0'\r\nresolution: 0.2\r\n");
  write_pgm(legacy / "legacy.pgm");

  // 空 YAML（只有注释）：image/resolution/origin 全部取默认值。
  const fs::path empty = dir.path() / "empty";
  fs::create_directories(empty);
  write_text(empty / "empty.yaml", "# 空地图配置\n");
  write_pgm(empty / "empty.pgm");

  const auto load_one = [](const fs::path& directory) -> MapInfo {
    const std::vector<MapInfo> maps = nav_web::list_maps(directory.string());
    EXPECT_EQ(maps.size(), 1U) << directory;
    return maps.empty() ? MapInfo{} : maps.front();
  };

  const MapInfo standard_info = load_one(standard);
  EXPECT_EQ(standard_info.image, "standard.pgm");
  EXPECT_DOUBLE_EQ(standard_info.resolution, 0.05);
  EXPECT_DOUBLE_EQ(standard_info.origin[0], 1.5);
  EXPECT_DOUBLE_EQ(standard_info.origin[1], -2.25);
  EXPECT_DOUBLE_EQ(standard_info.origin[2], 0.5);

  const MapInfo multiline_info = load_one(multiline);
  EXPECT_EQ(multiline_info.image, "multiline.pgm");
  EXPECT_DOUBLE_EQ(multiline_info.resolution, 0.1);
  EXPECT_DOUBLE_EQ(multiline_info.origin[0], 1.0);
  EXPECT_DOUBLE_EQ(multiline_info.origin[1], 2.0);
  EXPECT_DOUBLE_EQ(multiline_info.origin[2], 3.0);

  const MapInfo legacy_info = load_one(legacy);
  EXPECT_EQ(legacy_info.image, "legacy.pgm");  // image 缺省时回退 <name>.pgm
  EXPECT_DOUBLE_EQ(legacy_info.resolution, 0.2);
  EXPECT_DOUBLE_EQ(legacy_info.origin[0], 1.0);
  EXPECT_DOUBLE_EQ(legacy_info.origin[1], 2.0);
  EXPECT_DOUBLE_EQ(legacy_info.origin[2], 3.0);

  const MapInfo empty_info = load_one(empty);
  EXPECT_EQ(empty_info.image, "empty.pgm");
  EXPECT_DOUBLE_EQ(empty_info.resolution, 0.0);
  for (const double value : empty_info.origin) {
    EXPECT_DOUBLE_EQ(value, 0.0);
  }

  // 预览读路径复用同一套解析。
  const std::string png = nav_web::map_preview_png(standard.string(), "standard");
  ASSERT_GE(png.size(), 8U);
  EXPECT_EQ(png.substr(0, 8), std::string("\x89PNG\r\n\x1a\n"));
}
