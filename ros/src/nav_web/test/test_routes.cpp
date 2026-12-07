#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>

#include <unistd.h>

#include "nav_web/http_server.hpp"
#include "nav_web/routes.hpp"

namespace {

namespace fs = std::filesystem;
using nav_web::HttpRequest;
using nav_web::HttpResponse;
using nav_web::Routes;

class TempDir {
 public:
  TempDir() {
    static std::atomic<int> counter{0};
    path_ = fs::temp_directory_path() /
            ("nav_web_routes_test_" + std::to_string(::getpid()) + "_" +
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

/** 写一套最小可预览地图：YAML + 1x1 P5 PGM。 */
void write_map(const fs::path& directory, const std::string& name) {
  {
    std::ofstream yaml(directory / (name + ".yaml"), std::ios::binary | std::ios::trunc);
    yaml << "image: " << name << ".pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n";
  }
  {
    std::ofstream pgm(directory / (name + ".pgm"), std::ios::binary | std::ios::trunc);
    const std::string data = std::string("P5\n1 1\n255\n") + static_cast<char>(254);
    pgm.write(data.data(), static_cast<std::streamsize>(data.size()));
  }
}

HttpResponse get(Routes& routes, const std::string& path, const std::string& query) {
  HttpRequest request;
  request.method = "GET";
  request.path = path;
  request.target = query.empty() ? path : path + "?" + query;
  request.query = query;
  return routes.handle(request);
}

/** 测试不需要 ROS：只走 /api/maps/preview 这条纯文件系统路径。 */
HttpResponse preview(Routes& routes, const std::string& query) {
  return get(routes, "/api/maps/preview", query);
}

std::string body_of(const HttpResponse& response) { return response.body; }

}  // namespace

TEST(routes, query_decoding_keeps_form_semantics) {
  TempDir dir;
  write_map(dir.path(), "a b");
  nav_web::Routes routes(nullptr, nullptr, nullptr, dir.path().string());

  // `+` 视为空格（form-urlencoded 语义），`%20` 等价。
  EXPECT_EQ(preview(routes, "name=a+b").status, 200);
  EXPECT_EQ(preview(routes, "name=a%20b").status, 200);
  EXPECT_EQ(std::string(preview(routes, "name=a+b").content_type), "image/png");

  // 重复键：后者覆盖前者。
  EXPECT_EQ(preview(routes, "name=missing&name=a+b").status, 200);
  // `%2B` 解码为字面量 `+`（不是空格）："a+b" 不是合法地图名，返回 400；
  // 若被错误地当成空格会命中已存在的 "a b" 而返回 200。
  const HttpResponse plus = preview(routes, "name=a%2Bb");
  EXPECT_EQ(plus.status, 400);
  EXPECT_NE(body_of(plus).find("地图名称限"), std::string::npos);
  EXPECT_NE(preview(routes, "name=a+b").status, 400);

  // 缺少参数 / 空值：旧行为是按地图名非法返回 400。
  EXPECT_EQ(preview(routes, "").status, 400);
  EXPECT_EQ(preview(routes, "name").status, 400);
  EXPECT_EQ(preview(routes, "name=").status, 400);
  EXPECT_NE(body_of(preview(routes, "")).find("缺少地图名称"), std::string::npos);
}

TEST(routes, query_invalid_encoding_is_400) {
  TempDir dir;
  write_map(dir.path(), "a b");
  nav_web::Routes routes(nullptr, nullptr, nullptr, dir.path().string());

  // 非法百分号转义与未编码字符：旧实现会原样收下，新实现按 RFC 3986 拒绝。
  for (const std::string& query : {std::string("name=%zz"), std::string("name=%"),
                                   std::string("name=%2"), std::string("name=a b"),
                                   std::string("name=中文")}) {
    const HttpResponse response = preview(routes, query);
    EXPECT_EQ(response.status, 400) << query;
    EXPECT_NE(body_of(response).find("查询参数无效"), std::string::npos) << query;
  }

  // 合法的 UTF-8 百分号编码可以解码，只是地图不存在 -> 404（说明解码未报错）。
  EXPECT_EQ(preview(routes, "name=%E4%B8%AD%E6%96%87").status, 404);
}

TEST(routes, rest_paths_and_status_codes_unchanged) {
  TempDir dir;
  nav_web::Routes routes(nullptr, nullptr, nullptr, dir.path().string());

  // 非 /api 路径：JSON 404。
  const HttpResponse not_found = get(routes, "/favicon.ico", "");
  EXPECT_EQ(not_found.status, 404);
  EXPECT_NE(body_of(not_found).find("\"ok\":false"), std::string::npos);

  // 未知 /api 路径：JSON 404。
  EXPECT_EQ(get(routes, "/api/nope", "").status, 404);

  // 方法不对：405（/api/goal 只接受 POST）。
  HttpRequest get_goal;
  get_goal.method = "GET";
  get_goal.path = "/api/goal";
  EXPECT_EQ(routes.handle(get_goal).status, 405);

  // 缺少 name：400。
  const HttpResponse missing = preview(routes, "other=1");
  EXPECT_EQ(missing.status, 400);
  EXPECT_NE(body_of(missing).find("缺少地图名称"), std::string::npos);
}

TEST(routes, health_and_version_are_available_without_ros) {
  TempDir dir;
  nav_web::Routes routes(nullptr, nullptr, nullptr, dir.path().string());

  const nav_web::HttpResponse health = get(routes, "/api/health", "");
  EXPECT_EQ(health.status, 200);
  const nav_web::Json health_json = nav_web::Json::parse(health.body);
  EXPECT_TRUE(health_json.value("ok", false));
  EXPECT_EQ(health_json.value("status", std::string()), "ok");
  EXPECT_FALSE(health_json.value("version", std::string()).empty());
  EXPECT_TRUE(health_json.contains("uptime_sec"));

  const nav_web::HttpResponse version = get(routes, "/api/version", "");
  EXPECT_EQ(version.status, 200);
  const nav_web::Json version_json = nav_web::Json::parse(version.body);
  EXPECT_EQ(version_json.value("name", std::string()), "orion-nav");
  EXPECT_FALSE(version_json.value("version", std::string()).empty());
}
