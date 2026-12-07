#include "nav_web/routes.hpp"

#include <cctype>
#include <chrono>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include <boost/url.hpp>

#include "nav_web/errors.hpp"
#include "nav_web/storage.hpp"

#ifndef NAV_WEB_VERSION
#define NAV_WEB_VERSION "0.1.0"
#endif

namespace nav_web {
namespace {

constexpr const char* kJsonType = "application/json; charset=utf-8";

/**
 * 解码一个 query 片段。`+` 按 application/x-www-form-urlencoded 视为空格
 * （URI query 本身不把 `+` 当空格，这是表单解码语义，保持与旧实现一致）；
 * 百分号转义交给 boost::urls::decode_view，非法转义由 parse_query 直接拒绝。
 */
std::string decode_query_piece(boost::urls::pct_string_view encoded) {
  std::string raw(encoded);
  for (char& ch : raw) {
    if (ch == '+') {
      ch = ' ';
    }
  }
  // parse_query 已校验过百分号转义，这里可直接用 decode_view 逐字节解出。
  const boost::urls::decode_view decoded{boost::urls::pct_string_view(raw)};
  return std::string(decoded.begin(), decoded.end());
}

/** 解析 query 为键值表：重复键后者覆盖、无 `=` 视为空值（保持旧行为）。 */
std::map<std::string, std::string> parse_query(const std::string& query) {
  std::map<std::string, std::string> out;
  const auto parsed = boost::urls::parse_query(query);
  if (!parsed) {
    // 非法转义 / 非法的 query 字符（例如未编码的空格、中文）：旧实现会原样
    // 收下，这里按 RFC 3986 拒绝。前端始终用 encodeURIComponent，不受影响。
    throw bad_request("查询参数无效");
  }
  for (const auto& param : *parsed) {
    out[decode_query_piece(param.key)] =
        param.has_value ? decode_query_piece(param.value) : std::string();
  }
  return out;
}

std::string header_value(const HttpRequest& request, const std::string& key) {
  const auto found = request.headers.find(key);
  return found == request.headers.end() ? std::string() : found->second;
}

HttpResponse json_response(Json payload, int status = 200) {
  HttpResponse response;
  response.status = status;
  response.content_type = kJsonType;
  response.body = payload.dump();
  return response;
}

HttpResponse error_response(int status, const std::string& message) {
  return json_response(Json{{"ok", false}, {"error", message}}, status);
}

/** Python 的 `result(payload, failure_status)`：ok==false 时用业务失败码。 */
HttpResponse result_response(const Json& payload, int failure_status = 409) {
  return json_response(payload, payload.value("ok", false) ? 200 : failure_status);
}

Json parse_body(const HttpRequest& request) {
  if (request.body.empty()) {return Json::object();}
  try {
    Json body = Json::parse(request.body);
    if (!body.is_object()) {throw bad_request("请求参数无效");}
    return body;
  } catch (const Json::parse_error&) {
    throw bad_request("请求参数无效");
  }
}

double require_number(const Json& body, const char* key, bool optional = false,
                      double fallback = 0.0) {
  const auto found = body.find(key);
  if (found == body.end() || found->is_null()) {
    if (optional) {return fallback;}
    throw ApiError(422, "请求参数无效");
  }
  if (!found->is_number()) {throw ApiError(422, "请求参数无效");}
  const double value = found->get<double>();
  if (!std::isfinite(value)) {throw ApiError(422, "请求参数无效");}
  return value;
}

bool optional_bool(const Json& body, const char* key, bool fallback) {
  const auto found = body.find(key);
  if (found == body.end() || found->is_null()) {return fallback;}
  if (!found->is_boolean()) {throw ApiError(422, "请求参数无效");}
  return found->get<bool>();
}

std::string optional_string(const Json& body, const char* key, const char* fallback = "") {
  const auto found = body.find(key);
  if (found == body.end() || found->is_null()) {return fallback;}
  if (!found->is_string()) {throw ApiError(422, "请求参数无效");}
  return found->get<std::string>();
}

std::vector<std::string> split_path(const std::string& path) {
  std::vector<std::string> parts;
  std::string current;
  for (const char c : path) {
    if (c == '/') {
      if (!current.empty()) {parts.push_back(current); current.clear();}
    } else {
      current.push_back(c);
    }
  }
  if (!current.empty()) {parts.push_back(current);}
  return parts;
}

/** `</api/map/tiles/{level}/{x}/{y}/{digest}.png>` 路径解析。 */
int parse_int(const std::string& text) {
  if (text.empty()) {throw not_found_api("地图分块已更新，请刷新分块清单");}
  std::size_t used = 0;
  const long value = std::stol(text, &used, 10);
  if (used != text.size()) {throw not_found_api("地图分块已更新，请刷新分块清单");}
  return static_cast<int>(value);
}

}  // namespace

Routes::Routes(NavAdapter* adapter, MissionRunner* mission, Recorder* recorder,
               std::string maps_dir)
    : adapter_(adapter),
      mission_(mission),
      recorder_(recorder),
      maps_dir_(std::move(maps_dir)),
      started_at_(std::chrono::steady_clock::now()) {}

Json Routes::snapshot() {
  Json payload = adapter_->snapshot();
  payload["mission"] = mission_->snapshot();
  payload["record"] = recorder_->state();
  return payload;
}

HttpResponse Routes::handle(const HttpRequest& request) {
  try {
    const std::string& path = request.path;
    if (path == "/api" || path.rfind("/api/", 0) == 0) {
      return handle_api(request, path);
    }
    // 只提供 REST；/ws/state 在 HTTP 层直接升级为 WebSocket。前端由
    // ORION/clients/web 的 Nuxt 应用（18090）托管，Nitro 反向代理到本服务。
    throw ApiError(404, "Not Found");
  } catch (const ApiError& error) {
    return error_response(error.status(), error.what());
  } catch (const std::exception& error) {
    return error_response(500, std::string("内部错误: ") + error.what());
  }
}

HttpResponse Routes::handle_api(const HttpRequest& request, const std::string& path) {
  const std::string& method = request.method;
  auto require_post = [&method]() {
    if (method != "POST") {throw ApiError(405, "Method Not Allowed");}
  };

  if (path == "/api/health" && method == "GET") {
    const double uptime =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started_at_).count();
    return json_response(Json{{"ok", true},
                              {"status", "ok"},
                              {"version", NAV_WEB_VERSION},
                              {"uptime_sec", uptime}});
  }
  if (path == "/api/version" && method == "GET") {
    return json_response(
        Json{{"ok", true}, {"name", "orion-nav"}, {"version", NAV_WEB_VERSION}});
  }
  if (path == "/api/config" && method == "GET") {
    return json_response(Json{{"state_hz", 5}, {"map_transport", "tiles"}});
  }
  if (path == "/api/state" && method == "GET") {return json_response(snapshot());}
  if (path == "/api/local_costmap" && method == "GET") {
    return json_response(adapter_->local_costmap_snapshot());
  }
  if (path == "/api/map/manifest" && method == "GET") {
    return json_response(adapter_->map_store()->manifest());
  }
  if (path == "/api/map.png" && method == "GET") {
    const auto [version, png] = adapter_->map_store()->png();
    if (!png) {throw not_found_api("地图尚未收到");}
    const std::string etag = "\"" + std::to_string(version) + "\"";
    HttpResponse response;
    response.content_type = "image/png";
    response.headers.push_back({"ETag", etag});
    response.headers.push_back({"Cache-Control", "no-cache"});
    if (header_value(request, "if-none-match") == etag) {
      response.status = 304;
      return response;
    }
    response.body = *png;
    return response;
  }
  if (path.rfind("/api/map/tiles/", 0) == 0 && method == "GET") {
    const auto parts = split_path(path);
    // ["api","map","tiles",level,x,y,digest.png]
    if (parts.size() != 7) {throw not_found_api("地图分块已更新，请刷新分块清单");}
    const int level = parse_int(parts[3]);
    const int x = parse_int(parts[4]);
    const int y = parse_int(parts[5]);
    std::string digest = parts[6];
    const std::string suffix = ".png";
    if (digest.size() <= suffix.size() ||
        digest.compare(digest.size() - suffix.size(), suffix.size(), suffix) != 0) {
      throw not_found_api("地图分块已更新，请刷新分块清单");
    }
    digest.resize(digest.size() - suffix.size());
    const std::string key = std::to_string(level) + "/" + std::to_string(x) + "/" +
                            std::to_string(y) + "/" + digest;
    const auto png = adapter_->map_store()->tile_png(key);
    if (!png) {throw not_found_api("地图分块已更新，请刷新分块清单");}
    const std::string etag = "\"" + digest + "\"";
    HttpResponse response;
    response.content_type = "image/png";
    response.headers.push_back({"ETag", etag});
    response.headers.push_back(
        {"Cache-Control", "public, max-age=31536000, immutable"});
    if (header_value(request, "if-none-match") == etag) {
      response.status = 304;
      return response;
    }
    response.body = *png;
    return response;
  }
  if (path == "/api/maps" && method == "GET") {
    Json maps = Json::array();
    for (const auto& info : list_maps(maps_dir_)) {maps.push_back(info.json());}
    return json_response(Json{{"ok", true}, {"maps", maps}});
  }
  if (path == "/api/maps/preview" && method == "GET") {
    const auto query = parse_query(request.query);
    const auto name = query.find("name");
    if (name == query.end()) {throw bad_request("缺少地图名称");}
    HttpResponse response;
    response.content_type = "image/png";
    response.body = map_preview_png(maps_dir_, name->second);
    return response;
  }
  if (path == "/api/maps/download" && method == "GET") {
    const auto query = parse_query(request.query);
    const auto name = query.find("name");
    if (name == query.end()) {throw bad_request("缺少地图名称");}
    std::string encoded;
    static constexpr char kHex[] = "0123456789ABCDEF";
    for (const unsigned char c : name->second) {
      if (std::isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') {
        encoded.push_back(static_cast<char>(c));
      } else {
        encoded.push_back('%');
        encoded.push_back(kHex[c >> 4]);
        encoded.push_back(kHex[c & 0x0F]);
      }
    }
    HttpResponse response;
    response.content_type = "application/zip";
    response.headers.push_back(
        {"Content-Disposition", "attachment; filename*=UTF-8''" + encoded + ".zip"});
    response.body = download_map_zip(maps_dir_, name->second);
    return response;
  }
  if (path == "/api/maps/rename" && method == "POST") {
    const Json body = parse_body(request);
    return result_response(
        rename_map(maps_dir_, optional_string(body, "name"), optional_string(body, "new_name")));
  }
  if (path == "/api/maps/delete" && method == "POST") {
    const Json body = parse_body(request);
    return result_response(delete_map(maps_dir_, optional_string(body, "name")));
  }
  if (path == "/api/map/save" && method == "POST") {
    const Json body = parse_body(request);
    return result_response(
        save_map(adapter_->map_store()->snapshot(), maps_dir_, optional_string(body, "name")));
  }
  if (path == "/api/map/clear") {
    require_post();
    return result_response(adapter_->clear_live_map(), 503);
  }
  if (path == "/api/goal") {
    require_post();
    const Json body = parse_body(request);
    const double x = require_number(body, "x");
    const double y = require_number(body, "y");
    const double yaw = require_number(body, "yaw", true, 0.0);
    const Json mode = adapter_->mode_snapshot();
    if (mode.value("current", "") != "navigation" ||
        !mode.value("navigation_available", false)) {
      const auto reason = mode.value("reason", "");
      throw conflict(reason.empty() ? "请先切换到导航模式" : reason);
    }
    const std::string state = mission_->state();
    if (state == "NAVIGATING" || state == "DWELLING") mission_->pause();
    adapter_->publish_goal(x, y, yaw);
    return json_response(Json{{"ok", true}});
  }
  if (path == "/api/cancel") {
    require_post();
    const std::string state = mission_->state();
    if (state == "NAVIGATING" || state == "DWELLING") {
      mission_->pause();
    } else {
      adapter_->cancel_goal();
    }
    return json_response(Json{{"ok", true}});
  }
  if (path == "/api/estop") {
    require_post();
    const Json body = parse_body(request);
    const bool on = optional_bool(body, "on", true);
    if (on) {mission_->pause();}
    adapter_->set_estop(on);
    return json_response(Json{{"ok", true}, {"estop", on}});
  }
  if (path == "/api/chassis") {
    require_post();
    const Json body = parse_body(request);
    return result_response(adapter_->set_chassis_enabled(optional_bool(body, "on", true)));
  }
  if (path == "/api/relocalization/trigger") {
    require_post();
    return result_response(adapter_->trigger_relocalization());
  }
  if (path == "/api/teleop") {
    require_post();
    const Json body = parse_body(request);
    const bool enabled = optional_bool(body, "enabled", true);
    const double linear = require_number(body, "linear", true, 0.0);
    const double angular = require_number(body, "angular", true, 0.0);
    if (enabled) {
      const std::string state = mission_->state();
      if (state == "NAVIGATING" || state == "DWELLING") {mission_->pause();}
      adapter_->cancel_goal();
    }
    return json_response(
        Json{{"ok", true}, {"teleop", adapter_->set_teleop(enabled, linear, angular)}});
  }
  if (path == "/api/mode") {
    require_post();
    const Json body = parse_body(request);
    const std::string requested = optional_string(body, "mode");
    if (requested != "mapping" && requested != "navigation") {
      throw ApiError(422, "请求参数无效");
    }
    const Json current = adapter_->mode_snapshot();
    if (requested == "navigation" && !current.value("navigation_available", false)) {
      Json payload{{"ok", false},
                   {"error", current.value("reason", "导航节点未启动: planner, robot_control")}};
      return result_response(payload);
    }
    if (current.value("current", "") == requested) {
      return json_response(Json{{"ok", true}, {"mode", current}});
    }
    mission_->cancel();
    adapter_->set_teleop(false, 0.0, 0.0);
    return result_response(adapter_->set_mode(requested));
  }
  if (path.rfind("/api/record/", 0) == 0) {
    require_post();
    const std::string action = path.substr(std::string("/api/record/").size());
    if (action == "start") {return result_response(recorder_->start());}
    if (action == "stop") {return result_response(recorder_->stop());}
    throw ApiError(422, "请求参数无效");
  }
  if (path == "/api/mission" && method == "GET") {return json_response(mission_->snapshot());}
  if (path == "/api/mission/load") {
    require_post();
    const Json body = parse_body(request);
    const auto found = body.find("waypoints");
    if (found != body.end() && !found->is_array()) {throw ApiError(422, "请求参数无效");}
    std::vector<Waypoint> waypoints;
    if (found != body.end()) {
      if (found->size() > 1000) {throw ApiError(422, "请求参数无效");}
      for (const auto& item : *found) {
        if (!item.is_object()) {throw ApiError(422, "请求参数无效");}
        Waypoint waypoint;
        try {
          waypoint.x = require_number(item, "x");
          waypoint.y = require_number(item, "y");
          waypoint.yaw = require_number(item, "yaw", true, 0.0);
          waypoint.dwell = require_number(item, "dwell", true, 0.0);
        } catch (const ApiError&) {
          throw ApiError(422, "请求参数无效");
        }
        if (waypoint.dwell < 0.0 || waypoint.dwell > 86400.0) {
          throw ApiError(422, "请求参数无效");
        }
        waypoint.name = optional_string(item, "name");
        waypoints.push_back(std::move(waypoint));
      }
    }
    const bool loop = optional_bool(body, "loop", false);
    return json_response(
        Json{{"ok", true}, {"mission", mission_->load(waypoints, loop)}});
  }
  if (path.rfind("/api/mission/", 0) == 0) {
    require_post();
    const std::string action = path.substr(std::string("/api/mission/").size());
    const Json mode = adapter_->mode_snapshot();
    if (action == "start" || action == "resume" || action == "skip") {
      if (mode.value("current", "") != "navigation" ||
          !mode.value("navigation_available", false)) {
        const auto reason = mode.value("reason", "");
        throw conflict(reason.empty() ? "请先切换到导航模式" : reason);
      }
    }
    if (action == "start") {return json_response(Json{{"ok", true}, {"mission", mission_->start()}});}
    if (action == "pause") {return json_response(Json{{"ok", true}, {"mission", mission_->pause()}});}
    if (action == "resume") {return json_response(Json{{"ok", true}, {"mission", mission_->resume()}});}
    if (action == "skip") {return json_response(Json{{"ok", true}, {"mission", mission_->skip()}});}
    if (action == "cancel") {
      return json_response(Json{{"ok", true}, {"mission", mission_->cancel()}});
    }
    throw ApiError(422, "请求参数无效");
  }
  throw ApiError(404, "Not Found");
}

}  // namespace nav_web
