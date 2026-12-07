#pragma once

#include <chrono>
#include <string>

#include "nav_web/http_server.hpp"
#include "nav_web/json_util.hpp"
#include "nav_web/mission.hpp"
#include "nav_web/recorder.hpp"
#include "nav_web/ros2_adapter.hpp"

namespace nav_web {

/** HTTP 路由：导航 REST 契约；前端由 ORION/clients/web 的 Nuxt 应用托管，此处不再托管静态产物。 */
class Routes {
public:
  Routes(NavAdapter* adapter, MissionRunner* mission, Recorder* recorder, std::string maps_dir);

  HttpResponse handle(const HttpRequest& request);

  /** 给 WebSocket 用的完整状态（adapter + mission + record）。 */
  Json snapshot();

private:
  HttpResponse handle_api(const HttpRequest& request, const std::string& path);

  NavAdapter* adapter_;
  MissionRunner* mission_;
  Recorder* recorder_;
  std::string maps_dir_;
  std::chrono::steady_clock::time_point started_at_;
};

}  // namespace nav_web
