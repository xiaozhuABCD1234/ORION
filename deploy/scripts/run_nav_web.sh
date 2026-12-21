#!/usr/bin/env bash
# 默认启动原生 IPC 后端。璇玑 ROS 2 通过 NAV_WEB_BACKEND 显式选择。
# 后端只监听 127.0.0.1，REST /api/** 与 WebSocket /ws/state 由 Nitro（orion-web）反代；
# 导航数据来自原生 orion_nav 的 Unix socket IPC（--ipc / ORION_IPC_SOCKET）。
set -eo pipefail

deploy_dir="$(cd "$(dirname "$0")/.." && pwd)"
orion_root="$(cd "$deploy_dir/.." && pwd)"
ws="${NAV_WS_DIR:-$orion_root/nav-ws}"
if [ ! -d "$ws" ]; then
  echo "未找到 nav-ws 工作区：用 NAV_WS_DIR 指定" >&2
  exit 1
fi
cd "$ws"

if [ "${NAV_WEB_BACKEND:-native}" = astrall_ros2 ]; then
  if [[ "${ORION_WEB_SOCKET:-}" != /* ]] || [ ! -x "$ws/build/nav_web_ros2/nav_web" ]; then
    echo '请设置 ORION_WEB_SOCKET 绝对路径并构建 build/nav_web_ros2/nav_web' >&2
    exit 78
  fi
  if [ "${1:-}" = --check ]; then exit 0; fi
  source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
  source "$ws/install/setup.bash"
  umask 0077
  exec "$ws/build/nav_web_ros2/nav_web" --map-frame "${NAV_WEB_MAP_FRAME:-map}" \
    --base-frame "${NAV_WEB_BASE_FRAME:-base_footprint}" \
    --bags-dir "${NAV_WEB_BAGS:-bags}" --maps-dir "${NAV_WEB_MAPS:-PCD/web}" "$@"
fi

backend_bin="$ws/build-native/nav_web/nav_web"
if [ ! -x "$backend_bin" ]; then
  backend_bin="$ws/install/nav_web/lib/nav_web/nav_web"
fi
if [ ! -x "$backend_bin" ]; then
  echo "未找到 C++ 后端：先运行 djust build（或 just --justfile $ws/justfile native-build）" >&2
  exit 1
fi

# 只监听回环：对外的 18090 由 Nitro 统一提供，后端不直接暴露
exec "$backend_bin" --host 127.0.0.1 --port "${NAV_WEB_PORT:-18091}" \
  --ipc "${ORION_IPC_SOCKET:-/tmp/orion_nav/nav.sock}" \
  --map-frame "${NAV_WEB_MAP_FRAME:-map}" \
  --base-frame "${NAV_WEB_BASE_FRAME:-base_link}" \
  --bags-dir "${NAV_WEB_BAGS:-bags}" \
  --maps-dir "${NAV_WEB_MAPS:-PCD/web}" \
  --prior-maps-dir "${NAV_WEB_PRIOR_MAPS:-PCD}" "$@"
