#!/usr/bin/env bash
# 启动 nav_web C++ 后端（ROS 2 Jazzy）。
# 后端只监听 127.0.0.1，REST /api/** 与 WebSocket /ws/state 由 Nitro（orion-web）反代；
# 此处只负责加载 ROS 环境、路径与参数转交，不再托管任何前端产物。
set -eo pipefail

deploy_dir="$(cd "$(dirname "$0")/.." && pwd)"
orion_root="$(cd "$deploy_dir/.." && pwd)"
ws="${NAV_WS_DIR:-$orion_root/nav-ws}"
ros_distro="${ROS_DISTRO:-jazzy}"

if [ ! -f "$ws/install/setup.bash" ]; then
  echo "未找到 $ws/install/setup.bash：请先构建 nav-ws，或用 NAV_WS_DIR 指定工作区" >&2
  exit 1
fi

source "/opt/ros/$ros_distro/setup.bash"
source "$ws/install/setup.bash"
cd "$ws"

backend_bin="$ws/install/nav_web/lib/nav_web/nav_web"
if [ ! -x "$backend_bin" ]; then
  echo "未找到 C++ 后端 $backend_bin：先运行 djust build（或 colcon build --packages-select nav_web）" >&2
  exit 1
fi

# 只监听回环：对外的 18090 由 Nitro 统一提供，后端不直接暴露
exec "$backend_bin" --host 127.0.0.1 --port "${NAV_WEB_PORT:-18091}" \
  --map-frame "${NAV_WEB_MAP_FRAME:-map}" \
  --base-frame "${NAV_WEB_BASE_FRAME:-base_footprint}" \
  --chassis-enabled-topic "${NAV_WEB_CHASSIS_ENABLED_TOPIC:-/astrall/enabled}" \
  --chassis-enable-service "${NAV_WEB_CHASSIS_ENABLE_SERVICE:-/astrall/enable}" \
  --bags-dir "${NAV_WEB_BAGS:-bags}" \
  --maps-dir "${NAV_WEB_MAPS:-PCD/web}" "$@"
