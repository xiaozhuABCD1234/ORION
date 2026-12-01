#!/usr/bin/env bash
# 启动 nav_web 上位机（ROS 2 Jazzy + C++ 后端）。
# 前端产物在 ORION/web：此处只负责加载 ROS 环境、路径与参数转交。
set -eo pipefail

deploy_dir="$(cd "$(dirname "$0")/.." && pwd)"
orion_root="$(cd "$deploy_dir/.." && pwd)"
ws="${NAV_WS_DIR:-$orion_root/nav-ws}"
ros_distro="${ROS_DISTRO:-jazzy}"
export ORION_WEB_DIR="${ORION_WEB_DIR:-$orion_root/web}"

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

if [ ! -f "$ORION_WEB_DIR/nav-console/.output/public/index.html" ]; then
  echo "警告：未找到 $ORION_WEB_DIR/nav-console/.output/public，首页会返回 503；先运行 djust web-build" >&2
fi

exec "$backend_bin" --port "${NAV_WEB_PORT:-18090}" \
  --camera-console-port "${NAV_WEB_CAMERA_PORT:-18091}" \
  --map-frame "${NAV_WEB_MAP_FRAME:-map}" \
  --base-frame "${NAV_WEB_BASE_FRAME:-base_footprint}" \
  --bags-dir "${NAV_WEB_BAGS:-bags}" \
  --maps-dir "${NAV_WEB_MAPS:-PCD/web}" "$@"
