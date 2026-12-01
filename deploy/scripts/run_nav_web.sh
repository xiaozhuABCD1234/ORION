#!/usr/bin/env bash
# 启动 nav_web 上位机（ROS 2 Jazzy + Vue/FastAPI）。
# 归属：ORION/deploy，机器路径由脚本位置推导，可用环境变量覆盖。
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

python_bin="${NAV_WEB_PYTHON:-$ws/.venv-nav-web/bin/python}"
if [ ! -x "$python_bin" ]; then
  python_bin="$(command -v python3)"
fi
if ! "$python_bin" -c 'import fastapi, uvicorn, websockets' >/dev/null 2>&1; then
  echo "请先将 src/nav_web/requirements.txt 安装到 .venv-nav-web（或用 NAV_WEB_PYTHON 指定解释器）" >&2
  exit 1
fi

console_port="${NAV_WEB_CAMERA_PORT:-18091}"
app="$ws/install/nav_web/share/nav_web/camera_console/web-console-demo"
if [ -f "$app/.output/server/index.mjs" ] && command -v node >/dev/null 2>&1 \
  && ! curl --silent --fail --max-time 2 --output /dev/null "http://127.0.0.1:$console_port/api/config"; then
  NITRO_HOST=0.0.0.0 NITRO_PORT="$console_port" HOST=0.0.0.0 PORT="$console_port" \
  CAMERA_CONSOLE_DATA_DIR="${NAV_WEB_CAMERA_DATA:-$HOME/.ros/nav_web/camera-console}" \
  node "$app/.output/server/index.mjs" >/tmp/nav_web_camera.log 2>&1 &
  camera_pid=$!
  trap 'kill $camera_pid 2>/dev/null' EXIT INT TERM
fi

exec "$python_bin" -m nav_web.run --port "${NAV_WEB_PORT:-18090}" \
  --map-frame "${NAV_WEB_MAP_FRAME:-map}" \
  --base-frame "${NAV_WEB_BASE_FRAME:-base_footprint}" \
  --bags-dir "${NAV_WEB_BAGS:-bags}" \
  --maps-dir "${NAV_WEB_MAPS:-PCD/web}" \
  --camera-console-port "$console_port" "$@"
