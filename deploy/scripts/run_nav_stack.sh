#!/usr/bin/env bash
set -eo pipefail

deploy_dir="$(cd "$(dirname "$0")/.." && pwd)"
ws="${NAV_WS_DIR:-$(dirname "$deploy_dir")/nav-ws}"
ros_distro="${ROS_DISTRO:-jazzy}"
profile="${NAV_STACK_PROFILE:-}"

case "${NAV_STACK_CHASSIS:-}" in
  m20) chassis=(astrall_driver:=false m20_driver:=true "m20_backend:=${NAV_STACK_M20_BACKEND:-native}") ;;
  astrall) chassis=(astrall_driver:=true m20_driver:=false) ;;
  *) echo '请在 /etc/orion/nav-stack.env 设置 NAV_STACK_CHASSIS=m20 或 astrall' >&2; exit 78 ;;
esac

if [ ! -f "$profile" ] || [ ! -r "$profile" ]; then
  echo '请在 /etc/orion/nav-stack.env 设置可读的 NAV_STACK_PROFILE 标定文件路径' >&2
  exit 78
fi
if [ ! -f "$ws/install/setup.bash" ]; then
  echo "未找到 $ws/install/setup.bash：请先构建 nav-ws" >&2
  exit 78
fi
if [ "${1:-}" = --check ]; then
  exit 0
fi

source "/opt/ros/$ros_distro/setup.bash"
source "$ws/install/setup.bash"
cd "$ws"
exec ros2 launch bringup astrall_navigation.launch.py "profile:=$profile" \
  "${chassis[@]}" console:=false rosbridge:=false foxglove:=true \
  "foxglove_port:=${FOXGLOVE_PORT:-8765}"
