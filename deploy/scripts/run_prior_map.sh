#!/usr/bin/env bash
# 先验地图定位：只传与 launch 默认不同的参数，
# map_dir/map_yaml 默认已由 prior_map.launch.py 按工作区 PCD/ 解析。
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

args=()
[ -n "${NAV_PRIOR_MAP_DIR:-}" ] && args+=("map_dir:=$NAV_PRIOR_MAP_DIR")
[ -n "${NAV_PRIOR_MAP_YAML:-}" ] && args+=("map_yaml:=$NAV_PRIOR_MAP_YAML")

exec ros2 launch bringup prior_map.launch.py \
  "${args[@]+"${args[@]}"}" console:=false rosbridge:=false foxglove:=true \
  "foxglove_port:=${FOXGLOVE_PORT:-8765}" "$@"
