#!/usr/bin/env bash
# 用已保存的先验地图启动定位（Point-LIO 重力对齐 + 重定位）。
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

exec ros2 launch bringup prior_map.launch.py \
  "map_dir:=${NAV_PRIOR_MAP_DIR:-$ws/PCD}" \
  "map_yaml:=${NAV_PRIOR_MAP_YAML:-map_loops_cropped_1.yaml}" \
  console:=false rosbridge:=true "$@"
