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

# 先验地图重定位模式（可选）：NAV_STACK_RELOCALIZATION=1 时用指定先验图起重定位。
#   NAV_STACK_RELOCALIZATION_PARAMS  重定位参数 yaml（含 map.path，指向先验 PCD）
#   NAV_STACK_REQUIRE_RELOCALIZATION 1=未重定位成功前不发布导航 map TF（默认 1）
relocalization_args=()
if [ "${NAV_STACK_RELOCALIZATION:-0}" = "1" ]; then
  params="${NAV_STACK_RELOCALIZATION_PARAMS:-}"
  if [ ! -f "$params" ] || [ ! -r "$params" ]; then
    echo 'NAV_STACK_RELOCALIZATION=1 需要可读的 NAV_STACK_RELOCALIZATION_PARAMS 重定位参数文件' >&2
    exit 78
  fi
  relocalization_args+=(relocalization:=true "relocalization_params_file:=$params")
  if [ "${NAV_STACK_REQUIRE_RELOCALIZATION:-1}" != "0" ]; then
    relocalization_args+=(require_relocalization:=true)
  fi
  # 先验 2D 占据图：优先 NAV_STACK_PRIOR_MAP_YAML，其次工作区里的选择文件
  prior_yaml="${NAV_STACK_PRIOR_MAP_YAML:-}"
  if [ -z "$prior_yaml" ] && [ -s "$ws/PCD/prior_map_yaml.txt" ]; then
    prior_yaml="$(head -n 1 "$ws/PCD/prior_map_yaml.txt")"
  fi
  if [ -n "$prior_yaml" ] && [ -r "$prior_yaml" ]; then
    relocalization_args+=("prior_map_yaml:=$prior_yaml")
  fi
fi

if [ "${1:-}" = --check ]; then
  exit 0
fi

source "/opt/ros/$ros_distro/setup.bash"
source "$ws/install/setup.bash"
cd "$ws"
exec ros2 launch bringup astrall_navigation.launch.py "profile:=$profile" \
  "${chassis[@]}" "${relocalization_args[@]}" console:=false rosbridge:=false foxglove:=true \
  "foxglove_port:=${FOXGLOVE_PORT:-8765}"
