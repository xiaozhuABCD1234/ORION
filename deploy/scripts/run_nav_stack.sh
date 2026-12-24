#!/usr/bin/env bash
set -eo pipefail

deploy_dir="$(cd "$(dirname "$0")/.." && pwd)"
ws="${NAV_WS_DIR:-$(dirname "$deploy_dir")/nav-ws}"
ros_distro="${ROS_DISTRO:-jazzy}"
profile="${NAV_STACK_PROFILE:-}"

if [ "${NAV_STACK_CHASSIS:-sentry}" != sentry ]; then
  echo '此分支仅支持 sentry，请检查 /etc/orion/nav-stack.env' >&2
  exit 78
fi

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
  auto_start=false
  if [ "${NAV_STACK_REQUIRE_RELOCALIZATION:-1}" != "0" ]; then
    relocalization_args+=(require_relocalization:=true)
    auto_start=true
  fi
  # Required map TF defaults to boot-time localization on dual-lidar robots.
  auto_start="${NAV_STACK_DUAL_AUTO_START:-$auto_start}"
  case "$auto_start" in
    true|false) relocalization_args+=("dual_relocalization_auto_start:=$auto_start") ;;
    *) echo 'NAV_STACK_DUAL_AUTO_START 只接受 true 或 false' >&2; exit 78 ;;
  esac
  prior_yaml="${NAV_STACK_PRIOR_MAP_YAML:-}"
  if [ -n "$prior_yaml" ]; then
    if [ ! -f "$prior_yaml" ] || [ ! -r "$prior_yaml" ]; then
      echo 'NAV_STACK_PRIOR_MAP_YAML 指定的地图不可读' >&2
      exit 78
    fi
    relocalization_args+=("prior_map_yaml:=$prior_yaml")
  fi
fi

if [ "${1:-}" = --check ]; then
  exit 0
fi

source "/opt/ros/$ros_distro/setup.bash"
source "$ws/install/setup.bash"
cd "$ws"
exec ros2 launch bringup sentry_navigation.launch.py "profile:=$profile" \
  "web:=${NAV_STACK_WEB:-false}" \
  "nav_record:=${NAV_STACK_RECORD:-false}" "${relocalization_args[@]}"
