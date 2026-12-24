#!/usr/bin/env bash
# 安装 nav-ws 运行所需依赖。支持三种模式：
#   默认        安装缺失的系统依赖（需要 root 或 sudo）
#   --check     只检查，缺少必需依赖时返回非 0
#   --dry-run   打印将执行的命令，不改动系统
set -euo pipefail

ros_distro="${ROS_DISTRO:-jazzy}"
mode=apply
run_apt_update=1

usage() {
  cat <<'EOF'
用法: sudo ./install-deps.sh [--check | --dry-run] [选项]

模式（互斥，默认安装）:
  --check        只检查依赖并报告，缺失必需项时退出码 1
  --dry-run      打印将要执行的命令，不修改系统

选项:
  --no-update     安装前不执行 apt-get update
  -h, --help      显示帮助

环境变量:
  ROS_DISTRO      默认 jazzy
EOF
}

for arg in "$@"; do
  case "$arg" in
    --check) mode=check ;;
    --dry-run) mode=dry-run ;;
    --no-update) run_apt_update=0 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知参数: $arg" >&2; usage >&2; exit 2 ;;
  esac
done

deploy_dir="$(cd "$(dirname "$0")" && pwd)"
ws="${NAV_WS_DIR:-$(dirname "$deploy_dir")/nav-ws}"
bridge_pkg="ros-${ros_distro}-foxglove-bridge"
bridge_local="$ws/.deps/foxglove-3.7.1"

apt_pkgs=(
  "$bridge_pkg"
  "ros-${ros_distro}-tf2-ros-py"
  "ros-${ros_distro}-tf2-geometry-msgs"
  "ros-${ros_distro}-rviz2"
  "ros-${ros_distro}-ros-gz-bridge"
  "ros-${ros_distro}-rosbag2-storage-mcap"
  "ros-${ros_distro}-rosbag2-cpp"
  "ros-${ros_distro}-rosbag2-py"
  "ros-${ros_distro}-ackermann-msgs"
  "python3-pyqt5"
  "python3-scipy"
  "python3-opencv"
  "ros-${ros_distro}-robot-state-publisher"
  "ros-${ros_distro}-pcl-ros"
  "ros-${ros_distro}-pcl-conversions"
  "ros-${ros_distro}-nav2-map-server"
  "ros-${ros_distro}-nav2-lifecycle-manager"
  "ros-${ros_distro}-small-gicp-vendor"
  "ros-${ros_distro}-gz-sim-vendor"
  "ros-${ros_distro}-gz-plugin-vendor"
  "ros-${ros_distro}-gz-transport-vendor"
  "ros-${ros_distro}-gz-msgs-vendor"
  "libgtsam-dev"
  "libboost-system-dev"
  "libyaml-cpp-dev"
  "libgtest-dev"
  "pkg-config"
  "curl"
  "git-lfs"
  "just"
)

# 3.6.x 接受 client_topic_whitelist 参数但不执行检查。旧版 Jazzy 镜像站
# 尚未同步时只在本工作区解包已校验的 ROS 构建，不切换整机的 apt 源。
have_bridge() {
  local version
  version="$(dpkg-query -W -f='${Version}' "$bridge_pkg" 2>/dev/null || true)"
  if is_installed "$bridge_pkg" && dpkg --compare-versions "$version" ge 3.7.0; then
    return 0
  fi
  [ -x "$bridge_local/opt/ros/$ros_distro/lib/foxglove_bridge/foxglove_bridge" ]
}

ensure_bridge() {
  have_bridge && return 0
  local arch filename sha tmp
  arch="$(dpkg --print-architecture)"
  case "$ros_distro:$arch" in
    jazzy:amd64)
      filename=ros-jazzy-foxglove-bridge_3.7.1-1noble.20261216.041145_amd64.deb
      sha=ae1cc29e588434fcc4df98be7c52d63536429846a05f3765fece8c10c1af25b1 ;;
    jazzy:arm64)
      filename=ros-jazzy-foxglove-bridge_3.7.1-1noble.20261217.051532_arm64.deb
      sha=665bd153065a193c6098d99ce02c4ea7db1e179f585420d9d977a15e9c9f37af ;;
    *) echo "Web 需要 $bridge_pkg >= 3.7.0" >&2; return 1 ;;
  esac
  echo "系统 Bridge 低于 3.7.0 时，安装工作区依赖 $filename"
  [ "$mode" != dry-run ] || return 0
  mkdir -p "$ws/.deps"
  tmp="$(mktemp -d "$ws/.deps/bridge.XXXXXXXX")"
  (
    trap 'rm -rf "$tmp"' EXIT
    curl --fail --location --retry 2 --max-time 120 -o "$tmp/bridge.deb" \
      "https://repo.ros2.org/ubuntu/testing/pool/main/r/$bridge_pkg/$filename"
    echo "$sha  $tmp/bridge.deb" | sha256sum --check
    dpkg-deb -x "$tmp/bridge.deb" "$tmp/package"
    mv -T "$tmp/package" "$bridge_local"
  )
}

is_installed() {
  # grep 读到底再退出，避免 pipefail 下生产者收到 SIGPIPE 导致误判
  dpkg-query -W -f='${db:Status-Abbrev}' "$1" 2>/dev/null | grep '^ii' >/dev/null
}

have_gtsam() {
  pkg-config --exists gtsam 2>/dev/null && return 0
  ldconfig -p 2>/dev/null | grep 'libgtsam\.so' >/dev/null
}

as_root() {
  if [ "$(id -u)" -eq 0 ]; then
    "$@"
  elif command -v sudo >/dev/null 2>&1; then
    sudo "$@"
  else
    echo "需要 root 权限且未找到 sudo：$*" >&2
    return 1
  fi
}

report_ok() { printf '  [ok]   %s\n' "$*"; }
report_miss() { printf '  [miss] %s\n' "$*"; }
report_warn() { printf '  [warn] %s\n' "$*"; }

check_deps() {
  local missing=() pkg

  echo "== ROS 与系统依赖（ROS_DISTRO=$ros_distro）=="
  for pkg in "${apt_pkgs[@]}"; do
    if is_installed "$pkg"; then
      report_ok "$pkg"
    else
      report_miss "$pkg"
      missing+=("$pkg")
    fi
  done

  echo "== 构建与运行时组件 =="
  if have_bridge; then
    report_ok "foxglove_bridge >= 3.7.0（系统或哨兵工作区）"
  else
    report_miss "需要 foxglove_bridge >= 3.7.0 才能限制浏览器发布"
    missing+=("foxglove_bridge >= 3.7.0")
  fi
  if have_gtsam; then
    report_ok "GTSAM（pkg-config 或 ldconfig 可见）"
  else
    report_warn "GTSAM 不可见：安装 libgtsam-dev，或按 nav-ws/README 源码装到 /usr/local"
  fi

  if [ -f "/opt/ros/$ros_distro/setup.bash" ]; then
    report_ok "/opt/ros/$ros_distro/setup.bash"
  else
    report_miss "/opt/ros/$ros_distro/setup.bash"
    missing+=("ROS 2 $ros_distro（ros-${ros_distro}-ros-base）")
  fi

  if [ -f /usr/include/boost/asio.hpp ]; then
    report_ok "boost/asio.hpp"
  else
    report_miss "boost/asio.hpp（libboost-system-dev）"
    missing+=("libboost-system-dev")
  fi

  if [ "${#missing[@]}" -gt 0 ]; then
    echo
    echo "缺少 ${#missing[@]} 项必需依赖。安装：sudo $0"
    return 1
  fi
  echo
  echo "必需依赖齐全。"
  return 0
}

install_deps() {
  local missing=() pkg
  for pkg in "${apt_pkgs[@]}"; do
    is_installed "$pkg" || missing+=("$pkg")
  done

  if [ "${#missing[@]}" -eq 0 ]; then
    echo "系统依赖已齐全，无需安装。"
  else
    echo "将安装 ${#missing[@]} 个包："
    printf '  %s\n' "${missing[@]}"
    if [ "$run_apt_update" -eq 1 ]; then
      echo "+ apt-get update"
      [ "$mode" = dry-run ] || as_root apt-get update
    fi
    if [ "$mode" = dry-run ]; then
      echo "+ apt-get install -y ${missing[*]}"
    else
      as_root apt-get install -y "${missing[@]}"
    fi
  fi

  ensure_bridge
  echo
  echo "下一步："
  echo "  just --justfile $deploy_dir/justfile build      # 构建 nav-ws"
}

case "$mode" in
  check) check_deps ;;
  dry-run) install_deps ;;
  apply) install_deps ;;
esac
