#!/usr/bin/env bash
# 安装 nav-ws 运行所需依赖。支持三种模式：
#   默认        安装缺失的系统依赖（需要 root 或 sudo）
#   --check     只检查，缺少必需依赖时返回非 0
#   --dry-run   打印将执行的命令，不改动系统
set -euo pipefail

ros_distro="${ROS_DISTRO:-jazzy}"
mode=apply
run_apt_update=1
with_udev=0

usage() {
  cat <<'EOF'
用法: sudo ./install-deps.sh [--check | --dry-run] [选项]

模式（互斥，默认安装）:
  --check        只检查依赖并报告，缺失必需项时退出码 1
  --dry-run      打印将要执行的命令，不修改系统

选项:
  --no-update     安装前不执行 apt-get update
  --with-udev     下载并安装 D435i/realsense 的 udev 规则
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
    --with-udev) with_udev=1 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知参数: $arg" >&2; usage >&2; exit 2 ;;
  esac
done

deploy_dir="$(cd "$(dirname "$0")" && pwd)"
orion_root="$(cd "$deploy_dir/.." && pwd)"
ws="${NAV_WS_DIR:-$orion_root/nav-ws}"

apt_pkgs=(
  "ros-${ros_distro}-robot-state-publisher"
  "ros-${ros_distro}-joint-state-publisher"
  "ros-${ros_distro}-xacro"
  "ros-${ros_distro}-pcl-ros"
  "ros-${ros_distro}-pcl-conversions"
  "ros-${ros_distro}-octomap-server"
  "ros-${ros_distro}-octomap-rviz-plugins"
  "ros-${ros_distro}-foxglove-bridge"
  "ros-${ros_distro}-realsense2-camera"
  "ros-${ros_distro}-nav2-map-server"
  "ros-${ros_distro}-nav2-lifecycle-manager"
  "ros-${ros_distro}-nav2-core"
  "ros-${ros_distro}-nav2-util"
  "ros-${ros_distro}-nav2-costmap-2d"
  "ros-${ros_distro}-nav2-mppi-controller"
  "ros-${ros_distro}-nav2-theta-star-planner"
  "ros-${ros_distro}-small-gicp-vendor"
  "ros-${ros_distro}-gz-sim-vendor"
  "ros-${ros_distro}-gz-plugin-vendor"
  "ros-${ros_distro}-gz-transport-vendor"
  "ros-${ros_distro}-gz-msgs-vendor"
  "libgtsam-dev"
  "nlohmann-json3-dev"
  "libpng-dev"
  "zlib1g-dev"
  "libzip-dev"
  "libssl-dev"
  "libboost-system-dev"
  "libboost-url-dev"
  "libyaml-cpp-dev"
  "libgtest-dev"
  "ffmpeg"
  "pkg-config"
  "git-lfs"
  "just"
)

is_installed() {
  # grep 读到底再退出，避免 pipefail 下生产者收到 SIGPIPE 导致误判
  dpkg-query -W -f='${db:Status-Abbrev}' "$1" 2>/dev/null | grep '^ii' >/dev/null
}

# Docker CE already supplies both engine and CLI and conflicts with docker.io.
if is_installed docker-ce && is_installed docker-ce-cli; then
  apt_pkgs+=(docker-ce docker-ce-cli)
else
  apt_pkgs+=(docker.io)
fi

have_gtsam() {
  pkg-config --exists gtsam 2>/dev/null && return 0
  ldconfig -p 2>/dev/null | grep 'libgtsam\.so' >/dev/null
}

node_ok() {
  command -v node >/dev/null 2>&1 || return 1
  node -e '
    const [a, b, c] = process.versions.node.split(".").map(Number);
    const ok = (a === 20 && (b > 19 || (b === 19 && c >= 0))) ||
               (a === 22 && b >= 12) || a > 22;
    process.exit(ok ? 0 : 1);
  ' >/dev/null 2>&1
}

udev_rule_present() {
  [ -f /etc/udev/rules.d/99-realsense-libusb.rules ] ||
    [ -f /usr/lib/udev/rules.d/99-realsense-libusb.rules ] ||
    [ -f /lib/udev/rules.d/99-realsense-libusb.rules ]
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

  if command -v node >/dev/null 2>&1; then
    if node_ok; then
      report_ok "node $(node --version)（满足 Nuxt 4 的 ≥20.19）"
    else
      report_warn "node $(node --version) 过旧：Nuxt 4 Web 控制台构建需 ≥20.19，建议 nvm/NodeSource 安装"
    fi
  else
    report_warn "未安装 node：web/console 无法构建，orion-web 服务也无法启动（需 Node ≥ 20.19）"
  fi

  local dep
  for dep in nlohmann_json libpng zlib libzip openssl; do
    if pkg-config --exists "$dep" 2>/dev/null; then
      report_ok "pkg-config $dep $(pkg-config --modversion "$dep")"
    else
      report_miss "pkg-config $dep（C++ 后端编译需要）"
      missing+=("$dep 开发包")
    fi
  done
  if [ -f /usr/include/boost/beast.hpp ]; then
    report_ok "boost/beast.hpp"
  else
    report_miss "boost/beast.hpp（libboost-system-dev）"
    missing+=("libboost-system-dev")
  fi
  if [ -f "$ws/src/nav_web/CMakeLists.txt" ]; then
    report_ok "$ws/src/nav_web/CMakeLists.txt"
  else
    report_warn "未找到 $ws/src/nav_web/CMakeLists.txt（NAV_WS_DIR 是否正确？）"
  fi

  if udev_rule_present; then
    report_ok "realsense udev 规则"
  else
    report_warn "未安装 realsense udev 规则；接 D435i 时用 --with-udev"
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

  if [ "$with_udev" -eq 1 ]; then
    install_udev_rules
  fi

  echo
  echo "下一步："
  echo "  just --justfile $deploy_dir/justfile build      # 构建 nav-ws（含 C++ 后端）"
  echo "  just --justfile $deploy_dir/justfile web-build  # 构建 Web 控制台（web/console）"
}

install_udev_rules() {
  local url="https://raw.githubusercontent.com/IntelRealSense/librealsense/master/scripts/99-realsense-libusb.rules"
  local dest=/etc/udev/rules.d/99-realsense-libusb.rules
  local tmp
  tmp="$(mktemp)"
  echo "+ 下载 realsense udev 规则 -> $dest"
  if [ "$mode" = dry-run ]; then
    echo "   [dry-run] curl -fsSL $url -o $tmp && install -m 0644 $tmp $dest && udevadm reload/trigger"
    rm -f "$tmp"
    return 0
  fi
  if ! command -v curl >/dev/null 2>&1; then
    echo "未找到 curl，无法下载 udev 规则；请手动从 librealsense 仓库获取。" >&2
    rm -f "$tmp"
    return 1
  fi
  if ! curl -fsSL "$url" -o "$tmp"; then
    echo "下载失败（网络受限）。手动步骤：" >&2
    echo "  1. 从 librealsense 的 scripts/99-realsense-libusb.rules 取文件" >&2
    echo "  2. sudo install -m 0644 99-realsense-libusb.rules $dest" >&2
    echo "  3. sudo udevadm control --reload-rules && sudo udevadm trigger" >&2
    rm -f "$tmp"
    return 1
  fi
  as_root install -m 0644 "$tmp" "$dest"
  rm -f "$tmp"
  as_root udevadm control --reload-rules
  as_root udevadm trigger
  echo "已安装 udev 规则；重新插拔 D435i 生效。"
}

case "$mode" in
  check) check_deps ;;
  dry-run) install_deps ;;
  apply) install_deps ;;
esac
