#!/usr/bin/env bash
# 安装 ORION 运行所需的 systemd 单元。
#   默认:        sudo ./install-systemd.sh [运行用户]
#   --dry-run:   只渲染到临时目录并校验，不写 /etc、不改服务
#                ./install-systemd.sh --dry-run
set -euo pipefail

dry_run=0
if [ "${1:-}" = "--dry-run" ]; then
  dry_run=1
  shift
fi

unit_user="${1:-${SUDO_USER:-}}"
if [ "$dry_run" -eq 0 ]; then
  if [ "$(id -u)" -ne 0 ]; then
    echo "需要 root 权限：sudo $0 [运行用户]" >&2
    exit 1
  fi
  if [ -z "$unit_user" ] || [ "$unit_user" = "root" ]; then
    echo "请指定运行 ORION 的普通用户，例如：sudo $0 xiaozhu" >&2
    exit 1
  fi
  if [[ ! "$unit_user" =~ ^[a-z_][a-z0-9_-]*$ ]]; then
    echo "无法为该用户名生成导航服务重启权限：$unit_user" >&2
    exit 1
  fi
fi

deploy_dir="$(cd "$(dirname "$0")" && pwd)"
orion_root="$(cd "$deploy_dir/.." && pwd)"
ws="${NAV_WS_DIR:-$orion_root/nav-ws}"

if [ ! -f "$ws/install/setup.bash" ]; then
  echo "警告：$ws/install/setup.bash 不存在，服务启动前请先构建 nav-ws" >&2
fi

# nav-web@（后端）与 orion-web@（Web 控制台）成对启用；先验定位/导航栈按需启动。
template_units=(nav-web@.service orion-web@.service nav-prior-map@.service nav-stack@.service orion-lichtblick.service)
enable_units=(nav-web@ orion-web@ nav-stack@)

sed_escape() {
  printf '%s' "$1" | sed 's/[&|\\]/\\&/g'
}

render_unit() {
  local unit="$1" out="$2"
  sed -e "s|@ORION_ROOT@|$(sed_escape "$orion_root")|g" \
      -e "s|@NAV_WS_DIR@|$(sed_escape "$ws")|g" \
      "$deploy_dir/systemd/$unit" >"$out"
  chmod 0644 "$out"
}

if [ "$dry_run" -eq 1 ]; then
  out_dir="$(mktemp -d)"
  trap 'rm -rf "$out_dir"' EXIT
  rendered=()
  for unit in "${template_units[@]}"; do
    render_unit "$unit" "$out_dir/$unit"
    rendered+=("$out_dir/$unit")
    echo "已渲染 $out_dir/$unit"
  done
  if command -v systemd-analyze >/dev/null 2>&1; then
    systemd-analyze verify "${rendered[@]}"
    echo "systemd-analyze verify 通过"
  else
    echo "未找到 systemd-analyze，跳过单元校验"
  fi
  echo "dry-run 完成：未写入 /etc，未启用服务。"
  exit 0
fi

unit_dir=/etc/systemd/system
restart_rule="$(mktemp)"
trap 'rm -f "$restart_rule"' EXIT
{
  printf '%s ALL=(root) NOPASSWD: /usr/bin/systemctl restart nav-stack@%s.service\n' \
    "$unit_user" "$unit_user"
  # 上位机切换先验地图后需要重启 nav_web 刷新地图/TF 状态
  printf '%s ALL=(root) NOPASSWD: /usr/bin/systemctl restart nav-web@%s.service\n' \
    "$unit_user" "$unit_user"
} >"$restart_rule"
visudo -cf "$restart_rule"
install -m 0440 "$restart_rule" "/etc/sudoers.d/orion-nav-stack-$unit_user"
install -d "$unit_dir"
for unit in "${template_units[@]}"; do
  render_unit "$unit" "$unit_dir/$unit"
  echo "已安装 $unit_dir/$unit"
done

systemctl daemon-reload
for unit in "${enable_units[@]}"; do
  systemctl enable "$unit$unit_user.service"
done
systemctl enable orion-lichtblick.service

cat <<EOF

完成。常用命令：
  sudo systemctl start  nav-web@$unit_user orion-web@$unit_user
  sudo systemctl start  orion-lichtblick
  sudo systemctl status nav-web@$unit_user orion-web@$unit_user
  sudo systemctl status orion-lichtblick
  journalctl -u nav-web@$unit_user -u orion-web@$unit_user -u orion-lichtblick -f
  sudo systemctl start  nav-prior-map@$unit_user   # 需要先验地图时手动启动

端口：orion-web 对外 18090，Lichtblick 对外 18092，Foxglove WebSocket 为 8765；
nav_web 后端仅监听 127.0.0.1:18091。

环境变量覆盖：/etc/orion/nav-ws.env（NAV_*）、/etc/orion/orion-web.env（WEB_* 等）、
/etc/orion/visualizer.env（LICHTBLICK_* / FOXGLOVE_*），变量见 deploy/README.md，
systemctl restart 后生效。

更新 Lichtblick 镜像：sudo docker pull ghcr.io/lichtblick-suite/lichtblick:latest，
然后 sudo systemctl restart orion-lichtblick。
EOF
