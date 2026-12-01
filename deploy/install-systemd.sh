#!/usr/bin/env bash
# 安装 nav-ws 运行所需的 systemd 单元。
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
    echo "请指定运行 nav-ws 的普通用户，例如：sudo $0 xiaozhu" >&2
    exit 1
  fi
fi

deploy_dir="$(cd "$(dirname "$0")" && pwd)"
orion_root="$(cd "$deploy_dir/.." && pwd)"
ws="${NAV_WS_DIR:-$orion_root/nav-ws}"

if [ ! -f "$ws/install/setup.bash" ]; then
  echo "警告：$ws/install/setup.bash 不存在，服务启动前请先构建 nav-ws" >&2
fi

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
  for unit in nav-web@.service nav-prior-map@.service; do
    render_unit "$unit" "$out_dir/$unit"
    echo "已渲染 $out_dir/$unit"
  done
  if command -v systemd-analyze >/dev/null 2>&1; then
    systemd-analyze verify "$out_dir/nav-web@.service" "$out_dir/nav-prior-map@.service"
    echo "systemd-analyze verify 通过"
  else
    echo "未找到 systemd-analyze，跳过单元校验"
  fi
  echo "dry-run 完成：未写入 /etc，未启用服务。"
  exit 0
fi

unit_dir=/etc/systemd/system
install -d "$unit_dir"
for unit in nav-web@.service nav-prior-map@.service; do
  render_unit "$unit" "$unit_dir/$unit"
  echo "已安装 $unit_dir/$unit"
done

systemctl daemon-reload
systemctl enable "nav-web@$unit_user.service"

cat <<EOF

完成。常用命令：
  sudo systemctl start  nav-web@$unit_user
  sudo systemctl status nav-web@$unit_user
  journalctl -u nav-web@$unit_user -f
  sudo systemctl start  nav-prior-map@$unit_user   # 需要先验地图时手动启动

环境变量覆盖：参考 deploy/systemd/nav-ws.env.example，
写入 /etc/orion/nav-ws.env 后 systemctl restart 生效。
EOF
