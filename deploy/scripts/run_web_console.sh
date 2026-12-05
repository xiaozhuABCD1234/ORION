#!/usr/bin/env bash
# 启动 ORION Web 控制台（web/console 的 Nitro 产物，默认 0.0.0.0:18090）。
# 导航与云台已合并为单一 Nuxt 应用：页面、/nav-api/** 与 /nav-ws/state 反代都由本进程提供，
# nav_web 后端只监听 127.0.0.1:18091。
set -eo pipefail

deploy_dir="$(cd "$(dirname "$0")/.." && pwd)"
orion_root="$(cd "$deploy_dir/.." && pwd)"
web_dir="${ORION_WEB_DIR:-$orion_root/web}"
console_dir="$web_dir/console"
entry="$console_dir/.output/server/index.mjs"

if [ ! -f "$entry" ]; then
  echo "未找到 $entry：请先运行 just --justfile deploy/justfile web-build（Node ≥ 20.19）" >&2
  exit 1
fi

node_bin="$(command -v node || true)"
if [ -z "$node_bin" ] && [ -x /usr/bin/node ]; then
  node_bin=/usr/bin/node
fi
if [ -z "$node_bin" ]; then
  echo "未找到 node：Web 控制台需要 Node ≥ 20.19，请用 nvm/NodeSource 安装" >&2
  exit 1
fi

# Nitro 直接读取 HOST/PORT，也接受 NITRO_HOST/NITRO_PORT 覆盖；两者保持同值
export HOST="${WEB_HOST:-0.0.0.0}"
export PORT="${WEB_PORT:-18090}"
export NITRO_HOST="${NITRO_HOST:-$HOST}"
export NITRO_PORT="${NITRO_PORT:-$PORT}"
# Nitro 反代目标：nav_web 的 REST /api/** 与 WebSocket /ws/state
export NAV_BACKEND="${NAV_BACKEND:-http://127.0.0.1:18091}"
export LICHTBLICK_PORT="${LICHTBLICK_PORT:-18092}"
export FOXGLOVE_PORT="${FOXGLOVE_PORT:-8765}"
# 云台配置等运行时数据；默认放在 web/.data（不进版本库）
export CAMERA_CONSOLE_DATA_DIR="${ORION_WEB_DATA:-$web_dir/.data}"

cd "$console_dir"
exec "$node_bin" .output/server/index.mjs
