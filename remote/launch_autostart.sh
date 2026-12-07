#!/usr/bin/env bash
# Register the release entrypoint as a systemd service on the board.
#
#   launch_autostart.sh --workspace /opt/orion/current --enable
#   launch_autostart.sh --workspace ~/orion_deploy --status
#
# The unit runs <workspace>/orion/run.sh; run.sh itself refuses to start when
# DEPLOY_MANIFEST.toml is missing or a release is not active.
set -euo pipefail

WORKSPACE="${ORION_WORKSPACE:-$HOME/orion_deploy}"
NAME=""
ACTION="status"
DRY_RUN=0
UNIT_DIR="${ORION_UNIT_DIR:-/etc/systemd/system}"

usage() {
  cat <<'EOF'
usage: launch_autostart.sh [--workspace DIR] [--name NAME] [--enable|--disable|--status] [--dry-run]
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --workspace) WORKSPACE="${2:?}"; shift 2 ;;
    --name) NAME="${2:?}"; shift 2 ;;
    --enable) ACTION="enable"; shift ;;
    --disable) ACTION="disable"; shift ;;
    --status) ACTION="status"; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done

WORKSPACE="${WORKSPACE%/}"
if [[ "$WORKSPACE" == "~"* ]]; then
  WORKSPACE="${HOME}${WORKSPACE#\~}"
fi
if [[ "$WORKSPACE" == /* ]]; then
  # Keep a final symlink component (e.g. /opt/orion/current) so switching
  # current changes what systemd starts; resolve only the parent.
  WORKSPACE="$(cd "$(dirname "$WORKSPACE")" && pwd)/$(basename "$WORKSPACE")"
else
  WORKSPACE="$(readlink -f "$WORKSPACE")"
fi
[[ -x "$WORKSPACE/orion/run.sh" ]] || {
  echo "missing executable: $WORKSPACE/orion/run.sh" >&2
  exit 66
}

if [[ -z "$NAME" ]]; then
  NAME="$(basename "$(readlink -f "$WORKSPACE")")"
fi
NAME="${NAME//[^A-Za-z0-9_.-]/-}"
UNIT="orion_autostart_${NAME}.service"
UNIT_PATH="$UNIT_DIR/$UNIT"
USER_NAME="${ORION_USER:-${SUDO_USER:-$(id -un)}}"

unit_body() {
  cat <<EOF
[Unit]
Description=ORION autostart ($NAME)
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=$USER_NAME
WorkingDirectory=$WORKSPACE/orion
Environment=ORION_DATA_DIR=/var/lib/orion
ExecStart=$WORKSPACE/orion/run.sh
Restart=on-failure
RestartSec=3
KillMode=mixed
TimeoutStopSec=30

[Install]
WantedBy=multi-user.target
EOF
}

case "$ACTION" in
  status)
    if [[ -f "$UNIT_PATH" ]]; then
      echo "unit: $UNIT_PATH"
      systemctl is-enabled "$UNIT" 2>/dev/null || true
      systemctl is-active "$UNIT" 2>/dev/null || true
    else
      echo "not installed: $UNIT_PATH"
    fi
    ;;
  enable)
    if [[ "$DRY_RUN" == "1" ]]; then
      echo "# $UNIT_PATH"
      unit_body
      exit 0
    fi
    [[ "$(id -u)" -eq 0 ]] || { echo "run as root (sudo)" >&2; exit 77; }
    unit_body >"$UNIT_PATH"
    chmod 0644 "$UNIT_PATH"
    systemctl daemon-reload
    systemctl enable --now "$UNIT"
    echo "enabled $UNIT"
    ;;
  disable)
    if [[ "$DRY_RUN" == "1" ]]; then
      echo "would disable $UNIT"
      exit 0
    fi
    [[ "$(id -u)" -eq 0 ]] || { echo "run as root (sudo)" >&2; exit 77; }
    systemctl disable --now "$UNIT" 2>/dev/null || true
    rm -f "$UNIT_PATH"
    systemctl daemon-reload
    echo "disabled $UNIT"
    ;;
esac
