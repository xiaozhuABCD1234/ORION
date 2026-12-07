#!/usr/bin/env bash
# One-time board bootstrap: runtime packages, orion user, data dirs, docker.
# Does not install Node or build tools; the release carries its own Node.
set -euo pipefail

# shellcheck source=lib/common.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/lib/common.sh"

USER_NAME="${ORION_USER:-orion}"
WITH_UDEV=0
DRY_RUN=0

usage() {
  cat <<'EOF'
usage: sudo setup_board_first_boot.sh [--user NAME] [--with-udev] [--dry-run]
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --user) USER_NAME="${2:?}"; shift 2 ;;
    --with-udev) WITH_UDEV=1; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "unknown argument: $1" ;;
  esac
done

run() {
  if [[ "$DRY_RUN" == "1" ]]; then
    printf '+'; printf ' %q' "$@"; printf '\n'
  else
    "$@"
  fi
}

if [[ "$DRY_RUN" != "1" && "$(id -u)" -ne 0 ]]; then
  die "run as root (sudo)"
fi

run apt-get update
run apt-get install -y --no-install-recommends \
  rsync unzip systemd ffmpeg docker.io

if ! getent passwd "$USER_NAME" >/dev/null 2>&1; then
  run useradd --create-home --shell /bin/bash "$USER_NAME"
fi
run usermod -aG docker "$USER_NAME" || true

run install -d -m 0755 -o "$USER_NAME" -g "$USER_NAME" \
  /var/lib/orion /var/lib/orion/bags /var/lib/orion/maps /var/lib/orion/log

run install -d -m 0755 /etc/orion

# ROS Jazzy runtime dependencies (idempotent; --no-update keeps apt cache warm).
deps_args=(--no-update)
[[ "$WITH_UDEV" == "1" ]] && deps_args+=(--with-udev)
if [[ "$DRY_RUN" == "1" ]]; then
  echo "would: $REMOTE_DIR/install-deps.sh ${deps_args[*]}"
else
  "$REMOTE_DIR/install-deps.sh" "${deps_args[@]}"
fi

run systemctl enable --now docker

log "board bootstrap done: user=$USER_NAME data=/var/lib/orion"
