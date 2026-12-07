#!/usr/bin/env bash
# Build on a remote aarch64 compile host. Falls back to the local build when
# ORION_BUILD_HOST is unset. The remote host is expected to have the same
# checkout path (set ORION_REMOTE_ROOT to override).
set -euo pipefail

# shellcheck source=lib/common.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/lib/common.sh"

HOST="${ORION_BUILD_HOST:-}"
REMOTE_ROOT="${ORION_REMOTE_ROOT:-$ORION_ROOT}"

usage() {
  cat <<'EOF'
usage: build_remote.sh [--host USER@HOST] [build_cross.sh options...]
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --host) HOST="${2:?}"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) break ;;
  esac
done

if [[ -z "$HOST" ]]; then
  exec "$REMOTE_DIR/cross/build_cross.sh" "$@"
fi

require_cmd ssh
printf -v remote_args '%q ' "$@"
log "remote build on $HOST:$REMOTE_ROOT"
ssh "$HOST" "cd '$REMOTE_ROOT' && ./remote/cross/build_cross.sh $remote_args"
