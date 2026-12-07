#!/usr/bin/env bash
# Shared helpers for remote/ scripts. Source only; do not execute.
set -euo pipefail

ORION_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
REMOTE_DIR="$ORION_ROOT/remote"
TARGETS_PY="$REMOTE_DIR/lib/targets.py"

die() { printf 'error: %s\n' "$*" >&2; exit 1; }
log() { printf '[orion] %s\n' "$*" >&2; }
warn() { printf '[orion] warning: %s\n' "$*" >&2; }

require_cmd() {
  command -v "$1" >/dev/null 2>&1 || die "required command not found: $1"
}

target_field() {
  local board="$1" field="$2"
  python3 "$TARGETS_PY" board "$board" "$field"
}

artifact_dir() {
  local board="$1"
  local root
  root="$(target_field "$board" artifact_root)"
  printf '%s/%s' "$ORION_ROOT/$root" "$board"
}

default_version() {
  if [[ -n "${ORION_VERSION:-}" ]]; then
    printf '%s' "$ORION_VERSION"
  elif git -C "$ORION_ROOT" describe --tags --always --dirty 2>/dev/null; then
    :
  else
    date +%Y%m%d-%H%M%S
  fi
}

run_or_print() {
  if [[ "${DRY_RUN:-0}" == "1" ]]; then
    printf '+'; printf ' %q' "$@"; printf '\n'
  else
    "$@"
  fi
}
