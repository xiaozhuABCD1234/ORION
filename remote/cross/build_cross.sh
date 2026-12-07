#!/usr/bin/env bash
# Build every board in build_targets.yaml. x86 builds on the host; arm64 uses
# the aarch64 sysroot (--config=arm64). With --package, stage each artifact.
set -euo pipefail

# shellcheck source=../lib/common.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../lib" && pwd)/common.sh"

BOARD=""
PACKAGE=0
SKIP_BUILD=0
DRY_RUN=0
VERSION=""

usage() {
  cat <<'EOF'
usage: build_cross.sh [--board BOARD] [--package] [--skip-build] [--version V] [--dry-run]
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --board) BOARD="${2:?}"; shift 2 ;;
    --package) PACKAGE=1; shift ;;
    --skip-build) SKIP_BUILD=1; shift ;;
    --version) VERSION="${2:?}"; shift 2 ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "unknown argument: $1" ;;
  esac
done

VERSION="${VERSION:-$(default_version)}"
mapfile -t builds < <(python3 "$TARGETS_PY" builds)
[[ "${#builds[@]}" -gt 0 ]] || die "no builds in build_targets.yaml"

for line in "${builds[@]}"; do
  read -r board platform profile <<<"$line"
  [[ -z "$BOARD" || "$BOARD" == "$board" ]] || continue
  log "build board=$board platform=$platform profile=$profile version=$VERSION"

  if [[ "$SKIP_BUILD" != "1" ]]; then
    bazel_args=(build "--config=$platform" "--config=$profile" "--config=board_opt")
    if [[ "$platform" == "arm64" ]]; then
      : "${ORION_SYSROOT:=/opt/orion/sysroot/arm64}"
      [[ -d "$ORION_SYSROOT" ]] || die "missing arm64 sysroot: $ORION_SYSROOT (run docker/sysroot/export.sh)"
      bazel_args+=("--repo_env=ORION_SYSROOT=$ORION_SYSROOT")
    fi
    if [[ "$DRY_RUN" == "1" ]]; then
      echo "would: bazel ${bazel_args[*]} //bazel/... //modules/... //ros/..."
    else
      bazel "${bazel_args[@]}" //bazel/... //modules/... //ros/...
    fi
  fi

  if [[ "$PACKAGE" == "1" ]]; then
    package_args=(--board "$board" --source bazel --version "$VERSION")
    if [[ "$DRY_RUN" == "1" ]]; then
      echo "would: $REMOTE_DIR/package_orion.sh ${package_args[*]}"
    else
      "$REMOTE_DIR/package_orion.sh" "${package_args[@]}"
      "$REMOTE_DIR/collect_orion_libs.sh" --artifact "$board" --allow-missing || true
    fi
  fi
done
