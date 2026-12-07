#!/usr/bin/env bash
# Stage deploy/<artifact>/orion from the current colcon prefix or Bazel outputs.
#
# Layout follows cyan's package_cyanos.sh:
#   orion/{bin,lib64,share,config,env.sh,run.sh,exe.list,DEPLOY_VERSION}
# The demo client is opt-in: --client web.
set -euo pipefail

# shellcheck source=lib/common.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/lib/common.sh"

BOARD=""
ARTIFACT=""
SOURCE="colcon"
VERSION=""
OUT=""
CLIENTS=""
DRY_RUN=0

usage() {
  cat <<'EOF'
usage: package_orion.sh --board BOARD [options]

  --board BOARD       nuc | rk3588 | orin
  --artifact NAME     default: BOARD
  --source MODE       colcon (default, migration) | bazel
  --client NAME       optional client: web (repeatable)
  --version VERSION   default: git describe / timestamp
  --out DIR           default: deploy
  --dry-run
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --board) BOARD="${2:?}"; shift 2 ;;
    --artifact) ARTIFACT="${2:?}"; shift 2 ;;
    --source) SOURCE="${2:?}"; shift 2 ;;
    --client) CLIENTS="${CLIENTS} ${2:?}"; shift 2 ;;
    --version) VERSION="${2:?}"; shift 2 ;;
    --out) OUT="${2:?}"; shift 2 ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "unknown argument: $1" ;;
  esac
done

[[ -n "$BOARD" ]] || die "--board is required"
[[ "$SOURCE" == "colcon" || "$SOURCE" == "bazel" ]] || die "--source must be colcon or bazel"

PROFILE="$(target_field "$BOARD" profile)"
PLATFORM="$(python3 "$TARGETS_PY" builds | awk -v b="$BOARD" '$1 == b { print $2 }')"
[[ -n "$PLATFORM" ]] || die "board $BOARD is not in build_targets.yaml"
ARTIFACT="${ARTIFACT:-$BOARD}"
VERSION="${VERSION:-$(default_version)}"
OUT="${OUT:-$ORION_ROOT/deploy}"
PREFIX="$OUT/$ARTIFACT/orion"

log "package board=$BOARD platform=$PLATFORM source=$SOURCE version=$VERSION"
log "output $PREFIX"

if [[ "$DRY_RUN" == "1" ]]; then
  echo "would stage $PREFIX"
  exit 0
fi

if [[ "$SOURCE" == "colcon" ]]; then
  [[ -f "$ORION_ROOT/install/setup.bash" ]] || \
    die "install/setup.bash missing; run 'just build' first (or use --source bazel)"
fi

rm -rf "$OUT/$ARTIFACT"
mkdir -p "$PREFIX"/{bin,lib64,share,config,log,clients}

if [[ "$SOURCE" == "colcon" ]]; then
  log "copy colcon prefix from install/"
  # colcon defaults to an isolated install: install/<pkg>/{lib,share,bin}.
  if [[ -d "$ORION_ROOT/install/lib" ]]; then
    cp -a "$ORION_ROOT/install/lib/." "$PREFIX/lib64/"
    cp -a "$ORION_ROOT/install/share/." "$PREFIX/share/"
    [[ -d "$ORION_ROOT/install/bin" ]] && cp -a "$ORION_ROOT/install/bin/." "$PREFIX/bin/"
  fi
  for pkg in "$ORION_ROOT"/install/*/; do
    [[ -d "$pkg" ]] || continue
    [[ -d "$pkg/lib" ]] && cp -a "$pkg/lib/." "$PREFIX/lib64/"
    [[ -d "$pkg/share" ]] && cp -a "$pkg/share/." "$PREFIX/share/"
    [[ -d "$pkg/bin" ]] && cp -a "$pkg/bin/." "$PREFIX/bin/"
  done

  # Expose package executables (install/lib/<pkg>/<exe>) through bin/.
  while IFS= read -r -d '' exe; do
    rel="${exe#"$PREFIX/lib64/"}"
    name="$(basename "$exe")"
    [[ -e "$PREFIX/bin/$name" ]] || ln -s "../lib64/$rel" "$PREFIX/bin/$name"
  done < <(find "$PREFIX/lib64" -type f -perm -111 ! -name '*.so*' -print0)
else
  log "build Bazel outputs"
  BAZEL_ARGS=(build "--config=$PLATFORM" "--config=$PROFILE" "--config=board_opt" "--strip=always")
  if [[ "$PLATFORM" == "arm64" ]]; then
    : "${ORION_SYSROOT:=/opt/orion/sysroot/arm64}"
    BAZEL_ARGS+=("--repo_env=ORION_SYSROOT=$ORION_SYSROOT")
  fi
  bazel "${BAZEL_ARGS[@]}" //ros/src/... //modules/...

  BIN_DIR="$(bazel info bazel-bin "${BAZEL_ARGS[@]:1}" 2>/dev/null || bazel info bazel-bin)"
  log "collect Bazel binaries from $BIN_DIR"

  while IFS= read -r -d '' lib; do
    dest="$PREFIX/lib64/$(basename "$lib")"
    [[ -e "$dest" ]] && continue
    cp -L "$lib" "$dest"
    chmod 0644 "$dest"
  done < <(find "$BIN_DIR/ros/src" "$BIN_DIR/modules" -type f -name '*.so*' -print0 2>/dev/null)

  # ros2_cc_binary creates _<name>_cc; only these are node executables
  # (test binaries and .pic.o objects also live in bazel-bin).
  while IFS= read -r -d '' exe; do
    name="$(basename "$exe")"
    name="${name#_}"
    name="${name%_cc}"
    install -m 0755 "$exe" "$PREFIX/bin/$name"
  done < <(find "$BIN_DIR/ros/src" -type f -name '_*_cc' -perm -111 -print0 2>/dev/null)

  # Build a minimal ament prefix from package sources: launch/config/urdf/plugin
  # data are needed by ros2 launch and pluginlib.
  for pkgdir in "$ORION_ROOT"/ros/src/*; do
    [[ -f "$pkgdir/package.xml" ]] || continue
    pkg="$(basename "$pkgdir")"
    mkdir -p "$PREFIX/share/$pkg" "$PREFIX/share/ament_index/resource_index/packages"
    : >"$PREFIX/share/ament_index/resource_index/packages/$pkg"
    for sub in config launch rviz urdf world models scripts; do
      [[ -d "$pkgdir/$sub" ]] && cp -a "$pkgdir/$sub" "$PREFIX/share/$pkg/"
    done
    [[ -f "$pkgdir/plugins.xml" ]] && cp -a "$pkgdir/plugins.xml" "$PREFIX/share/$pkg/"
  done
fi

# Board profile and visualization layout.
cp -a "$ORION_ROOT/config/visualization" "$PREFIX/config/"
if [[ -f "$ORION_ROOT/config/boards/$BOARD.env" ]]; then
  cp -a "$ORION_ROOT/config/boards/$BOARD.env" "$PREFIX/config/board.env"
else
  cat >"$PREFIX/config/board.env" <<EOF
ORION_BOARD=$BOARD
ORION_PROFILE=$PROFILE
EOF
fi

# Runtime scripts.
sed -e "s|@ORION_BOARD@|$BOARD|g" \
    -e "s|@ORION_PROFILE@|$PROFILE|g" \
    -e "s|@ORION_VERSION@|$VERSION|g" \
    "$REMOTE_DIR/orion/env.sh.template" >"$PREFIX/env.sh"
sed -e "s|@ORION_BOARD@|$BOARD|g" \
    -e "s|@ORION_PROFILE@|$PROFILE|g" \
    -e "s|@ORION_VERSION@|$VERSION|g" \
    "$REMOTE_DIR/orion/run.sh.template" >"$PREFIX/run.sh"
cp "$REMOTE_DIR/orion/exe.list" "$PREFIX/exe.list"
chmod +x "$PREFIX/run.sh" "$PREFIX/env.sh"

# Optional demo client. Never part of the core release.
for client in $CLIENTS; do
  case "$client" in
    web)
      web_root="$ORION_ROOT/clients/web"
      [[ -f "$web_root/console/.output/server/index.mjs" ]] || \
        die "demo client not built: run 'just deploy web-build'"
      node_bin="$(command -v node || true)"
      [[ -n "$node_bin" ]] || die "node not found; cannot package --client web"
      mkdir -p "$PREFIX/clients/web/console" "$PREFIX/clients/web/node/bin"
      cp -a "$web_root/console/.output" "$PREFIX/clients/web/console/"
      cp -aL "$node_bin" "$PREFIX/clients/web/node/bin/node"
      ;;
    *) die "unknown client: $client" ;;
  esac
done

cat >"$PREFIX/DEPLOY_VERSION" <<EOF
version=$VERSION
board=$BOARD
profile=$PROFILE
platform=$PLATFORM
source=$SOURCE
commit=$(git -C "$ORION_ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown)
built_at=$(date -u +%Y-%m-%dT%H:%M:%SZ)
clients=${CLIENTS# }
EOF

du -sh "$OUT/$ARTIFACT"
log "package ready: $OUT/$ARTIFACT"
