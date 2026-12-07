#!/usr/bin/env bash
# Deploy one artifact to one or all boards.
#
# Dev:     rsync to ~/orion_deploy (default)
# Release: rsync to /opt/orion/release/<tag>, write manifest, optionally activate
#          and register orion_autostart_<name>.service.
set -euo pipefail

# shellcheck source=lib/common.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/lib/common.sh"

BOARD=""
ALL=0
RELEASE=""
ACTIVATE=0
AUTOSTART=""
BUILD=0
CLIENT=""
SOURCE=""
DRY_RUN=0
FORCE_DEV=0

usage() {
  cat <<'EOF'
usage: deploy_to_boards.sh [--board BOARD | --all] [options]

  --release TAG     install under /opt/orion/release/TAG (immutable)
  --activate        point /opt/orion/current at TAG (implies --release)
  --autostart MODE  enable | disable orion_autostart_<name>.service
  --build           build/package before deploying
  --source MODE     package source: colcon | bazel (default: platform)
  --client web      package the demo client (opt-in)
  --test            force dev destination even with --release
  --dry-run
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --board) BOARD="${2:?}"; shift 2 ;;
    --all) ALL=1; shift ;;
    --release) RELEASE="${2:?}"; shift 2 ;;
    --activate) ACTIVATE=1; shift ;;
    --autostart) AUTOSTART="${2:?}"; shift 2 ;;
    --build) BUILD=1; shift ;;
    --source) SOURCE="${2:?}"; shift 2 ;;
    --client) CLIENT="${2:?}"; shift 2 ;;
    --test) FORCE_DEV=1; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "unknown argument: $1" ;;
  esac
done

[[ "$ALL" == "1" || -n "$BOARD" ]] || die "--board or --all is required"
[[ -z "$AUTOSTART" || "$AUTOSTART" == "enable" || "$AUTOSTART" == "disable" ]] || \
  die "--autostart must be enable or disable"
if [[ "$ACTIVATE" == "1" && -z "$RELEASE" ]]; then
  die "--activate requires --release TAG"
fi
if [[ "$FORCE_DEV" == "1" ]]; then
  RELEASE=""
  ACTIVATE=0
fi
if [[ -n "$RELEASE" && "$AUTOSTART" == "enable" && "$ACTIVATE" != "1" ]]; then
  die "--autostart enable with --release requires --activate"
fi

TAG="${RELEASE:-$(default_version)}"
TAG="${TAG//\//-}"
COMMIT="$(git -C "$ORION_ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown)"

if [[ "$ALL" == "1" ]]; then
  mapfile -t boards < <(python3 "$TARGETS_PY" boards)
else
  boards=("$BOARD")
fi

for board in "${boards[@]}"; do
  host="$(target_field "$board" host)"
  user="$(target_field "$board" user)"
  profile="$(target_field "$board" profile)"
  artifact_root="$(target_field "$board" artifact_root)"
  artifact="$ORION_ROOT/$artifact_root/$board"
  release_root="$(target_field "$board" release_root)"
  dev_dest="$(target_field "$board" dev_dest)"

  if [[ "$BUILD" == "1" || ! -d "$artifact/orion" ]]; then
    platform="$(python3 "$TARGETS_PY" builds | awk -v b="$board" '$1 == b { print $2 }')"
    source="${SOURCE:-colcon}"
    [[ -z "$SOURCE" && "$platform" == "arm64" ]] && source="bazel"
    package_args=(--board "$board" --version "$TAG" --source "$source")
    [[ -n "$CLIENT" ]] && package_args+=(--client "$CLIENT")
    if [[ "$DRY_RUN" == "1" ]]; then
      echo "would package: $REMOTE_DIR/package_orion.sh ${package_args[*]}"
    else
      "$REMOTE_DIR/package_orion.sh" "${package_args[@]}"
    fi
  fi
  [[ "$DRY_RUN" == "1" || -d "$artifact/orion" ]] || die "missing artifact $artifact/orion"

  if [[ -n "$RELEASE" ]]; then
    dest="$release_root/release/$TAG"
    rsync_path="sudo rsync"
    remote_prepare="sudo mkdir -p '$dest' && sudo chown -R '$user':'$user' '$dest'"
  else
    dest="$dev_dest"
    rsync_path="rsync"
    if [[ "$DRY_RUN" != "1" ]]; then
      # Expand ~ on the board so every later path is absolute.
      ssh "$user@$host" "mkdir -p $dest/orion"
      dest="$(ssh "$user@$host" "cd $dest && pwd")"
    fi
    remote_prepare="mkdir -p '$dest/orion'"
  fi

  log "deploy board=$board host=$host dest=$dest"
  if [[ "$DRY_RUN" == "1" ]]; then
    echo "would: ssh $user@$host \"$remote_prepare\""
    echo "would: rsync -az --delete --exclude log --exclude DEPLOY_MANIFEST.toml --exclude .release_tag $artifact/orion/ $user@$host:$dest/orion/"
    echo "would: write $dest/orion/DEPLOY_MANIFEST.toml last"
    [[ -n "$RELEASE" ]] && echo "would: write $dest/orion/.release_tag"
    [[ "$ACTIVATE" == "1" ]] && echo "would: ln -sfn $dest $release_root/current"
    [[ -n "$AUTOSTART" ]] && echo "would: launch_autostart.sh --workspace $dest --$AUTOSTART"
    continue
  fi

  ssh "$user@$host" "$remote_prepare"
  rsync -az --delete \
    --exclude log \
    --exclude DEPLOY_MANIFEST.toml \
    --exclude .release_tag \
    --rsync-path="$rsync_path" \
    "$artifact/orion/" "$user@$host:$dest/orion/"

  manifest="$(mktemp)"
  cat >"$manifest" <<EOF
tag = "$TAG"
commit = "$COMMIT"
board = "$board"
profile = "$profile"
version = "$TAG"
created_at = "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
source = "deploy_to_boards"
EOF

  # Manifest is the commit point: write it only after rsync succeeded.
  if [[ -n "$RELEASE" ]]; then
    ssh "$user@$host" "sudo tee '$dest/orion/DEPLOY_MANIFEST.toml' >/dev/null" <"$manifest"
    ssh "$user@$host" "printf '%s\n' '$TAG' | sudo tee '$dest/orion/.release_tag' >/dev/null"
  else
    ssh "$user@$host" "cat > '$dest/orion/DEPLOY_MANIFEST.toml'" <"$manifest"
  fi
  rm -f "$manifest"

  if [[ "$ACTIVATE" == "1" ]]; then
    ssh "$user@$host" "sudo ln -sfn '$dest' '$release_root/current'"
    log "activated $release_root/current -> $dest"
  fi

  if [[ -n "$AUTOSTART" ]]; then
    name_args=()
    if [[ -n "$RELEASE" ]]; then
      # One stable unit name across releases; run.sh checks current itself.
      name_args=(--name current)
      workspace="$release_root/current"
    else
      workspace="$(ssh "$user@$host" "cd $dest 2>/dev/null && pwd")"
    fi
    ssh "$user@$host" "sudo bash -s -- --workspace '$workspace' ${name_args[*]} --$AUTOSTART" \
      <"$REMOTE_DIR/launch_autostart.sh"
  fi

  log "deployed $board: $dest"
done
