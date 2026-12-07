#!/usr/bin/env bash
# Install an OTA zip on a board. The zip contains orion/ and DEPLOY_VERSION.
# Writes DEPLOY_MANIFEST.toml last, then optionally activates the release.
set -euo pipefail

ZIP=""
TAG=""
BOARD=""
ACTIVATE=0
RELEASE_ROOT="${ORION_RELEASE_ROOT:-/opt/orion}"
DRY_RUN=0

usage() {
  cat <<'EOF'
usage: ota_install.sh --zip FILE --tag TAG [--board BOARD] [--activate] [--dry-run]
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --zip) ZIP="${2:?}"; shift 2 ;;
    --tag) TAG="${2:?}"; shift 2 ;;
    --board) BOARD="${2:?}"; shift 2 ;;
    --activate) ACTIVATE=1; shift ;;
    --release-root) RELEASE_ROOT="${2:?}"; shift 2 ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done

[[ -n "$ZIP" && -f "$ZIP" ]] || { echo "--zip FILE is required" >&2; exit 2; }
[[ -n "$TAG" ]] || { echo "--tag TAG is required" >&2; exit 2; }
TAG="${TAG//\//-}"
DEST="$RELEASE_ROOT/release/$TAG"

if [[ "$DRY_RUN" == "1" ]]; then
  echo "would install $ZIP -> $DEST"
  [[ "$ACTIVATE" == "1" ]] && echo "would activate $RELEASE_ROOT/current -> $DEST"
  exit 0
fi

tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
unzip -q "$ZIP" -d "$tmp"
[[ -d "$tmp/orion" ]] || { echo "invalid OTA: missing orion/" >&2; exit 65; }

sudo mkdir -p "$DEST"
sudo cp -a "$tmp/orion/." "$DEST/orion/"
[[ -f "$tmp/DEPLOY_VERSION" ]] && sudo cp "$tmp/DEPLOY_VERSION" "$DEST/orion/DEPLOY_VERSION"

board="${BOARD:-unknown}"
version="$(grep -m1 '^version=' "$tmp/DEPLOY_VERSION" 2>/dev/null | cut -d= -f2- || true)"
version="${version:-$TAG}"
created="$(date -u +%Y-%m-%dT%H:%M:%SZ)"

sudo tee "$DEST/orion/DEPLOY_MANIFEST.toml" >/dev/null <<EOF
tag = "$TAG"
commit = "ota"
board = "$board"
profile = "$board"
version = "$version"
created_at = "$created"
source = "ota"
EOF
printf '%s\n' "$TAG" | sudo tee "$DEST/orion/.release_tag" >/dev/null

if [[ "$ACTIVATE" == "1" ]]; then
  sudo ln -sfn "$DEST" "$RELEASE_ROOT/current"
  echo "activated $RELEASE_ROOT/current -> $DEST"
fi
echo "installed $DEST"
