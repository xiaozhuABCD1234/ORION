#!/usr/bin/env bash
# Verify that packaged ELF files resolve their shared libraries.
#
# M5 keeps ROS/PCL/OpenCV on the board (installed by bootstrap); this script
# catches missing custom libraries before a release is shipped. --bundle copies
# resolvable non-system libraries into orion/lib64 for a self-contained artifact.
set -euo pipefail

# shellcheck source=lib/common.sh
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/lib/common.sh"

ARTIFACT=""
PREFIX=""
BUNDLE=0
ALLOW_MISSING=0
DRY_RUN=0

usage() {
  cat <<'EOF'
usage: collect_orion_libs.sh (--artifact NAME | --prefix DIR) [options]
  --bundle          copy resolved non-system libs into lib64
  --allow-missing   report missing libs but do not fail
  --dry-run
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --artifact) ARTIFACT="${2:?}"; shift 2 ;;
    --prefix) PREFIX="${2:?}"; shift 2 ;;
    --bundle) BUNDLE=1; shift ;;
    --allow-missing) ALLOW_MISSING=1; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) die "unknown argument: $1" ;;
  esac
done

if [[ -z "$PREFIX" ]]; then
  [[ -n "$ARTIFACT" ]] || die "--artifact or --prefix is required"
  PREFIX="$ORION_ROOT/deploy/$ARTIFACT/orion"
fi
[[ -d "$PREFIX/lib64" ]] || die "missing $PREFIX/lib64"

mapfile -t elfs < <(find "$PREFIX/bin" "$PREFIX/lib64" -type f -print0 | xargs -0 -r file | awk -F: '/ELF/ {print $1}')
if [[ "${#elfs[@]}" -eq 0 ]]; then
  warn "no ELF files found under $PREFIX"
  exit 0
fi

missing=0
for elf in "${elfs[@]}"; do
  desc="$(file -b "$elf" 2>/dev/null || true)"
  if [[ "$desc" == *"ARM aarch64"* && "$(uname -m)" != "aarch64" ]]; then
    warn "skip non-native ELF: $elf"
    continue
  fi
  while IFS= read -r line; do
    lib="${line#*=> }"
    lib="${lib%% *}"
    if [[ "$line" == *"not found"* ]]; then
      printf '[missing] %s -> %s\n' "$elf" "$lib" >&2
      missing=$((missing + 1))
      continue
    fi
    [[ "$BUNDLE" == "1" ]] || continue
    case "$lib" in
      /opt/ros/*|/usr/lib/*|/lib/*|/usr/local/lib/*) ;;
      *) continue ;;
    esac
    base="$(basename "$lib")"
    if [[ -f "$PREFIX/lib64/$base" ]]; then
      continue
    fi
    if [[ "$DRY_RUN" == "1" ]]; then
      echo "would bundle $lib -> $PREFIX/lib64/$base"
    else
      cp -L "$lib" "$PREFIX/lib64/$base"
    fi
  done < <(LD_LIBRARY_PATH="$PREFIX/lib64:/opt/ros/jazzy/lib:${LD_LIBRARY_PATH:-}" ldd "$elf" 2>/dev/null || true)
done

if [[ "$missing" -gt 0 && "$ALLOW_MISSING" != "1" ]]; then
  die "$missing unresolved libraries; install board dependencies or use --bundle"
fi
log "checked ${#elfs[@]} ELF files; missing=$missing"
