#!/usr/bin/env bash
# Build the ORION aarch64 sysroot and export it to /opt/orion/sysroot/arm64.
#
# Usage:
#   docker/sysroot/export.sh [--dest PATH] [--image TAG] [--no-build]
#
# Requirements:
#   - docker with buildx
#   - qemu binfmt for linux/arm64 on x86_64 hosts:
#       docker run --privileged --rm tonistiigi/binfmt --install arm64
#
# The result is a plain rootfs (docker export), not an image. Re-run after
# changing arm64.Dockerfile; CI caches it keyed by the Dockerfile hash.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"

if [[ "$(id -u)" -eq 0 ]]; then SUDO=""; else SUDO="sudo"; fi

DEST="/opt/orion/sysroot/arm64"
IMAGE="orion-sysroot-arm64:local"
BUILD=1

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dest) DEST="${2:?}"; shift 2 ;;
    --image) IMAGE="${2:?}"; shift 2 ;;
    --no-build) BUILD=0; shift ;;
    -h|--help)
      sed -n '2,18p' "${BASH_SOURCE[0]}"
      exit 0
      ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done

if [[ "${BUILD}" == "1" ]]; then
  docker buildx build \
    --platform linux/arm64 \
    --load \
    --file "${SCRIPT_DIR}/arm64.Dockerfile" \
    --tag "${IMAGE}" \
    "${REPO_ROOT}"
fi

CONTAINER="$(docker create --platform linux/arm64 "${IMAGE}")"
trap 'docker rm -f "${CONTAINER}" >/dev/null 2>&1 || true' EXIT

TMP_TAR="$(mktemp -t orion-sysroot-XXXXXX.tar)"
trap 'rm -f "${TMP_TAR}"; docker rm -f "${CONTAINER}" >/dev/null 2>&1 || true' EXIT

echo "[sysroot] exporting ${IMAGE} -> ${TMP_TAR}"
docker export -o "${TMP_TAR}" "${CONTAINER}"

echo "[sysroot] extracting to ${DEST}"
${SUDO} rm -rf "${DEST}"
${SUDO} mkdir -p "${DEST}"
${SUDO} tar -xf "${TMP_TAR}" -C "${DEST}"

# docker export leaves an empty /etc/resolv.conf bind target; make the sysroot
# self-contained for offline linking.
${SUDO} ln -sf /run/systemd/resolve/stub-resolv.conf "${DEST}/etc/resolv.conf" 2>/dev/null || true

${SUDO} tee "${DEST}/ORION_SYSROOT.json" >/dev/null <<EOF
{
  "image": "${IMAGE}",
  "platform": "linux/arm64",
  "distro": "ubuntu-24.04",
  "ros_distro": "jazzy",
  "dockerfile_sha256": "$(sha256sum "${SCRIPT_DIR}/arm64.Dockerfile" | cut -d' ' -f1)",
  "built_at": "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
}
EOF

echo "[sysroot] done: ${DEST}"
echo "[sysroot] verify: ${DEST}/opt/ros/jazzy/setup.bash"
