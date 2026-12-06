#!/usr/bin/env bash
set -Eeuo pipefail

log() { printf '[image-builder] %s\n' "$*"; }
WORK_DIR="${IMAGE_BUILDER_WORK_DIR:-${RUNNER_TEMP:-${TMPDIR:-/tmp}}/clover-image-builder}"
STATE_FILE="${WORK_DIR}/state.env"
HOST_ARCH="$(uname -m)"
case "$HOST_ARCH" in
    aarch64|arm64|x86_64) ;;
    *) log "Unsupported image builder host architecture: ${HOST_ARCH}" >&2; exit 1 ;;
esac

cleanup_mounts() {
    [[ -r $STATE_FILE ]] || return 0
    # shellcheck disable=SC1090
    source "$STATE_FILE"
    set +e
    if [[ $HOST_ARCH == x86_64 ]] && mountpoint -q "$ROOTFS"; then
        rm -f -- "$ROOTFS/usr/bin/qemu-aarch64-static"
    fi
    for path in "$ROOTFS/run" "$ROOTFS/sys" "$ROOTFS/proc" "$ROOTFS/dev" "$BOOT_MOUNT" "$ROOTFS"; do
        mountpoint -q "$path" && umount -R "$path"
    done
    losetup "$LOOP_DEVICE" >/dev/null 2>&1 && losetup -d "$LOOP_DEVICE"
    set -e
}

if [[ ${1:-} == --cleanup ]]; then
    cleanup_mounts
    exit 0
fi
[[ -r $STATE_FILE ]] || { log "Missing image state: $STATE_FILE" >&2; exit 1; }
# shellcheck disable=SC1090
source "$STATE_FILE"
[[ ${EUID} -eq 0 ]] || { log 'Run this stage as root.' >&2; exit 1; }

log 'Removing package caches and zeroing free filesystem blocks before shrinking.'
chroot "$ROOTFS" /bin/bash -lc 'set -Eeuo pipefail; apt-get clean; rm -rf /var/lib/apt/lists/* /tmp/* /var/tmp/*; sync; (dd if=/dev/zero of=/ZERO_FREE_SPACE bs=4M status=none || true); rm -f /ZERO_FREE_SPACE; sync'
cleanup_mounts

OUTPUT_DIR="${IMAGE_BUILDER_OUTPUT_DIR:-${REPO_ROOT}/dist}"
RELEASE_TAG="${RELEASE_TAG:-manual}"
[[ $RELEASE_TAG =~ ^[A-Za-z0-9._-]+$ ]] || { log "Invalid release tag: $RELEASE_TAG" >&2; exit 1; }
mkdir -p "$OUTPUT_DIR"
shrunk="${OUTPUT_DIR}/clover-rpi4b-${RELEASE_TAG}.img"
archive="${shrunk}.xz"
checksum="${OUTPUT_DIR}/clover-rpi4b-${RELEASE_TAG}.sha256"
PISHRINK_URL="${PISHRINK_URL:-https://raw.githubusercontent.com/Drewsif/PiShrink/master/pishrink.sh}"
PISHRINK_SCRIPT="${WORK_DIR}/pishrink.sh"
if [[ ! -x $PISHRINK_SCRIPT ]]; then
    curl --fail --silent --show-error --location --retry 4 --output "$PISHRINK_SCRIPT" "$PISHRINK_URL"
    chmod 0755 "$PISHRINK_SCRIPT"
fi
mv -- "$IMAGE_FILE" "$shrunk"
"$PISHRINK_SCRIPT" -s "$shrunk"
xz --threads=0 --compress --force --keep --check=crc64 --lzma2=preset=6 "$shrunk"
(cd "$OUTPUT_DIR" && sha256sum "$(basename "$archive")" > "$(basename "$checksum")")
rm -f "$shrunk"
if [[ -n ${GITHUB_ENV:-} ]]; then
    printf 'CLOVER_IMAGE_ARCHIVE=%s\n' "$archive" >> "$GITHUB_ENV"
    printf 'CLOVER_IMAGE_CHECKSUM=%s\n' "$checksum" >> "$GITHUB_ENV"
fi
log "Created ${archive} and ${checksum}."
