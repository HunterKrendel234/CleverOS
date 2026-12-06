#!/usr/bin/env bash
set -Eeuo pipefail

log() { printf '[image-builder] %s\n' "$*"; }
fail() { log "ERROR: $*" >&2; exit 1; }
[[ ${EUID} -eq 0 ]] || fail 'Run this stage as root (the workflow uses sudo).'
if [[ -n ${RELEASE_TAG:-} ]]; then
    [[ $RELEASE_TAG =~ ^[A-Za-z0-9._-]+$ ]] || fail "Invalid release tag: ${RELEASE_TAG}"
fi

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
WORK_DIR="${IMAGE_BUILDER_WORK_DIR:-${RUNNER_TEMP:-${TMPDIR:-/tmp}}/clover-image-builder}"
STATE_FILE="${WORK_DIR}/state.env"
BASE_URL="${UBUNTU_IMAGE_BASE_URL:-https://cdimage.ubuntu.com/releases/24.04/release}"
HOST_ARCH="$(uname -m)"
case "$HOST_ARCH" in
    aarch64|arm64) NATIVE_ARM64=true ;;
    x86_64) NATIVE_ARM64=false ;;
    *) fail "Unsupported image builder host architecture: ${HOST_ARCH}" ;;
esac
mkdir -p "$WORK_DIR" "$WORK_DIR/downloads" "$WORK_DIR/mnt"

cleanup_mounts() {
    set +e
    if [[ -n ${ROOTFS:-} && -d ${ROOTFS:-} ]]; then
        if [[ ${NATIVE_ARM64:-false} == false ]] && mountpoint -q "$ROOTFS"; then
            rm -f -- "$ROOTFS/usr/bin/qemu-aarch64-static"
        fi
        for path in "$ROOTFS/run" "$ROOTFS/sys" "$ROOTFS/proc" "$ROOTFS/dev" "$BOOT_MOUNT" "$ROOTFS"; do
            mountpoint -q "$path" && umount -R "$path"
        done
    fi
    if [[ -n ${LOOP_DEVICE:-} ]]; then
        losetup "$LOOP_DEVICE" >/dev/null 2>&1 && losetup -d "$LOOP_DEVICE"
    fi
}
on_error() {
    local status=$?
    trap - ERR INT TERM
    cleanup_mounts
    exit "$status"
}
trap on_error ERR INT TERM

if [[ -z ${UBUNTU_IMAGE_URL:-} ]]; then
    log "Looking up the latest Ubuntu 24.04 Raspberry Pi image at ${BASE_URL}"
    listing="$(curl --fail --silent --show-error --location "$BASE_URL/")"
    image_name="$(printf '%s\n' "$listing" | grep -oE 'ubuntu-24\.04(\.[0-9]+)?-preinstalled-server-arm64\+raspi\.img\.xz' | sort -Vu | tail -n 1)"
    [[ -n $image_name ]] || fail 'No official Raspberry Pi preinstalled image found in the Ubuntu 24.04 release directory.'
    UBUNTU_IMAGE_URL="${BASE_URL}/${image_name}"
else
    image_name="${UBUNTU_IMAGE_URL##*/}"
    [[ $image_name =~ ^ubuntu-24\.04(\.[0-9]+)?-preinstalled-server-arm64\+raspi\.img\.xz$ ]] || fail "Unexpected Ubuntu image filename: $image_name"
fi

archive="${WORK_DIR}/downloads/${image_name}"
checksum_file="${WORK_DIR}/downloads/SHA256SUMS"
IMAGE_FILE="${WORK_DIR}/clover-rpi4b.img"
log "Downloading ${UBUNTU_IMAGE_URL}"
curl --fail --location --retry 5 --retry-delay 3 --output "$archive" "$UBUNTU_IMAGE_URL"
curl --fail --location --retry 5 --retry-delay 3 --output "$checksum_file" "${UBUNTU_IMAGE_URL%/*}/SHA256SUMS"
expected_sha="$(awk -v name="$image_name" '$2 == name || $2 == "*" name { print $1; exit }' "$checksum_file")"
[[ -n $expected_sha ]] || fail "SHA256SUMS has no entry for ${image_name}"
printf '%s  %s\n' "$expected_sha" "$archive" | sha256sum --check --status || fail 'Ubuntu image checksum verification failed.'
xz --decompress --keep --force "$archive"
decompressed="${archive%.xz}"
mv -- "$decompressed" "$IMAGE_FILE"
rm -f -- "$archive"

IMAGE_GROW_GIB="${IMAGE_GROW_GIB:-4}"
[[ $IMAGE_GROW_GIB =~ ^[1-9][0-9]*$ ]] || fail 'IMAGE_GROW_GIB must be a positive integer.'
log "Expanding the root partition by ${IMAGE_GROW_GIB} GiB for package installation."
truncate -s "+${IMAGE_GROW_GIB}G" "$IMAGE_FILE"
parted --script "$IMAGE_FILE" resizepart 2 100%

LOOP_DEVICE="$(losetup --find --show --partscan "$IMAGE_FILE")"
ROOTFS="${WORK_DIR}/mnt/root"
BOOT_MOUNT="${ROOTFS}/boot/firmware"
mkdir -p "$ROOTFS" "$BOOT_MOUNT"
udevadm settle || true
BOOT_PART="$(lsblk --noheadings --list --paths --output NAME,PARTLABEL "$LOOP_DEVICE" | awk '$2 == "system-boot" { print $1; exit }')"
ROOT_PART="$(lsblk --noheadings --list --paths --output NAME,PARTLABEL "$LOOP_DEVICE" | awk '$2 == "writable" { print $1; exit }')"
if [[ -z $BOOT_PART || -z $ROOT_PART ]]; then
    if [[ $LOOP_DEVICE =~ [0-9]$ ]]; then
        BOOT_PART="${LOOP_DEVICE}p1"
        ROOT_PART="${LOOP_DEVICE}p2"
    else
        BOOT_PART="${LOOP_DEVICE}1"
        ROOT_PART="${LOOP_DEVICE}2"
    fi
fi
for _attempt in {1..20}; do
    [[ -b $BOOT_PART && -b $ROOT_PART ]] && break
    sleep 1
    udevadm settle || true
done
[[ -b $BOOT_PART && -b $ROOT_PART ]] || fail "Could not find image boot/root partitions (${BOOT_PART}, ${ROOT_PART})."
e2fsck_status=0
e2fsck -fy "$ROOT_PART" || e2fsck_status=$?
# e2fsck uses bit flags: 1 means corrected, 2 means corrected and reboot
# recommended, and 3 is both. The image is offline, so all three are safe.
(( e2fsck_status <= 3 )) || fail "Filesystem check failed for ${ROOT_PART} (status ${e2fsck_status})."
resize2fs "$ROOT_PART"

mount "$ROOT_PART" "$ROOTFS"
mkdir -p "$BOOT_MOUNT" "$ROOTFS/dev" "$ROOTFS/proc" "$ROOTFS/sys" "$ROOTFS/run"
mount "$BOOT_PART" "$BOOT_MOUNT"
mount --rbind /dev "$ROOTFS/dev"
mount --make-rslave "$ROOTFS/dev"
mount --bind /proc "$ROOTFS/proc"
mount --make-rslave "$ROOTFS/proc"
mount --bind /sys "$ROOTFS/sys"
mount --make-rslave "$ROOTFS/sys"
mount --bind /run "$ROOTFS/run"
mount --make-rslave "$ROOTFS/run"
if [[ $NATIVE_ARM64 == true ]]; then
    log "Host architecture ${HOST_ARCH}; using native ARM64 chroot without QEMU."
else
    [[ -x /usr/bin/qemu-aarch64-static ]] || fail 'x86_64 image building requires qemu-user-static.'
    install -m 0755 /usr/bin/qemu-aarch64-static "$ROOTFS/usr/bin/qemu-aarch64-static"
    if command -v update-binfmts >/dev/null 2>&1; then
        update-binfmts --enable qemu-aarch64 || true
    fi
fi
rm -f "$ROOTFS/etc/resolv.conf"
cp --dereference /etc/resolv.conf "$ROOTFS/etc/resolv.conf"

write_state() {
    {
        printf 'REPO_ROOT=%q\n' "$REPO_ROOT"
        printf 'WORK_DIR=%q\n' "$WORK_DIR"
        printf 'STATE_FILE=%q\n' "$STATE_FILE"
        printf 'IMAGE_FILE=%q\n' "$IMAGE_FILE"
        printf 'LOOP_DEVICE=%q\n' "$LOOP_DEVICE"
        printf 'ROOTFS=%q\n' "$ROOTFS"
        printf 'BOOT_MOUNT=%q\n' "$BOOT_MOUNT"
        printf 'DOCS_SITE=%q\n' "$WORK_DIR/docs-site"
    } > "$STATE_FILE"
}
write_state
if [[ -n ${GITHUB_ENV:-} ]]; then
    printf 'CLOVER_IMAGE_FILE=%s\n' "$IMAGE_FILE" >> "$GITHUB_ENV"
fi
trap - ERR INT TERM
log "Mounted ${IMAGE_FILE} at ${ROOTFS}; target architecture is arm64."
