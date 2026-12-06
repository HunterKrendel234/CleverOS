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
[[ -r $STATE_FILE ]] || { log "Missing image state: $STATE_FILE" >&2; exit 1; }
# shellcheck disable=SC1090
source "$STATE_FILE"
[[ ${EUID} -eq 0 ]] || { log 'Run this stage as root.' >&2; exit 1; }

copy_unit() {
    local name="$1"
    install -D -m 0644 "$REPO_ROOT/system/${name}.service" "$ROOTFS/etc/systemd/system/${name}.service"
}

install -d "$ROOTFS/etc/clover" "$ROOTFS/usr/share/clover" "$ROOTFS/usr/local/sbin" \
    "$ROOTFS/usr/local/bin" "$ROOTFS/home/clover/clever-show" "$ROOTFS/var/www/clover"
install -D -m 0644 "$REPO_ROOT/system/etc/clover/autocalib.yaml" "$ROOTFS/etc/clover/autocalib.yaml"
install -D -m 0644 "$REPO_ROOT/system/clover-wifi.ini" "$ROOTFS/boot/firmware/clover-wifi.ini"
install -D -m 0644 "$REPO_ROOT/system/clover-wifi.ini" "$ROOTFS/usr/share/clover/clover-wifi.ini"
install -D -m 0755 "$REPO_ROOT/system/clover-wifi-manager.py" "$ROOTFS/usr/local/sbin/clover-wifi-manager.py"
install -D -m 0755 "$REPO_ROOT/system/clover-show" "$ROOTFS/usr/local/bin/clover-show"
install -D -m 0644 "$REPO_ROOT/ws/src/clover_show/config/client.ini" "$ROOTFS/home/clover/clever-show/client.ini"
install -D -m 0644 "$REPO_ROOT/system/nginx/clover.conf" "$ROOTFS/etc/nginx/sites-available/clover"
rsync -a --delete "$REPO_ROOT/ws/src/clover_web/www/" "$ROOTFS/var/www/clover/"
mkdir -p "$ROOTFS/var/www/clover/docs"
rsync -a --delete "$WORK_DIR/docs-site/" "$ROOTFS/var/www/clover/docs/"

ln -sfn /boot/firmware/clover-wifi.ini "$ROOTFS/etc/clover/wifi.ini"
ln -sfn /etc/nginx/sites-available/clover "$ROOTFS/etc/nginx/sites-enabled/clover"
rm -f "$ROOTFS/etc/nginx/sites-enabled/default"
for unit in clover-wifi clover clover-web-backend clover-web clover-ttyd clover-autocalib clover-show; do
    copy_unit "$unit"
done

cat > "$ROOTFS/etc/systemd/zram-generator.conf" <<'EOF'
[zram0]
zram-size = ram / 2
compression-algorithm = zstd
EOF

# Reserve PL011 UART0 (GPIO 14/15) for PX4 and keep the serial console off it.
config="$ROOTFS/boot/firmware/config.txt"
touch "$config"
if ! grep -qF '# CloverOS hardware interfaces' "$config"; then
    cat >> "$config" <<'EOF'

# CloverOS hardware interfaces
[all]
enable_uart=1
dtoverlay=disable-bt
dtparam=i2c_arm=on
dtparam=spi=on
camera_auto_detect=1
EOF
fi
cmdline="$ROOTFS/boot/firmware/cmdline.txt"
if [[ -f $cmdline ]]; then
    sed -E -i 's/(^|[[:space:]])console=(serial0|ttyAMA0|ttyS0),[^[:space:]]+/ /g; s/[[:space:]]+/ /g; s/^ //; s/ $//' "$cmdline"
fi

if ! chroot "$ROOTFS" /usr/bin/getent passwd clover >/dev/null; then
    chroot "$ROOTFS" /usr/sbin/useradd --create-home --shell /bin/bash clover
fi
for group in dialout i2c spi gpio video systemd-journal adm; do
    chroot "$ROOTFS" /usr/bin/getent group "$group" >/dev/null || chroot "$ROOTFS" /usr/sbin/groupadd --system "$group"
    chroot "$ROOTFS" /usr/sbin/usermod -aG "$group" clover
done
printf 'clover:clover\n' | chroot "$ROOTFS" /usr/sbin/chpasswd
printf 'clover ALL=(ALL) NOPASSWD:ALL\n' > "$ROOTFS/etc/sudoers.d/90-clover"
chmod 0440 "$ROOTFS/etc/sudoers.d/90-clover"
chroot "$ROOTFS" /usr/bin/chown -R clover:clover /home/clover

systemctl --root="$ROOTFS" enable NetworkManager.service chrony.service \
    clover-wifi.service clover.service clover-web-backend.service clover-web.service clover-ttyd.service clover-autocalib.service
systemctl --root="$ROOTFS" disable clover-show.service nginx.service 2>/dev/null || true
log 'Installed offline UI/docs, Clover system files, boot interfaces, user access, and systemd defaults.'
