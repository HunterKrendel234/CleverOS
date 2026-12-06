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

workspace="$ROOTFS/home/clover/clover_ws"
mkdir -p "$workspace"
rsync -a --delete "$REPO_ROOT/ws/" "$workspace/"

log "Resolving ROS dependencies and compiling the complete Clover workspace for arm64 on ${HOST_ARCH}."
chroot "$ROOTFS" /bin/bash -lc '
    set -eo pipefail
    # ROS setup scripts reference environment variables that are unset in a
    # fresh login shell; source them before enabling Bash nounset checks.
    source /opt/ros/jazzy/setup.bash
    set -u
    if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then rosdep init; fi
    rosdep update --rosdistro jazzy
    cd /home/clover/clover_ws
    rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
    rm -rf build log
'

log 'Installing Raspberry Pi-only Python dependencies from the repository hardware requirement lists.'
pip_requirements_host="$REPO_ROOT/system/peripherals-pip.txt"
pip_requirements_chroot='/tmp/clover-peripherals-pip.txt'
hardware_requirements_chroot='/home/clover/clover_ws/src/clover_peripherals/requirements-hardware.txt'
[[ -f $pip_requirements_host ]] || { log "Missing pip requirements file: $pip_requirements_host" >&2; exit 1; }
install -D -m 0644 "$pip_requirements_host" "$ROOTFS$pip_requirements_chroot"
chroot "$ROOTFS" /usr/bin/test -f "$pip_requirements_chroot" || { log "Pip requirements file is missing in chroot: $pip_requirements_chroot" >&2; exit 1; }
chroot "$ROOTFS" /usr/bin/test -f "$hardware_requirements_chroot" || { log "Nested pip requirements file is missing in chroot: $hardware_requirements_chroot" >&2; exit 1; }
chroot "$ROOTFS" /usr/bin/python3 -m pip install --break-system-packages --no-cache-dir -r "$pip_requirements_chroot"
rm -f -- "$ROOTFS$pip_requirements_chroot"
log 'Workspace build and hardware Python dependency installation finished.'

# Fetch the upstream tag directly. The gitignored reference/ checkout is never used.
DOCS_SOURCE="$(mktemp -d "$WORK_DIR/upstream-clover-v0.25.XXXXXX")"
rmdir "$DOCS_SOURCE"
git -c advice.detachedHead=false clone --depth 1 --branch v0.25 https://github.com/CopterExpress/clover.git "$DOCS_SOURCE"
[[ -d $DOCS_SOURCE/docs ]] || { log 'Upstream v0.25 checkout has no docs/ directory.' >&2; exit 1; }
python3 -c 'import markdown' || { log 'Host Python Markdown is missing; install python3-markdown before this stage.' >&2; exit 1; }
python3 "$REPO_ROOT/image_builder/build_docs.py" "$DOCS_SOURCE/docs" "$DOCS_SITE"
log "Built offline documentation from upstream tag v0.25 at ${DOCS_SITE}."
