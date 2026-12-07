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

target="$ROOTFS"
keyring="$target/etc/apt/keyrings/ros-archive-keyring.gpg"
mkdir -p "$(dirname "$keyring")" "$target/etc/apt/sources.list.d"
mkdir -p "$target/etc/apt/apt.conf.d"
printf 'Acquire::Languages "none";\n' > "$target/etc/apt/apt.conf.d/99clover-no-translations"
if [[ -f $target/etc/apt/sources.list.d/ubuntu.sources ]]; then
    sed -i '/^Components:/ { /universe/! s/$/ universe/; }' "$target/etc/apt/sources.list.d/ubuntu.sources"
fi
ubuntu_sources="$target/etc/apt/sources.list.d/ubuntu.sources"
if [[ ! -f $ubuntu_sources ]] || ! grep -Eq '^Suites:.*noble-updates([[:space:]]|$)' "$ubuntu_sources"; then
    # Ubuntu's Raspberry Pi image may omit the updates pocket. Without it,
    # security-updated runtime libraries conflict with the matching -dev packages.
    cat > "$target/etc/apt/sources.list.d/ubuntu-updates.sources" <<'EOF'
Types: deb
URIs: http://ports.ubuntu.com/ubuntu-ports
Suites: noble-updates noble-backports
Components: main restricted universe multiverse
Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg
EOF
fi
curl --fail --silent --show-error --location https://raw.githubusercontent.com/ros/rosdistro/master/ros.key | gpg --dearmor --yes --output "$keyring"
chmod 0644 "$keyring"
# packages.ros.org serves this repository over HTTP; APT verifies the signed
# repository metadata and package hashes with the ROS key installed above.
printf 'deb [arch=arm64 signed-by=/etc/apt/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main\n' > "$target/etc/apt/sources.list.d/ros2.list"

mapfile -t apt_packages < <(
    printf '%s\n' \
        ca-certificates curl gnupg locales sudo git rsync \
        build-essential cmake pkg-config python3-dev python3-pip python3-setuptools \
        python3-colcon-common-extensions python3-rosdep python3-vcstool \
        python3-aiohttp python3-yaml python3-numpy python3-opencv \
        libopencv-dev libopencv-contrib-dev libgeographiclib-dev geographiclib-tools libudev-dev \
        i2c-tools python3-smbus rfkill iw \
        ros-jazzy-ros-base ros-jazzy-mavros ros-jazzy-mavros-extras \
        ros-jazzy-camera-ros ros-jazzy-web-video-server ros-jazzy-rmw-cyclonedds-cpp \
        ros-jazzy-ament-cmake ros-jazzy-camera-info-manager ros-jazzy-image-transport ros-jazzy-libcamera \
        ros-jazzy-rclcpp ros-jazzy-rclcpp-components ros-jazzy-sensor-msgs ros-jazzy-diagnostic-msgs \
        ros-jazzy-tf2-geometry-msgs ros-jazzy-cv-bridge python3-flask python3-requests \
        chrony ttyd systemd-zram-generator avahi-daemon dnsmasq-base nftables cloud-guest-utils wpasupplicant wireless-regdb \
    | sed '/^[[:space:]]*$/d'
)
read_package_file() {
    local file="$1" entry
    [[ -f $file ]] || { log "Optional package list not found: $file"; return 0; }
    while IFS= read -r entry || [[ -n $entry ]]; do
        entry="${entry%%#*}"
        entry="${entry//[[:space:]]/}"
        [[ -n $entry ]] && apt_packages+=("$entry")
    done < "$file"
}
read_package_file "$REPO_ROOT/system/peripherals-apt.txt"
read_package_file "$REPO_ROOT/system/web-apt.txt"

log "Installing packages from ${HOST_ARCH} host; the target chroot architecture is arm64."
log 'Updating target apt indexes without translation catalogs, then installing ROS 2, camera, web, and hardware dependencies.'
chroot "$target" /usr/bin/env DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::Languages=none update
chroot "$target" /usr/bin/env DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends "${apt_packages[@]}"

# camera_ros 0.8.0/0.8.1 sends initial controls in a default-constructed list.
# Give it the libcamera control ID map so an isolated Raspberry Pi IPA can
# deserialize FrameDurationLimits and other overrides at Camera::start().
chroot "$target" /usr/bin/env DEBIAN_FRONTEND=noninteractive /bin/bash -s <<'CAMERA_ROS'
set -Eeuo pipefail
version=$(dpkg-query -W -f='${Version}' ros-jazzy-camera-ros)
version=${version%%-*}
case "$version" in
    0.8.0|0.8.1) ;;
    *) exit 0 ;;
esac

build_dir=$(mktemp -d)
trap 'rm -rf -- "$build_dir"' EXIT
repo=https://github.com/christianrauch/camera_ros.git
refs=$(git ls-remote --refs "$repo" "refs/tags/$version" refs/heads/ros2)
clone_args=(--depth 1)
if [[ $refs == *$'\t'"refs/tags/$version"* ]]; then
    clone_args+=(--branch "$version")
elif [[ $refs == *$'\t'refs/heads/ros2* ]]; then
    printf 'camera_ros tag %s unavailable; using ros2 branch.\n' "$version" >&2
    clone_args+=(--branch ros2)
else
    printf 'camera_ros tag %s and ros2 branch unavailable; using upstream default branch.\n' "$version" >&2
fi
git clone "${clone_args[@]}" "$repo" "$build_dir/camera_ros"
cd "$build_dir/camera_ros"
grep -Fxq '    : node(node)' src/ParameterHandler.cpp
sed -i 's/^    : node(node)$/    : node(node), control_values(libcamera::controls::controls)/' src/ParameterHandler.cpp

ros_prefix=/opt/ros/jazzy
set +u
# shellcheck disable=SC1091
source "$ros_prefix/setup.bash"
set -u
export PKG_CONFIG_PATH="$ros_prefix/lib/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
cmake -S . -B "$build_dir/build" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$ros_prefix" -DBUILD_TESTING=OFF
cmake --build "$build_dir/build" --parallel 2
cmake --install "$build_dir/build"
grep -Fxq "$ros_prefix/lib/libcamera_component.so" "$build_dir/build/install_manifest.txt"
test -s "$ros_prefix/lib/libcamera_component.so"
CAMERA_ROS

log 'Installing MAVROS GeographicLib datasets.'
chroot "$target" /bin/bash -lc 'source /opt/ros/jazzy/setup.bash && ros2 run mavros install_geographiclib_datasets.sh'

log 'Removing unused image services and apt caches.'
chroot "$target" /usr/bin/env DEBIAN_FRONTEND=noninteractive apt-get purge -y snapd modemmanager || true
chroot "$target" /usr/bin/env DEBIAN_FRONTEND=noninteractive apt-get autoremove -y --purge
chroot "$target" /usr/bin/apt-get clean
log 'Target package installation finished; apt indexes are retained for rosdep in the workspace build stage.'
