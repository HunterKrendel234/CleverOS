#!/usr/bin/env bash
set -euo pipefail

package=ros-jazzy-rmw-cyclonedds-cpp
version=2.2.4-1noble.cloveros1
bloom_tag=debian/ros-jazzy-rmw-cyclonedds-cpp_2.2.4-1_noble
bloom_commit=70d31afbe372b23f95f161a8c68fe826e1f6b9f6
jazzy_source_blob=090b1b205b4f7ecc6d1f828427800def9cd0e2d7
event_detach=47c43db807781b04d936a55f2c090c982da405f3
cached_handles=cc86c6855381d234c825272da38b79e44ed41cd6

export LC_ALL=C
stock_version=$(apt-cache policy "$package" | awk '$1 == "Candidate:" {print $2}')
if [[ $stock_version != 2.2.4-1noble* ]] || ! dpkg --compare-versions "$version" gt "$stock_version"; then
    printf 'Expected a stock Jazzy 2.2.4-1noble package older than %s; apt offers %s\n' \
        "$version" "${stock_version:-no candidate}" >&2
    exit 1
fi

git -c advice.detachedHead=false clone --quiet --depth 1 --branch "$bloom_tag" \
    https://github.com/ros2-gbp/rmw_cyclonedds-release.git source
test "$(git -C source rev-parse HEAD)" = "$bloom_commit"
test "$(git -C source rev-parse HEAD:src/rmw_node.cpp)" = "$jazzy_source_blob"

git init --quiet upstream
git -C upstream fetch --quiet --depth 2 https://github.com/ros2/rmw_cyclonedds.git \
    "$event_detach" "$cached_handles"
for commit in "$event_detach" "$cached_handles"; do
    # Bloom flattens rmw_cyclonedds_cpp/ into the root of its package tree.
    git -C upstream show --format= "$commit" -- rmw_cyclonedds_cpp/src/rmw_node.cpp \
        | git -C source apply --check -p2
    git -C upstream show --format= "$commit" -- rmw_cyclonedds_cpp/src/rmw_node.cpp \
        | git -C source apply -p2
done
git -C source diff --check

patch_date=$(git -C upstream show --no-patch --format=%cD "$cached_handles")
cd source
{
    printf '%s (%s) noble; urgency=medium\n\n' "$package" "$version"
    printf '  * Backport wait-set event detachment (ros2/rmw_cyclonedds#632) and\n'
    printf '    apply the proposed #563 runtime fix (ros2/rmw_cyclonedds#648).\n\n'
    printf ' -- CloverOS <clover@localhost>  %s\n\n' "$patch_date"
    cat debian/changelog
} > debian/changelog.new
mv debian/changelog.new debian/changelog

export DEB_BUILD_OPTIONS='nocheck parallel=2'
apt-get -o Acquire::Retries=3 build-dep -y --no-install-recommends -P nocheck ./
dpkg-buildpackage -b -us -uc --build-profiles=nocheck

filename="${package}_${version}_arm64.deb"
test "$(dpkg-deb -f "../$filename" Package)" = "$package"
test "$(dpkg-deb -f "../$filename" Version)" = "$version"
test "$(dpkg-deb -f "../$filename" Architecture)" = arm64
install -D -m 0644 "../$filename" "/out/$filename"
cd /out
sha256sum "$filename" > "$filename.sha256"
