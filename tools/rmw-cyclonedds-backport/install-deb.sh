#!/usr/bin/env bash
set -euo pipefail
export LC_ALL=C

package=ros-jazzy-rmw-cyclonedds-cpp
artifact_dir=$(realpath -- "${1:?Pass the directory containing the ARM64 .deb and checksum}")
shopt -s nullglob
debs=("$artifact_dir"/"${package}"_*_arm64.deb)
if ((${#debs[@]} != 1)); then
    printf 'Expected one %s ARM64 package in %s\n' "$package" "$artifact_dir" >&2
    exit 1
fi
deb=${debs[0]}
(
    cd -- "$artifact_dir"
    sha256sum --strict --check -- "${deb##*/}.sha256"
)
test "$(dpkg --print-architecture)" = arm64
test "$(dpkg-deb -f "$deb" Architecture)" = arm64
test "$(dpkg-deb -f "$deb" Package)" = "$package"
version=$(dpkg-deb -f "$deb" Version)
[[ $version == 2.2.4-1noble.cloveros* ]]

candidate=$(apt-cache policy "$package" | awk '$1 == "Candidate:" {print $2}')
if [[ $candidate != "$version" ]] &&
    { [[ $candidate != 2.2.4-1noble* ]] || ! dpkg --compare-versions "$version" gt "$candidate"; }; then
    printf 'Backport %s requires a stock Jazzy 2.2.4-1noble package. APT offers %s\n' \
        "$version" "${candidate:-no candidate}" >&2
    exit 1
fi

DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends "$deb"
test "$(dpkg-query -W -f='${Version}' "$package")" = "$version"
