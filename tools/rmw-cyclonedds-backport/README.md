# Cyclone DDS wait-set backport for Jazzy 2.2.4

The Jazzy 2.2.4 source at `2659b2bf9b453bd40cf4e255da559256f388427e` needs two commits applied in order. The build uses the matching Noble Bloom package at `70d31afbe372b23f95f161a8c68fe826e1f6b9f6`, which supplies the stock package metadata. [Jazzy 2.2.4 source](https://github.com/ros2/rmw_cyclonedds/tree/2.2.4) · [Noble Bloom source](https://github.com/ros2-gbp/rmw_cyclonedds-release/tree/70d31afbe372b23f95f161a8c68fe826e1f6b9f6)

1. `47c43db807781b04d936a55f2c090c982da405f3` is the merged Jazzy backport that detaches cached event entities. It supplies the code context for the next patch. [Jazzy PR #632](https://github.com/ros2/rmw_cyclonedds/pull/632)
2. `cc86c6855381d234c825272da38b79e44ed41cd6` is the proposed fix for #563. The maintainer agreed with the runtime change and requested that the regression test move to `test_rmw_implementation`. The package applies the `rmw_node.cpp` patch from this open PR against Rolling. [Issue #563](https://github.com/ros2/rmw_cyclonedds/issues/563) · [Rolling PR #648](https://github.com/ros2/rmw_cyclonedds/pull/648)

Run the build from the repository root with Docker Desktop in Linux container mode or on a Linux host with BuildKit and ARM64 support.

```console
docker buildx build --platform linux/arm64 --output type=local,dest=.codex/rmw-cyclonedds-backport tools/rmw-cyclonedds-backport
```

The output contains the ARM64 `.deb` and its SHA-256 checksum. The Docker base and source commits are pinned. APT resolves build dependencies from the signed Noble and Jazzy repositories at build time. Version `2.2.4-1noble.cloveros1` sorts above the Jazzy `2.2.4-1noble` timestamped builds and below the next upstream package revision. The build checks that ordering against the live APT candidate.

## CI and image builds

The workspace workflow builds the package on a native ARM64 runner and installs it before building and testing CloverOS in the ARM64 ROS container. The image workflow builds the same package on its ARM64 runner. Stage `image_builder/02-chroot-install.sh` installs it using the same checksum and version checks. For local image builds, the stage invokes Docker Buildx if the artifacts are missing from `rmw-cyclonedds-backport/` under `IMAGE_BUILDER_WORK_DIR`. On an x86-64 host, Docker must support ARM64 emulation.

When Jazzy APT publishes a package containing the #563 fix, remove the backport job, installation steps and lint references from `ci-build-ws.yml`, the build step and lint reference from `build-image.yml`, and the `install_rmw_backport` function and call from `02-chroot-install.sh`. Then delete this directory. The regular Jazzy APT dependency supplies Cyclone DDS. Images leave the package eligible for APT upgrades. On the bench Pi, run `sudo apt-mark unhold ros-jazzy-rmw-cyclonedds-cpp` before upgrading to the official fix.

## Bench verification on 2026-12-12

Two clean ARM64 Docker builds produced byte-identical packages. The package matched the stock dependency list and its 95 exported `rmw_*` symbols. The patched source also passed `colcon build` in ARM64 Docker.

The Pi 4B ran three `clover.service` restarts, three full reboots and a final 125-second soak with zero unexpected MAVROS or systemd restarts. The camera container, Simple Offboard and dashboard backend stayed up. MAVROS state, IMU and battery messages and camera metadata arrived throughout. Local position was intermittent, including on stock, and the bench battery topic reported 0 V with both packages. The 60-second passive headless sample averaged 46.6% CPU at 64.3–67.2 °C with `throttled=0x0`.

The bench Pi holds the backport. The original APT package and its checksum are saved under `~/rmw-cyclonedds-backport/`. Roll back on the Pi with the saved package.

```bash
cd ~/rmw-cyclonedds-backport
sha256sum -c ros-jazzy-rmw-cyclonedds-cpp_2.2.4-1noble.20261105.131809_arm64.deb.sha256
sudo apt-mark unhold ros-jazzy-rmw-cyclonedds-cpp
sudo dpkg -i ros-jazzy-rmw-cyclonedds-cpp_2.2.4-1noble.20261105.131809_arm64.deb
sudo systemctl reboot
```
