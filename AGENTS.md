# Clover 4 ROS 2 (RPi 4B 2GB) — Architecture & Engineering Specification

## 1. Project Goal & Hardware Constraints
We are building a clean, production-ready ROS 2 replacement for the CopterExpress Clover 4 v0.25 image.
- **Target Hardware:** Raspberry Pi 4 Model B (**2 GB RAM**), Pi Camera (CSI), PX4 Flight Controller (UART `/dev/ttyAMA0` @ 921600), VL53L1X I2C rangefinder, WS281x LED strip.
- **Target OS & Stack:** Ubuntu Server 24.04 LTS (arm64, headless), ROS 2 Jazzy Jalisco, Python 3.12, C++20, `rmw_cyclonedds_cpp`.
- **Reference Codebase:** Original Clover 0.25 source code is located in `reference/clover/` (read-only). Use it as the source of truth for flight math, TF frames, PX4 OFFBOARD timing, service/topic contracts, and GitBook docs. Do NOT blindly port ROS 1 boilerplate; write idiomatic ROS 2 code.
- **Strict RAM Budget (2 GB Total):**
  - Target total RAM usage with full Clover stack + Web UI running: < 850 MB.
  - No desktop environment, no `snapd`, no `ModemManager`, no heavy Node/React runtimes, and no heavy `rosbridge_server` on the Pi.
  - Configure `systemd-zram-generator` (50% RAM, zstd) in the image.
  - All high-rate CV/camera nodes MUST run as **C++ Composable Nodes** (`rclcpp_components` in a single `component_container_mt` with `use_intra_process_comms: true`) to ensure zero-copy image passing and low RAM/CPU overhead.
  - Use `rclcpp::SensorDataQoS()` (BEST_EFFORT) for all MAVROS sensor topics and camera streams.

## 2. Backward Compatibility with Clover 0.25
User-facing API must remain compatible with Clover 0.25 flight scripts (adapted to ROS 2 interfaces):
- **Core flight node (`simple_offboard`, C++):**
  - Port exact math, TF2 transforms (`map` -> `aruco_map` -> `odom` -> `base_link` -> `main_camera_optical`, `body`, `navigate_target`, `terrain`), `NaN` argument handling, and PX4 OFFBOARD setpoint streaming from `reference/clover/clover/src/simple_offboard.cpp`.
  - Services: `get_telemetry`, `navigate`, `navigate_global`, `set_position`, `set_velocity`, `set_attitude`, `set_rates`, `land`, `release`.
  - **Telemetry extension for 3D UI:** Publish active navigation target on `/simple_offboard/target` (`clover_msgs/msg/NavTarget`: `bool active`, `string frame_id`, `int32 marker_id` [`-1` if not targeting a specific `aruco_<id>` frame], `geometry_msgs/Point position_in_map`) whenever `navigate` / `set_position` is active, and set `active: false` on `land` / `release` / disarm.
- **Vision nodes (C++ Composable Nodes, OpenCV 4.x modern API):**
  - `aruco_detect` & `aruco_map` (ported from `reference/clover/aruco_pose`, updated to modern `cv::aruco::ArucoDetector` / `cv::aruco::Board` API).
  - `optical_flow` & `vpe_publisher` (ported from `reference/clover/clover/src/`).
- **Peripherals (clean ROS 2 rewrite, Python 3.12):**
  - `vl53l1x` publishing `sensor_msgs/msg/Range` on `/rangefinder/range`.
  - `led` (WS281x) providing `/led/set_effect` (`fill`, `blink`, `blink_fast`, `fade`, `wipe`, `flash`, `rainbow`, `rainbow_fill`).
    - **Required LED state topic:** `led_node` MUST publish its current active color and effect on `/led/state` (`clover_msgs/msg/LedState`: `string effect`, `uint8 r`, `uint8 g`, `uint8 b`, `bool active`) using `TransientLocal` QoS (on every change + 2 Hz heartbeat) so the Web 3D viewer always reflects the live LED color.
  - `selfcheck.py` adapted for ROS 2 Jazzy.

## 3. Custom Improvements & Features

### 3.1. Camera Pipeline & 720p Throttled Topic
- Capture from CSI camera using `camera_ros` (libcamera) at **1280x720**.
- Inside the C++ composable container, implement a zero-copy splitter/throttler node (`camera_splitter_node`):
  - `/main_camera/image_raw` + scaled `/main_camera/camera_info`: fast downscaled stream (default 320x240 @ 30 FPS, configurable in launch YAML) for `aruco_detect` and `optical_flow` to keep CPU load low on RPi 4B.
  - `/main_camera/image_raw_throttled`: **1280x720 (720p) throttled to 5 FPS** (full HD slow stream, not downscaled).
  - `/aruco_detect/debug`: debug overlay image when ArUco is active.
  - `/optical_flow/debug`: optical flow debug image.

### 3.2. Single `.ini` Wi-Fi Manager
- Configuration file on FAT32 boot partition: `/boot/firmware/clover-wifi.ini` (symlinked to `/etc/clover/wifi.ini`) so users can edit Wi-Fi directly from any PC via SD card.
- Format:
  ```ini
  [wifi]
  ssid=
  psk=
  ap_psk=cloverwifi
  ```
- Implement a systemd service `clover-wifi.service` (using NetworkManager/`nmcli`) running on boot:
  - If `ssid` is empty: configure **Access Point (Hotspot) mode** with SSID `clover-XXXX` (last 4 hex chars of Pi serial/MAC), password `cloverwifi`, static IP `192.168.11.1/24` with DHCP.
  - If `ssid` and `psk` are filled: connect in **Client (STA) mode** to that network (if connection fails after 30s, fall back to AP mode so the user is never locked out).
  - `ap_psk` optionally overrides the hotspot password; it defaults to `cloverwifi` and must be at least 8 characters.

### 3.5. Clever Show Client (Optional Mode)
- ROS 2 Python 3.12 package `ws/src/clover_show` ports the drone client and failsafe from `reference/clever-show/drone/` while preserving the laptop server's UDP `server_ip` discovery, TCP message framing, telemetry requests, CSV animation format, and LED synchronization.
- The active config is `/home/clover/clever-show/client.ini`; package defaults are installed under `share/clover_show/config/client.ini` and linked on the first service start. Animation uploads are stored next to the config.
- `system/clover-show.service` runs the ROS 2 client and `/emergency_land` watchdog, but remains **disabled by default**. It is enabled only by `sudo clover-show on`.
- Install `system/clover-show` as `/usr/local/bin/clover-show`. `on` enables/starts `clover-show.service` and `chrony`, then reports Wi-Fi mode and addresses; `off` stops/disables the show client; `status` reports service, Wi-Fi/SSID/IP, and chrony synchronization.
- `chrony` provides the system clock synchronization used for scheduled animation start times. The network client continues to follow the original server's broadcast discovery and optional NTP config settings.
- The Wi-Fi manager reads `[wifi] ap_psk=` from `/boot/firmware/clover-wifi.ini` (default `cloverwifi`) and uses it for the recoverable hotspot password.
- Stage 6 does not create `image_builder/`; image integration is reserved for Stage 7.

### 3.3. Web Dashboard (Port 80)
- **Tech Stack:** Ultra-lightweight and **100% offline-capable** (zero external CDN links, since the Pi often runs in Hotspot AP mode without internet):
  - Static HTML5/CSS3/Vanilla JS + locally bundled `three.min.js` & `OrbitControls.js` served by `nginx`.
  - Lightweight Python 3.12 (`aiohttp` + `rclpy`) daemon (`clover_web_backend`) serving REST APIs, a 2 Hz status WebSocket (`/api/ws/status`), and a smooth 15–20 Hz 3D telemetry WebSocket (`/api/ws/3d`).
  - `web_video_server` (C++, port 8080, proxied under `/stream/`).
  - `ttyd` (lightweight C web terminal, proxied under `/terminal/`).
- **UI Design:** Clean, modern, dark-themed minimalist dashboard.
- **Left Sidebar Navigation:**
  1. `Обзор` (Overview)
  2. `Топики` (Topics)
  3. `Изображения` (Images)
  4. `3D визуализация` (3D Visualization)
  5. `Калибровка` (Calibration — live attitude, autocalibration status, and controls)
  6. `Терминал` (Terminal — embedded `ttyd` iframe)
  - *Lower sidebar section, below the main navigation:*
  7. `Документация` (Documentation — opens the offline HonKit build of upstream Clover `v0.25` and served locally at `/docs/`).
  8. `Логи` (Logs — on-demand system and ROS log viewer).
- **Tab: Обзор (Overview):**
  - **Top selector bar (3 switches):** `main` (`/main_camera/image_raw`), `HD` (`/main_camera/image_raw_throttled`), `aruco detect debug` (`/aruco_detect/debug`).
  - **Main workspace (2 columns, right of sidebar):**
    - *Left column:* Live MJPEG video stream of the selected topic + button directly below the stream: **"Открыть в отдельном окне"** (opens raw stream URL in a new tab).
    - *Right column:* If `aruco_detect` / `aruco_map` is disabled -> clean empty space. If enabled -> displays the actual retained `/aruco_map/image` snapshot via `/api/aruco_map.png`.
  - **Bottom Status Bar (pinned across bottom of Overview):**
    - **Wi-Fi:** Current mode (`Раздача` or `Клиент`). In AP mode -> displays IP addresses of all currently connected client devices (read from `iw` / DHCP leases). In Client mode -> displays the connected Wi-Fi SSID.
    - **ArUco карта:** Status (`Вкл`/`Выкл`), active map filename (e.g., `map.txt`), marker size & key map parameters, and total number of markers.
    - **Батарея:** Battery percentage & voltage from `/mavros/battery`.
    - **Дальномер:** Laser rangefinder distance formatted strictly as `0.00 м` from `/rangefinder/range`.
    - **Raspberry Pi:** CPU temperature (`°C`) and CPU load (`%`).
  - **Critical Error Alert Banner:** When the backend reports active `critical_errors`, show a high-visibility red alert banner pinned immediately above the Overview status bar. Display each Russian title with concise system or raw PX4 detail. Persistent hardware alerts clear automatically after their underlying condition resolves; transient MAVROS statustext alerts have a dismiss button.
- **Tab: Топики (Topics):**
  - Lists active ROS 2 topics with message types and expandable live message preview.
  - Checkbox at the top: **"Скрыть MAVLink топики"** — **checked by default**, hiding `/mavros/*` topics.
- **Tab: Изображения (Images):**
  - **Streams:** `main`, `HD` (720p throttled), `aruco detect debug`, `optical flow` (`/optical_flow/debug`).
  - Large stream viewport + button directly below: **"Открыть в новой вкладке"**.
- **Tab: 3D визуализация (3D Visualization — Three.js, offline bundled):**
  - Interactive 3D scene with smooth orbit/pan/zoom camera controls and a subtle ground grid.
  - **ArUco Map in 3D World:** When `aruco_detect` / `aruco_map` is enabled, fetch the parsed active map JSON (`/api/aruco_map.json`) and render every marker at its exact `(x, y, z, yaw, pitch, roll)` pose and physical `length` as a **crisp wireframe square** (lines) with its **numeric marker ID label** (crisp canvas sprite/text) displayed on/at the marker.
  - **Coordinate Axes (3 direction branches — X Red, Y Green, Z Blue):**
    - Render a 3-axis triad at the **world origin** (`0, 0, 0` of `aruco_map` / `map`).
    - Render a 3-axis triad attached directly to the **drone body**, rotating with the drone.
  - **Drone Model & Pose:**
    - Render a clean lightweight quadcopter mesh positioned relative to the ArUco map (`x, y` from `aruco_map` -> `base_link` TF or `/mavros/local_position/pose`).
    - **Orientation (Roll, Pitch, Yaw):** Driven by the flight controller orientation topic (`/mavros/local_position/pose` or `/mavros/imu/data`, aligned to the map frame).
    - **Altitude (`Z`):** Driven by the laser rangefinder topic (`/rangefinder/range`, with safe fallback to pose `Z` only when rangefinder data is missing/invalid).
  - **LED Halo Ring Under the Drone:**
    - Render a **thin circular ring** (subtle lightweight stroke/torus) horizontally just beneath the drone frame, following its position and tilt.
    - Dynamically color the ring using the live RGB values from `/led/state` (including blinking/effect updates when active; dim neutral gray when LEDs are off).
  - **Target Marker & Target Coordinate Highlighting:**
    - Consumes `/simple_offboard/target` (and `navigate_target` TF fallback).
    - If targeting an ArUco marker (matching `marker_id` or target coordinate coinciding with a map marker): highlight that marker's wireframe square with a **bright red outline** (красная обводка метки).
    - If targeting a coordinate in the `aruco_map` world: render a **bright red target dot/marker** at the target `(x, y, z)` coordinates (and a subtle vertical drop line to the map plane for depth perception).
  - **Ground Projection & Velocity Vector:**
    - Directly underneath the drone on the map plane (`Z = 0`): render an **orange dot** at `(drone.x, drone.y, 0)` (optionally linked to the drone with a faint vertical dashed altitude line).
    - When the drone is moving (horizontal speed > `0.05 м/с`, computed from `/mavros/local_position/velocity_local` transformed to `aruco_map` or smoothed TF velocity): draw a **velocity vector arrow** originating from the orange ground dot along the movement direction `(vx, vy)`, proportional in length to speed, with a live floating label showing the speed in **`0.00 м/с`** (e.g., `0.85 м/с`).

- **Tab: Калибровка (Calibration):**
  - Show a lightweight Three.js viewport with only the quadcopter, its body X/Y/Z axes, and a subtle level horizon reference ring. Keep the renderer stopped while another dashboard tab is active. Rotate the model smoothly from live roll, pitch, and yaw on `/api/ws/3d`.
  - Show roll, pitch, and yaw in degrees to one decimal place, the FCU connection badge, and the `ARMED` / `DISARMED` state.
  - Show the automatic calibration state and `MM:SS` countdown; display pause, active calibration, and armed states explicitly. Include the last result and buttons to start a calibration or pause/resume automatic calibration.
  - The UI calls `POST /api/calibration/trigger` and `POST /api/calibration/pause`. The backend subscribes to `/autocalib/status` and includes its parsed object in `/api/ws/status`.
- **Tab: Логи (Logs):**
  - Place this tab directly below `Документация` in the lower sidebar section.
  - Provide sources `all`, `clover`, `rosout`, `autocalib`, `wifi`, `web`, `show`, and `system` through `/api/ws/logs?source=<name>`. Systemd sources use an allowlisted `journalctl` command; `rosout` uses a temporary `/rosout` subscription.
  - Start log readers only while a Logs WebSocket client is connected. Stop the journal subprocess or destroy the ROS subscription immediately when the client disconnects, changes source, pauses, or navigates away.
  - Provide `/api/logs/download?source=<name>&lines=2000` as a plain text snapshot. The offline UI includes severity and text filters, autoscroll, pause, clear, download, and a client-side ring buffer capped at 2000 rows.

### 3.4. Auto-Calibration Service (`clover-autocalib.service`)
- Systemd service triggered after `clover.service` is active.
- **Workflow:**
  1. Wait until MAVROS reports `connected == true`, then wait **30 seconds** before the first calibration check.
  2. After that initial delay, check whether the drone is disarmed (`armed == false`) every **120 seconds**. If it is armed, skip that cycle without blinking LEDs and wait for the next 120-second check.
  3. Only when the FCU is connected and the drone is disarmed, start fast orange LED blinking via `/led/set_effect` (`effect: "blink_fast"`, `r: 255, g: 100, b: 0`).
  4. Trigger PX4 compass and level horizon calibration through `/mavros/cmd/command` using `MAV_CMD_PREFLIGHT_CALIBRATION` (command ID 241):
     - Configure parameters in `/etc/clover/autocalib.yaml`; defaults are `param2: 2.0` for quick compass calibration, `param5: 2.0` for level horizon calibration, and `timeout_sec: 45`.
     - Support sending compass and level horizon calibration as sequential command calls when PX4 requires separate calls.
     - Monitor `/mavros/statustext/recv` for calibration completion or failure, with the configured timeout.
  5. When calibration finishes, fails, or times out, stop orange blinking and restore the normal LED state (soft green on success, brief red flash on error, then the prior/idle state).
- After startup, calibration runs periodically every **120 seconds** while the vehicle is disarmed and the FCU remains connected.
- Publish `/autocalib/status` (`std_msgs/msg/String`) immediately on state changes and at 1 Hz with JSON fields `state`, `paused`, `seconds_until_next`, `interval_sec`, `armed`, `connected`, `last_result`, and `last_completed_ts`. Public states are `waiting_boot`, `idle`, `calibrating`, `paused`, `armed`, and `disconnected`.
- Provide `/autocalib/trigger` (`std_srvs/srv/Trigger`) for an immediate compass plus level horizon calibration when connected and disarmed; reject requests while armed, disconnected, or already calibrating. A manual run restarts the 120-second periodic countdown.
- Provide `/autocalib/set_paused` (`std_srvs/srv/SetBool`) to pause or resume automatic runs. Pausing freezes the schedule and restores the previous LED state if a calibration is active; resuming starts a fresh 120-second countdown.
- The dashboard exposes these services through `POST /api/calibration/trigger` and `POST /api/calibration/pause`.

## 4. Automated GitHub Actions Image Builder
Create `.github/workflows/build-image.yml` and modular scripts under `image_builder/`:
- **Trigger:** manual `workflow_dispatch` with required `release_tag` input (for example `v1.0.0-ros2`) and tag pushes matching `v*`. Grant `contents: write` so the workflow can create or update a GitHub Release. Do not run the image workflow as part of ordinary branch CI.
- **Stages:** `01-prepare-image.sh`, `02-chroot-install.sh`, `03-build-ws.sh`, `04-configure-system.sh`, and `05-shrink-pack.sh` prepare, customize, build, configure, and package the image in order. Mounts must be detached on both success and failure.
- **Pipeline (produces one ready-to-flash `.img.xz` and its checksum):**
  1. Run GitHub Actions image builds natively on `ubuntu-24.04-arm` so the ARM64 chroot installation and workspace compilation avoid emulation. Image builder scripts detect `uname -m`: on ARM64 they skip QEMU copying/registration/cleanup; on `x86_64` they install and register `qemu-user-static` as an automatic local/CI fallback. Download and verify the checksum of the latest official Ubuntu Server 24.04 LTS arm64 Raspberry Pi preinstalled image; enlarge its root partition for installation/build space and mount root and `/boot/firmware`.
  2. Configure Pi 4 UART0/PL011 for PX4 at 921600 baud, remove the AMA0 serial console, and enable I2C, SPI, and CSI camera auto-detection.
  3. Purge `snapd`, `ModemManager`, and unused packages; configure `systemd-zram-generator` for 50% of RAM with zstd.
  4. Install ROS 2 Jazzy base, MAVROS and GeographicLib datasets, `camera_ros`, `web_video_server`, `rmw_cyclonedds_cpp`, nginx, ttyd, NetworkManager, chrony, Python 3.12 dependencies, and every package in `system/peripherals-apt.txt`, `system/peripherals-pip.txt`, and `ws/src/clover_peripherals/requirements-hardware.txt`.
  5. Copy `ws/` to `/home/clover/clover_ws`, resolve `rosdep` dependencies, and build with `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release`; remove `build/` and `log/` after preserving `install/`.
  6. Fetch documentation directly from `https://github.com/CopterExpress/clover` at tag `v0.25` (`docs/`), build the multilingual GitBook with pinned HonKit and Node.js on the runner host, verify both offline search indexes and the local links, and install the static site at `/var/www/clover/docs` for offline `/docs/` access. Do not use the gitignored `reference/` directory in the image build. Install the offline Web UI and its locally bundled Three.js assets under `/var/www/clover`.
  7. Install `/boot/firmware/clover-wifi.ini` with `/etc/clover/wifi.ini` symlink, `/etc/clover/autocalib.yaml`, `/usr/local/bin/clover-show`, `/home/clover/clever-show/client.ini`, nginx configuration, and the Clover systemd units. Enable `clover-wifi`, `clover`, `clover-web-backend`, `clover-web`, `clover-ttyd`, and `clover-autocalib`; install `clover-show.service` disabled by default.
  8. Create user `clover` with password `clover`, passwordless sudo, and `dialout,i2c,spi,gpio,video,systemd-journal,adm` groups so the dashboard can read journald and kernel logs without sudo.
  9. Clean apt caches, shrink the image with `pishrink.sh`, compress using `xz -T0 -6`, and create a `.sha256` checksum. Create or update a GitHub Release with only the image and checksum attached.

## 5. Repository Structure
```text
.
├── AGENTS.md
├── reference/clover/          # Read-only Clover 0.25 reference
├── ws/src/
│   ├── clover_msgs/           # All .msg and .srv interfaces (incl. LedState, NavTarget)
│   ├── clover_core/           # simple_offboard, optical_flow, vpe_publisher, camera_splitter (C++ composable)
│   ├── aruco_pose/            # aruco_detect, aruco_map (C++ composable, OpenCV 4.x)
│   ├── clover_peripherals/    # vl53l1x, ws281x led (+ /led/state), selfcheck, autocalib node (Python 3.12)
│   ├── clover_bringup/        # ROS 2 launch files, CycloneDDS config, default params, aruco maps
│   └── clover_web/            # Static Web UI (offline Three.js) + lightweight Python backend
├── system/                    # systemd units, nginx config, wifi manager script, config.txt
├── image_builder/             # Modular chroot build scripts for RPi 4B image
└── .github/workflows/
    ├── ci-build-ws.yml        # Fast ROS 2 workspace CI build
    └── build-image.yml        # One-click GitHub Actions Release image builder
```

## 6. Coding Rules
- Use modern ROS 2 Jazzy C++ `.hpp` headers only (e.g., `<cv_bridge/cv_bridge.hpp>`, `<tf2_geometry_msgs/tf2_geometry_msgs.hpp>`, `<image_transport/image_transport.hpp>`); legacy `.h` headers are removed in Jazzy.
- For `ament_python` packages, never add `<buildtool_depend>ament_python</buildtool_depend>` in `package.xml` — only `<export><build_type>ament_python</build_type></export>`.
- Always verify C++ compilation with `colcon build` and Python syntax/tests before marking a task complete.
- Never use external CDN URLs in the Web UI; bundle all JS/CSS assets locally for offline AP operation.
- Never leave placeholder stubs or `TODO`s in critical flight, Wi-Fi, 3D visualization, or image-builder scripts.
- Keep launch files cleanly parameterized so ArUco, optical flow, LEDs, rangefinder, and web services can be toggled in one config file (`clover_bringup/config/clover.yaml`).
