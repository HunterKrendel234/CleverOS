"""ROS 2 drone-side client speaking the original CopterExpress Show protocol."""

from __future__ import annotations

import logging
import math
import os
import re
import socket
import subprocess
import struct
import threading
import time
from pathlib import Path
from typing import Any

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from geographiclib.geodesic import Geodesic
from mavros_msgs.msg import Altitude, State, StatusText
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, Range
from std_msgs.msg import Float64
from tf2_ros import StaticTransformBroadcaster

from .animation import Animation, Frame
from .config import ShowConfig
from .protocol import StreamDecoder, create_action_message, create_response, discovery_endpoint
from .ros_control import CloverControl


LOG = logging.getLogger("clover_show.client")
DEFAULT_CONFIG = "/home/clover/clever-show/client.ini"
DEFAULT_DATA_DIR = "/home/clover/clever-show"
MAV_STATE_NAMES = {
    0: "UNINIT", 1: "BOOT", 2: "CALIBRATING", 3: "STANDBY", 4: "ACTIVE",
    5: "CRITICAL", 6: "EMERGENCY", 7: "POWEROFF", 8: "TERMINATION",
}


def _quaternion(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


class SequenceRunner:
    """Cancelable/pauseable absolute-time frame scheduler used by remote show commands."""

    def __init__(self, execute):
        self._execute = execute
        self._condition = threading.Condition()
        self._thread: threading.Thread | None = None
        self._frames: list[Frame] = []
        self._start_at = 0.0
        self._cancelled = False
        self._paused = False
        self._paused_at = 0.0
        self.last_task = "No task"

    def start(self, frames: list[Frame], start_at: float) -> None:
        self.stop()
        with self._condition:
            self._frames = list(frames)
            self._start_at = float(start_at)
            self._cancelled = False
            self._paused = False
            self._thread = threading.Thread(target=self._run, name="clever-show-animation", daemon=True)
            self._thread.start()

    def stop(self) -> None:
        with self._condition:
            self._cancelled = True
            self._condition.notify_all()
        thread = self._thread
        if thread and thread is not threading.current_thread():
            thread.join(timeout=0.5)
        self._thread = None
        self.last_task = "No task"

    def pause(self) -> None:
        with self._condition:
            if not self._paused:
                self._paused = True
                self._paused_at = time.time()
            self._condition.notify_all()

    def resume(self, start_at: float | None = None) -> None:
        with self._condition:
            if self._paused:
                pause_delta = time.time() - self._paused_at
                self._start_at += pause_delta
                self._paused = False
            if start_at is not None and start_at > self._start_at:
                self._start_at = float(start_at)
            self._condition.notify_all()

    def _run(self) -> None:
        scheduled = self._start_at
        for frame in self._frames:
            with self._condition:
                while not self._cancelled:
                    if self._paused:
                        self._condition.wait()
                        continue
                    remaining = scheduled - time.time()
                    if remaining <= 0:
                        break
                    self._condition.wait(timeout=min(remaining, 0.2))
                if self._cancelled:
                    return
            self.last_task = frame.action
            try:
                self._execute(frame)
            except Exception:
                LOG.exception("Animation frame %s failed", frame.number)
                return
            scheduled += max(0.0, frame.delay)
        self.last_task = "No task"


class CloverShowNode(Node):
    def __init__(self, config_path: str | None = None):
        super().__init__("clover_show_client")
        self.config_path = Path(config_path or os.environ.get("CLOVER_SHOW_CONFIG", DEFAULT_CONFIG))
        if not self.config_path.exists():
            self.config_path.parent.mkdir(parents=True, exist_ok=True)
            try:
                from ament_index_python.packages import get_package_share_directory
                default = Path(get_package_share_directory("clover_show")) / "config" / "client.ini"
            except (ImportError, LookupError):
                default = Path(__file__).resolve().parents[1] / "config" / "client.ini"
            self.config_path.write_bytes(default.read_bytes())
        self.config = ShowConfig(self.config_path)
        self.data_dir = self.config_path.parent
        self.animation_path = self.data_dir / "animation.csv"
        self.animation = Animation(self.animation_path, self.config)
        self.control = CloverControl(self)
        self.fcu_state: State | None = None
        self.battery_state: BatteryState | None = None
        self.range_state: Range | None = None
        self.statustext: str | None = None
        self.pose: PoseStamped | None = None
        self.amsl_altitude = math.nan
        self.compass_heading = math.nan
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.runner = SequenceRunner(self.execute_frame)
        self._maintenance_lock = threading.Lock()
        self.create_subscription(State, "/mavros/state", self._state_callback, qos_profile_sensor_data)
        self.create_subscription(BatteryState, "/mavros/battery", self._battery_callback, qos_profile_sensor_data)
        self.create_subscription(Range, "/rangefinder/range", self._range_callback, qos_profile_sensor_data)
        self.create_subscription(StatusText, "/mavros/statustext/recv", self._statustext_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._pose_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(Altitude, "/mavros/altitude", self._altitude_callback,
                                 qos_profile_sensor_data)
        self.create_subscription(Float64, "/mavros/global_position/compass_hdg", self._compass_callback,
                                 qos_profile_sensor_data)
        self.network = ShowNetworkClient(self)
        self.network.start()
        if self.config.flight_frame_id == "floor":
            self._publish_floor_frame()
            if self.config.floor_frame_parent == "gps":
                self.create_timer(1.0, self._publish_gps_frame)
        elif self.config.flight_frame_id == "gps":
            self.create_timer(1.0, self._publish_gps_frame)
        self.get_logger().info(f"Clever Show ROS 2 client ready; animation: {self.animation.state}")

    def _state_callback(self, message: State) -> None:
        self.fcu_state = message

    def _battery_callback(self, message: BatteryState) -> None:
        self.battery_state = message

    def _range_callback(self, message: Range) -> None:
        self.range_state = message

    def _statustext_callback(self, message: StatusText) -> None:
        self.statustext = message.text

    def _pose_callback(self, message: PoseStamped) -> None:
        self.pose = message

    def _altitude_callback(self, message: Altitude) -> None:
        self.amsl_altitude = float(message.amsl)

    def _compass_callback(self, message: Float64) -> None:
        self.compass_heading = float(message.data)

    def _publish_floor_frame(self) -> None:
        translation = list(self.config.floor_frame_translation)
        rotation = [math.radians(float(value)) for value in self.config.floor_frame_rotation]
        if len(translation) != 3 or len(rotation) != 3:
            self.get_logger().error("FLOOR FRAME translation and rotation need three values")
            return
        message = TransformStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.config.floor_frame_parent
        message.child_frame_id = self.config.flight_frame_id
        message.transform.translation.x, message.transform.translation.y, message.transform.translation.z = translation
        q = _quaternion(*rotation)
        message.transform.rotation.x, message.transform.rotation.y = q[0], q[1]
        message.transform.rotation.z, message.transform.rotation.w = q[2], q[3]
        self.static_broadcaster.sendTransform(message)

    def _publish_gps_frame(self) -> None:
        telemetry = self.control.get_telemetry("map")
        values = (self.amsl_altitude, self.compass_heading)
        if telemetry is None or not all(math.isfinite(value) for value in values):
            return
        coords = (float(telemetry.lat), float(telemetry.lon), float(telemetry.x),
                  float(telemetry.y), float(telemetry.yaw), self.amsl_altitude,
                  self.compass_heading)
        if not all(math.isfinite(value) for value in coords):
            return
        inverse = Geodesic.WGS84.Inverse(
            coords[0], coords[1], float(self.config.gps_frame_lat), float(self.config.gps_frame_lon))
        distance = inverse["s12"]
        azimuth = math.radians(inverse["azi1"])
        dx, dy = distance * math.sin(azimuth), distance * math.cos(azimuth)
        z = 0.0
        if str(self.config.gps_frame_amsl) != "current":
            try:
                z = coords[2] - self.amsl_altitude + float(self.config.gps_frame_amsl)
            except ValueError:
                self.get_logger().error("Wrong AMSL height in GPS FRAME config")
                return
        yaw = math.radians(self.compass_heading) + float(telemetry.yaw) - math.radians(
            float(self.config.gps_frame_yaw))
        message = TransformStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.child_frame_id = "gps"
        message.transform.translation.x = float(telemetry.x) + dx
        message.transform.translation.y = float(telemetry.y) + dy
        message.transform.translation.z = z
        q = _quaternion(0.0, 0.0, yaw)
        message.transform.rotation.x, message.transform.rotation.y = q[0], q[1]
        message.transform.rotation.z, message.transform.rotation.w = q[2], q[3]
        self.static_broadcaster.sendTransform(message)

    def telemetry(self) -> dict[str, Any]:
        result = self.control.get_telemetry(str(self.config.flight_frame_id))
        fcu_connected = bool(self.fcu_state and self.fcu_state.connected)
        mode = self.fcu_state.mode if self.fcu_state else "NO_FCU"
        armed = bool(self.fcu_state and self.fcu_state.armed)
        position: Any = "NO_POS"
        ros_telemetry = result if result and fcu_connected else None
        if ros_telemetry is not None and not math.isnan(float(ros_telemetry.x)):
            position = (float(ros_telemetry.x), float(ros_telemetry.y), float(ros_telemetry.z),
                        math.degrees(float(ros_telemetry.yaw)), str(self.config.flight_frame_id))
        if not fcu_connected:
            battery: Any = (math.nan, math.nan)
            fcu_status: Any = "NO_FCU"
            selfcheck: Any = ["NO_FCU"]
        else:
            voltage = float(ros_telemetry.voltage) if ros_telemetry is not None else math.nan
            percent = float(self.battery_state.percentage) if self.battery_state else math.nan
            battery = (voltage, percent)
            fcu_status = MAV_STATE_NAMES.get(int(self.fcu_state.system_status), "NO_FCU")
            check_results = self.selfcheck()
            selfcheck = check_results if check_results else "OK"

        if ros_telemetry:
            start_frame = self.animation.get_start_frame("fly")
            if start_frame:
                start_action = self.animation.get_start_action(float(ros_telemetry.z), fcu_status)
                start_position: Any = [start_frame.x, start_frame.y, start_frame.z, start_frame.yaw,
                                       start_action, self.animation.start_time]
            else:
                start_position = [math.nan, math.nan, math.nan, math.nan,
                                  "error: can't get start pos in animation", math.nan]
        else:
            start_position = [math.nan, math.nan, math.nan, math.nan, "error: no telemetry data", math.nan]

        try:
            repository_dir = Path(__file__).resolve().parents[4]
            version = subprocess.check_output(["git", "-C", str(repository_dir), "log", "--pretty=format:%h", "-n", "1"],
                                              stderr=subprocess.DEVNULL, text=True, timeout=1).strip()
        except (OSError, subprocess.SubprocessError):
            version = "unknown"
        config_version = f"{self.config.config_name} V{self.config.config_version}"
        return {
            "git_version": version,
            "animation_info": [self.animation.id, self.animation.state],
            "battery": battery,
            "armed": armed,
            "fcu_status": fcu_status,
            "calibration_status": self.statustext or "UNKNOWN",
            "mode": mode,
            "selfcheck": selfcheck,
            "current_position": position,
            "start_position": start_position,
            "last_task": self.runner.last_task,
            "time_delta": time.time(),
            "config_version": config_version,
        }

    def selfcheck(self) -> list[str]:
        service_names = (
            ("navigate", "/navigate"), ("set_position", "/set_position"),
            ("set_rates", "/set_rates"), ("set_mode", "/mavros/set_mode"),
            ("get_telemetry", "/get_telemetry"), ("arming", "/mavros/cmd/arming"),
            ("land", "/land"), ("param_get", "/mavros/param/get"),
        )
        failures = []
        for key, service_name in service_names:
            try:
                available = self.control.clients[key].wait_for_service(timeout_sec=0.1)
            except Exception:
                available = False
            if not available:
                failures.append(f"[Ros services]: Err: ROS service {service_name} is not available!")
        if not self.fcu_state or not self.fcu_state.connected:
            failures.append("[FCU connection]: Err: Flight controller is not connected!")
            return failures
        telemetry = self.control.get_telemetry("body")
        if telemetry is None:
            return failures + ["[FCU connection]: Err: Flight telemetry is not available!"]
        for label, values, limit, prefix in (
            ("Linear velocity estimation", (telemetry.vx, telemetry.vy, telemetry.vz), 0.15,
             ("X", "Y", "Z")),
            ("Angular velocity estimation", (telemetry.pitch_rate, telemetry.roll_rate, telemetry.yaw_rate),
             0.05, ("Pitch", "Roll", "Yaw")),
        ):
            if any(math.isnan(float(value)) for value in values):
                message = "Velocity estimation is not available" if label.startswith("Linear") else \
                    "Angular velocities estimation is not available"
                failures.append(f"[{label}]: Err: {message}")
            else:
                for axis, value in zip(prefix, values):
                    if float(value) >= limit:
                        suffix = "m/s" if label.startswith("Linear") else "rad/s"
                        failures.append(f"[{label}]: Err: {axis} velocity estimation: {float(value):.3f} {suffix}")
        angles = (telemetry.pitch, telemetry.roll, telemetry.yaw)
        if any(math.isnan(float(value)) for value in angles):
            failures.append("[Angles estimation]: Err: Angular velocities estimation is not available")
        else:
            for axis, value in zip(("Pitch", "Roll"), angles[:2]):
                if abs(float(value)) >= math.radians(5.0):
                    failures.append(
                        f"[Angles estimation]: Err: {axis} estimation: {float(value):.3f} rad;"
                        f"{math.degrees(float(value)):.3f} degrees"
                    )
        return failures

    def calibration_status(self) -> str:
        names = ("CAL_GYRO0_ID", "CAL_MAG0_ID", "CAL_ACC0_ID")
        labels = ("gyro", "mag", "acc")
        responses = [self.control.get_param(name) for name in names]
        if any(response is None or not response.success for response in responses):
            return "NO_INFO"
        uncalibrated = [f"{label}: uncalibrated" for label, response in zip(labels, responses)
                        if response.value.integer == 0]
        return "; ".join(uncalibrated) if uncalibrated else "OK"

    def load_params(self) -> bool:
        path = self.data_dir / "temp.params"
        try:
            lines = path.read_text(encoding="utf-8").splitlines()
        except OSError as exc:
            self.get_logger().error(f"Could not read {path}: {exc}")
            return False
        result = True
        for row_number, line in enumerate(lines, start=1):
            fields = line.split("\t")
            if len(fields) == 5 and "#" not in fields[0]:
                try:
                    name = fields[2]
                    kind = int(fields[4])
                    value = int(fields[3]) if kind == 6 else float(fields[3])
                    response = self.control.set_param(
                        name, integer=value if kind == 6 else None,
                        real=value if kind != 6 else None)
                    if response is None or not response.success:
                        result = False
                        self.get_logger().warning(f"Could not set MAVROS parameter at line {row_number}")
                except ValueError:
                    result = False
                    self.get_logger().warning(f"Could not parse MAVROS parameter at line {row_number}")
            elif "#" not in fields[0]:
                result = False
                self.get_logger().warning(f"Could not parse MAVROS parameter line {row_number}")
        return result

    def execute_frame(self, frame: Frame) -> None:
        frame_id = str(self.config.flight_frame_id)
        use_leds = bool(self.config.led_use)
        if frame.action == "stand":
            if use_leds:
                self.control.set_led("fill", *frame.get_color())
            return
        if frame.action == "takeoff":
            self.takeoff(float(self.config.flight_takeoff_height), frame_id)
            return
        if frame.action == "land":
            self.land(frame_id=frame_id, use_leds=use_leds)
            return
        if frame.action in ("reach", "reach_arm"):
            self.reach_point(frame, frame_id, auto_arm=frame.action == "reach_arm")
        elif frame.action in ("fly", "arm") and frame.pose_is_valid():
            response = self.control.set_position(x=frame.x, y=frame.y, z=frame.z, yaw=frame.yaw,
                                                 frame_id=frame_id, auto_arm=frame.action == "arm")
            if response is not None and not response.success:
                self.get_logger().error(f"Animation set_position failed: {response.message}")
        if use_leds:
            self.control.set_led("fill", *frame.get_color())

    def takeoff(self, height: float, frame_id: str) -> None:
        if self.config.led_use and self.config.led_takeoff_indication:
            self.control.set_led("wipe", 255, 0, 0)
        response = self.control.navigate(z=height, yaw=math.nan, speed=1.0, frame_id="body", auto_arm=True)
        if response is None or not response.success:
            raise RuntimeError("Clover rejected takeoff setpoint")
        timeout = float(self.config.flight_takeoff_time)
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            if self.runner._cancelled:
                return
            telemetry = self.control.get_telemetry(frame_id)
            if telemetry and abs(float(telemetry.z)) >= height - 0.2:
                break
            time.sleep(0.025)
        if self.config.led_use and self.config.led_takeoff_indication:
            self.control.set_led("blink_fast", 0, 255, 0)

    def reach_point(self, frame: Frame, frame_id: str, auto_arm: bool = False) -> bool:
        response = self.control.navigate(x=frame.x, y=frame.y, z=frame.z, yaw=frame.yaw,
                                         frame_id=frame_id, auto_arm=auto_arm)
        if response is None or not response.success:
            return False
        started = time.monotonic()
        timeout = float(self.config.flight_takeoff_time)
        while time.monotonic() - started < timeout:
            if self.runner._cancelled:
                return False
            telemetry = self.control.get_telemetry(frame_id)
            if telemetry:
                delta = math.sqrt((frame.x - telemetry.x) ** 2 + (frame.y - telemetry.y) ** 2
                                  + (frame.z - telemetry.z) ** 2)
                if delta <= 0.2:
                    return True
            time.sleep(0.025)
        return False

    def land(self, frame_id: str = "map", use_leds: bool = True) -> None:
        self.runner.stop()
        if use_leds:
            self.control.set_led("fill", 0, 0, 0)
            self.control.set_led("blink_fast", 255, 0, 0)
        response = self.control.trigger("land")
        if response is None or not response.success:
            self.get_logger().warning("The /land service did not accept the request")
            return
        deadline = time.monotonic() + float(self.config.flight_land_timeout)
        while time.monotonic() < deadline:
            if self.fcu_state is not None and not self.fcu_state.armed:
                self.control.trigger("release")
                break
            time.sleep(0.1)
        else:
            self.control.set_armed(False)
        if use_leds:
            self.control.set_led("fill", 0, 0, 0)


class ShowNetworkClient:
    """TCP command/telemetry connection and UDP server auto-discovery."""

    def __init__(self, node: CloverShowNode):
        self.node = node
        self.config = node.config
        self.connected = False
        self.server_socket: socket.socket | None = None
        self.client_id = self.config.client_id()
        self._discovered: tuple[str, int] | None = None
        self._discovery_event = threading.Event()
        self._stop_event = threading.Event()
        self._send_lock = threading.Lock()
        self._last_telemetry = 0.0
        self._thread: threading.Thread | None = None
        self._discovery_thread: threading.Thread | None = None
        self._attempts = 0

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name="clever-show-network", daemon=True)
        self._thread.start()
        if self.config.broadcast_use:
            self._discovery_thread = threading.Thread(target=self._discover, name="clever-show-discovery", daemon=True)
            self._discovery_thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        self._discovery_event.set()
        self._close_socket()

    def _discover(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            if hasattr(socket, "SO_REUSEPORT"):
                try:
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
                except OSError:
                    pass
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            sock.bind(("", int(self.config.broadcast_port)))
            sock.settimeout(0.5)
            while not self._stop_event.is_set():
                try:
                    packet, _address = sock.recvfrom(max(65535, int(self.config.server_buffer_size)))
                except socket.timeout:
                    continue
                except OSError:
                    break
                endpoint = discovery_endpoint(packet)
                if endpoint is None:
                    continue
                with self._send_lock:
                    self._discovered = endpoint
                    self.config.set("SERVER", "host", endpoint[0])
                    self.config.set("SERVER", "port", endpoint[1])
                    self.config.save()
                self._discovery_event.set()
                self._repair_chrony(endpoint[0])
                self.node.get_logger().info(f"Discovered Clever Show server at {endpoint[0]}:{endpoint[1]}")
        except OSError as exc:
            self.node.get_logger().warning(f"UDP discovery listener unavailable: {exc}")
        finally:
            sock.close()

    def _repair_chrony(self, host: str) -> None:
        if not self.config.ntp_use:
            return
        try:
            subprocess.run(["chronyc", "add", "server", host, "iburst"],
                           check=False, capture_output=True, text=True, timeout=2)
        except (OSError, subprocess.SubprocessError):
            self.node.get_logger().debug("chrony server update was not available")

    def _connect(self) -> socket.socket | None:
        endpoint = self._discovered or (str(self.config.server_host), int(self.config.server_port))
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(2.0)
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            if hasattr(socket, "TCP_KEEPIDLE"):
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPIDLE, 1)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPINTVL, 3)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPCNT, 5)
            sock.connect(endpoint)
            sock.settimeout(0.25)
            self.node.get_logger().info(f"Connected to Clever Show server {endpoint[0]}:{endpoint[1]}")
            return sock
        except OSError as exc:
            self.node.get_logger().debug(f"Clever Show server {endpoint[0]}:{endpoint[1]} is unavailable: {exc}")
            sock.close()
            return None

    def _run(self) -> None:
        while not self._stop_event.is_set() and rclpy.ok():
            sock = self._connect()
            if sock is None:
                self._attempts += 1
                if self.config.broadcast_use and self._attempts >= 3:
                    self._discovery_event.clear()
                    self._discovery_event.wait(6.0)
                    self._attempts = 0
                else:
                    self._stop_event.wait(2.0)
                continue
            self._attempts = 0
            self.server_socket = sock
            self.connected = True
            decoder = StreamDecoder()
            self._last_telemetry = 0.0
            try:
                while not self._stop_event.is_set() and rclpy.ok():
                    self._transmit_telemetry()
                    try:
                        data = sock.recv(max(1024, int(self.config.server_buffer_size)))
                    except socket.timeout:
                        continue
                    if not data:
                        break
                    for header, content in decoder.feed(data):
                        try:
                            self._process_message(header, content)
                        except Exception as exc:
                            self.node.get_logger().error(f"Clever Show message handling failed: {exc}")
            except (OSError, ValueError) as exc:
                self.node.get_logger().warning(f"Clever Show connection reset: {exc}")
            finally:
                self.connected = False
                self._close_socket()
        self.connected = False

    def _close_socket(self) -> None:
        sock, self.server_socket = self.server_socket, None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            sock.close()

    def _transmit_telemetry(self) -> None:
        frequency = float(self.config.telemetry_frequency)
        if not self.config.telemetry_transmit or frequency <= 0.0:
            return
        now = time.monotonic()
        if now - self._last_telemetry < 1.0 / frequency:
            return
        self._last_telemetry = now
        self._send(create_action_message("telemetry", kwargs={"value": self.node.telemetry()}))

    def _send(self, packet: bytes) -> None:
        sock = self.server_socket
        if not sock:
            return
        try:
            with self._send_lock:
                sock.sendall(packet)
        except OSError as exc:
            self.node.get_logger().warning(f"Could not send to Clever Show server: {exc}")
            self._close_socket()

    def _process_message(self, header: dict[str, Any], content: Any) -> None:
        kind = header.get("message-type")
        if kind == "request":
            self._request(header, content)
        elif kind == "message":
            action = header.get("action")
            if action == "filetransfer":
                self._receive_file(header, content)
            else:
                self._action(str(action), content.get("kwargs", {}) if isinstance(content, dict) else {})

    def _request(self, header: dict[str, Any], content: dict[str, Any]) -> None:
        request_name = str(content.get("requested_value", ""))
        request_id = int(content.get("request_id", 0))
        kwargs = content.get("kwargs", {}) or {}
        value: Any = None
        binary = request_name == "filetransfer"
        if binary:
            try:
                value = self._read_file(kwargs["filepath"])
            except (KeyError, OSError):
                return
        elif request_name == "id":
            new_id = kwargs.get("new_id")
            if new_id:
                self.config.set("", "id", str(new_id), write=True)
                self.client_id = self.config.client_id()
            value = self.client_id
        elif request_name == "clover_dir":
            value = "/home/clover/clover_ws"
        elif request_name == "config":
            value = {"config": self.config.full_dict()}
            if kwargs.get("send_configspec"):
                value["configspec"] = {}
        elif request_name == "time":
            try:
                value = self._ntp_time() if self.config.ntp_use else time.time()
            except OSError as exc:
                self.node.get_logger().warning(f"Configured NTP server is unavailable: {exc}")
                value = time.time()
        elif request_name == "telemetry":
            value = self.node.telemetry()
        elif request_name == "anim_id":
            value = self.node.animation.id
        elif request_name == "selfcheck":
            value = self.node.selfcheck() if self.node.fcu_state and self.node.fcu_state.connected else \
                "NOT_CONNECTED_TO_FCU"
        elif request_name == "batt_voltage":
            telemetry = self.node.control.get_telemetry("body")
            value = float(telemetry.voltage) if telemetry else math.nan
        elif request_name == "cell_voltage":
            telemetry = self.node.control.get_telemetry("body")
            value = float(telemetry.cell_voltage) if telemetry else math.nan
        elif request_name == "sys_status":
            value = (MAV_STATE_NAMES.get(int(self.node.fcu_state.system_status), "NO_FCU")
                     if self.node.fcu_state else "NO_FCU")
        elif request_name == "cal_status":
            value = self.node.calibration_status() if self.node.fcu_state and self.node.fcu_state.connected \
                else "NOT_CONNECTED_TO_FCU"
        elif request_name == "position":
            telemetry = self.node.control.get_telemetry(str(self.config.flight_frame_id))
            value = ("{:.2f} {:.2f} {:.2f} {:.1f} {}".format(
                telemetry.x, telemetry.y, telemetry.z, math.degrees(telemetry.yaw), self.config.flight_frame_id)
                if telemetry else "NO_POS")
        elif request_name in ("calibrate_gyro", "calibrate_level"):
            params = [0.0] * 7
            params[0 if request_name == "calibrate_gyro" else 4] = 1.0 if request_name == "calibrate_gyro" else 2.0
            state_level = int(self.node.fcu_state.system_status) if self.node.fcu_state else 255
            response = self.node.control.command_long(241, tuple(params)) if state_level <= 3 else None
            value = self.node.calibration_status() if response and response.success else "CALIBRATION_COMMAND_FAILED"
        elif request_name == "load_params":
            value = self.node.load_params()
        else:
            self.node.get_logger().warning(f"Unknown Clever Show request {request_name}")
            return
        self._send(create_response(request_name, request_id, value, filetransfer=binary))

    def _ntp_time(self) -> float:
        packet = b"\x1b" + 47 * b"\0"
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as ntp_socket:
            ntp_socket.settimeout(2.0)
            ntp_socket.sendto(packet, (str(self.config.ntp_host), int(self.config.ntp_port)))
            response, _address = ntp_socket.recvfrom(1024)
        if len(response) < 48:
            raise OSError("Short NTP reply")
        seconds, fraction = struct.unpack("!II", response[40:48])
        return seconds + fraction / 2**32 - 2208988800

    def _read_file(self, filepath: str) -> bytes:
        candidate = self.node.data_dir / Path(filepath).name
        resolved = candidate.resolve()
        if resolved.parent != self.node.data_dir.resolve() or resolved.name not in {
            "animation.csv", "client.ini", "temp.params"
        }:
            raise OSError("Clever Show file request is outside allowed config directory")
        return resolved.read_bytes()

    def _receive_file(self, header: dict[str, Any], content: bytes) -> None:
        name = Path(str(header.get("filepath", ""))).name
        if name not in {"animation.csv", "client.ini", "temp.params"}:
            self.node.get_logger().warning(f"Ignoring transferred Clever Show file {name!r}")
            return
        target = self.node.data_dir / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(content)
        if name == "client.ini":
            self.config.load()
        self.node.animation = Animation(self.node.animation_path, self.config)

    def _action(self, action: str, kwargs: dict[str, Any]) -> None:
        try:
            if action == "config":
                mode = kwargs.get("mode", "modify")
                self.config.merge(kwargs.get("config", {}), replace=mode == "rewrite")
                self.config.save()
                self.config.load()
                self.node.animation = Animation(self.node.animation_path, self.config)
            elif action == "execute":
                command = kwargs.get("command")
                if command:
                    subprocess.Popen(str(command), shell=True, cwd=self.node.data_dir,
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            elif action == "update_animation":
                self.node.animation = Animation(self.node.animation_path, self.config)
            elif action == "move_start":
                self._move_animation_start()
            elif action == "reset_start":
                current = list(self.config.animation_private_offset)
                self.config.set("ANIMATION", "private_offset", [0.0, 0.0, current[2]], write=True)
            elif action == "set_z_to_ground":
                telemetry = self.node.control.get_telemetry(str(self.config.flight_frame_id))
                if telemetry:
                    offset = list(self.config.animation_private_offset)
                    offset[2] = float(telemetry.z)
                    self.config.set("ANIMATION", "private_offset", offset, write=True)
            elif action == "reset_z_offset":
                offset = list(self.config.animation_private_offset)
                offset[2] = 0.0
                self.config.set("ANIMATION", "private_offset", offset, write=True)
            elif action == "service_restart":
                self._restart_service(str(kwargs["name"]))
            elif action == "repair_chrony":
                self._repair_chrony(str(self.config.server_host))
            elif action == "led_test":
                self.node.control.set_led("flash", 255, 255, 255)
            elif action == "led_fill":
                self.node.control.set_led("fill", kwargs.get("red", 0), kwargs.get("green", 0), kwargs.get("blue", 0))
            elif action == "takeoff":
                self.node.runner.start([Frame(0, 0, 0, float(self.config.flight_takeoff_height), math.nan,
                                              0, 255, 0, 0, "takeoff")], time.time())
            elif action == "takeoff_z":
                self._takeoff_z(float(kwargs["z"]))
            elif action == "land":
                self.node.runner.start([Frame(0, 0, 0, 0, math.nan, 255, 0, 0, 0, "land")], time.time())
            elif action == "emergency_land":
                response = self.node.control.trigger("emergency_land")
                if response:
                    self.node.get_logger().info(f"Emergency landing request: {response.message}")
            elif action == "disarm":
                self.node.runner.stop()
                self.node.control.set_armed(False)
                self.node.control.trigger("release")
            elif action == "stop":
                self.node.runner.stop()
            elif action == "pause":
                self.node.runner.pause()
            elif action == "resume":
                self.node.runner.resume(float(kwargs.get("time", 0)))
            elif action == "start":
                self._start_animation(float(kwargs["time"]))
            elif action == "flip":
                self._flip()
            elif action == "test":
                self.node.get_logger().info("Clever Show protocol test command received")
            elif action == "update_repo":
                self._run_background(["git", "-C", str(self.node.data_dir), "fetch"])
                self._run_background(["git", "-C", str(self.node.data_dir), "pull", "--rebase"])
            elif action == "reboot_fcu":
                self._reboot_fcu()
            elif action == "reboot_all":
                self._reboot_fcu()
                self._run_background(["sudo", "-n", "systemctl", "reboot"])
            else:
                self.node.get_logger().warning(f"Unknown Clever Show action {action}")
        except (KeyError, TypeError, ValueError) as exc:
            self.node.get_logger().error(f"Invalid {action} command: {exc}")

    def _start_animation(self, start_time: float) -> None:
        telemetry = self.node.control.get_telemetry(str(self.config.flight_frame_id))
        if self.node.animation.state != "OK":
            self.node.get_logger().error(f"start: bad animation state: {self.node.animation.state}")
            return
        action = self.node.animation.get_start_action(
            float(telemetry.z) if telemetry else math.nan,
            "ACTIVE" if self.node.fcu_state and self.node.fcu_state.armed else "STANDBY")
        frames = self.node.animation.get_output_frames(action)
        if action.startswith("error") or not frames:
            self.node.get_logger().error(f"start: no playable frames: {action}")
            return
        self.node.runner.start(frames, start_time)

    def _takeoff_z(self, z: float) -> None:
        telemetry = self.node.control.get_telemetry(str(self.config.flight_frame_id))
        if telemetry:
            frame = Frame(0, float(telemetry.x), float(telemetry.y), z, math.nan, 0, 255, 0, 0, "reach_arm")
            self.node.runner.start([frame], time.time())

    def _move_animation_start(self) -> None:
        start_frame = self.node.animation.get_start_frame("fly")
        telemetry = self.node.control.get_telemetry(str(self.config.flight_frame_id))
        if start_frame and telemetry:
            offset = list(self.config.animation_private_offset)
            offset[0] += float(telemetry.x) - start_frame.x
            offset[1] += float(telemetry.y) - start_frame.y
            self.config.set("ANIMATION", "private_offset", offset, write=True)
            self.node.animation = Animation(self.node.animation_path, self.config)

    def _flip(self) -> None:
        telemetry = self.node.control.get_telemetry(str(self.config.flight_frame_id))
        if not telemetry or float(telemetry.z) < 2.0:
            self.node.get_logger().warning("Cannot flip below 2 m")
            return
        self.node.control.set_rates(thrust=1.0)
        time.sleep(0.1)
        self.node.control.set_rates(roll_rate=30.0, thrust=0.2)

    @staticmethod
    def _run_background(command: list[str]) -> None:
        try:
            subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError as exc:
            LOG.warning("Could not start command %s: %s", command[0], exc)

    def _restart_service(self, name: str) -> None:
        aliases = {
            "clover": "clover.service",
            "clever": "clover.service",
            "clever-show": "clover-show.service",
            "clover-show": "clover-show.service",
        }
        service = aliases.get(name, name)
        if not re.fullmatch(r"[A-Za-z0-9_.@-]+\.service", service):
            self.node.get_logger().warning(f"Ignoring invalid service name {name!r}")
            return
        self._run_background(["sudo", "-n", "systemctl", "restart", service])

    def _reboot_fcu(self) -> None:
        result = self.node.control.command_long(246, (1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        if not result or not result.success:
            self.node.get_logger().warning("MAVROS did not accept the FCU reboot command")

    def _repair_chrony(self, host: str) -> None:
        if not self.config.ntp_use:
            return
        try:
            subprocess.run(["chronyc", "add", "server", host, "iburst"],
                           check=False, capture_output=True, text=True, timeout=2)
        except (OSError, subprocess.SubprocessError):
            self.node.get_logger().debug("chrony server update was not available")


def main(args=None) -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    rclpy.init(args=args)
    from .failsafe import FailsafeNode
    client = CloverShowNode()
    failsafe = FailsafeNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(client)
    executor.add_node(failsafe)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        client.network.stop()
        client.runner.stop()
        executor.shutdown()
        client.destroy_node()
        failsafe.destroy_node()
        rclpy.shutdown()
