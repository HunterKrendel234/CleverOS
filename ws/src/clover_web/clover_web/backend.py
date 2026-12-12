"""aiohttp dashboard API backed by a lightweight ROS 2 telemetry node."""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import math
import os
from pathlib import Path
import threading
from typing import TYPE_CHECKING, Any

from aiohttp import WSMsgType, web
import cv2
import numpy as np
import yaml

from .archive import LOG_DIRECTORY, log_page, session_files
from .critical import hardware_alert
from .logs import (
    build_journal_command,
    format_rosout_record,
    parse_journal_line,
    render_log_text,
    validate_log_source,
)
from .map_data import apply_live_markers, load_map_info, render_map_svg, resolve_map_path
from .system_info import CpuMetrics, WifiStatusReader, read_image_version
from .telemetry import (
    BATTERY_TITLE,
    CPU_TITLE,
    battery_is_critical,
    is_finite_number,
    status_payload,
)

if TYPE_CHECKING:
    from .ros_node import DashboardNode


LOG = logging.getLogger("clover_web_backend")


def resolve_config_path() -> Path:
    env_path = os.environ.get("CLOVER_CONFIG")
    if env_path:
        return Path(env_path).expanduser()
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("clover_bringup")) / "config" / "clover.yaml"


def read_config(path: Path) -> dict[str, Any]:
    config = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    if not isinstance(config, dict):
        raise ValueError(f"{path}: expected a YAML mapping")
    for section in ("features", "aruco", "aruco_detect", "aruco_map", "clover_web"):
        if config.get(section) is not None and not isinstance(config[section], dict):
            raise ValueError(f"{path}: {section} must be a YAML mapping")
    return config


def load_config(path: Path | None = None) -> tuple[dict[str, Any], Path]:
    path = path if path is not None else resolve_config_path()
    config = read_config(path)
    from ament_index_python.packages import get_package_share_directory

    maps_dir = Path(get_package_share_directory("clover_bringup")) / "maps"
    if path.parent.name == "config" and path.parent.parent.name == "clover_bringup":
        maps_dir = path.parent.parent / "maps"
    return config, maps_dir


def dashboard_features(config: dict[str, Any]) -> dict[str, bool]:
    features = config.get("features") or {}
    camera_on = bool(features.get("camera", True))
    aruco_on = camera_on and bool(features.get("aruco", False))
    return {
        "camera": camera_on,
        "optical_flow": camera_on and bool(features.get("optical_flow", True)),
        "aruco_detect": aruco_on and bool(features.get("aruco_detect", False)),
        "aruco_map": aruco_on and bool(features.get("aruco_map", False)),
    }


def file_revision(path: Path | None) -> tuple[int, int, int] | None:
    if path is None:
        return None
    try:
        stat = path.stat()
    except FileNotFoundError:
        return None
    return stat.st_mtime_ns, stat.st_size, stat.st_ino


def critical_alerts(snapshot: dict[str, Any], cpu: dict[str, float | None]) -> list[dict[str, Any]]:
    alerts = list(snapshot.get("persistent_errors", []))
    battery = snapshot.get("battery") or {}
    if battery.get("available"):
        voltage = battery.get("voltage", math.nan)
        percentage = battery.get("percentage", math.nan)
        if battery_is_critical(voltage, percentage, battery.get("cell_voltage")):
            percent_text = (
                f"Заряд {float(percentage) * 100:.1f}%"
                if is_finite_number(percentage) and float(percentage) >= 0.0
                else "Заряд критически низкий"
            )
            voltage_text = f"{float(voltage):.2f} В" if is_finite_number(voltage) and float(voltage) >= 0.0 else "напряжение недоступно"
            alerts.append(
                hardware_alert("battery_critical", BATTERY_TITLE, f"{percent_text}; {voltage_text}")
            )
    temperature = cpu.get("temperature_c")
    if is_finite_number(temperature) and float(temperature) > 90.0:
        alerts.append(
            hardware_alert("cpu_overheating", CPU_TITLE, f"Температура процессора {float(temperature):.1f} °C")
        )
    alerts.extend(snapshot.get("transient_errors", []))
    return alerts


def build_status_payload(
    snapshot: dict[str, Any],
    *,
    wifi: dict[str, Any],
    map_info: dict[str, Any],
    cpu: dict[str, float | None],
    image_version: str = "v1.0.0",
    features: dict[str, bool] | None = None,
) -> dict[str, Any]:
    return status_payload(
        snapshot,
        wifi=wifi,
        aruco_map=map_info,
        cpu=cpu,
        critical_errors=critical_alerts(snapshot, cpu),
        image_version=image_version,
        features=features,
    )


async def stop_process(process: asyncio.subprocess.Process | None) -> None:
    """Stop a live log follower promptly, escalating only if it ignores TERM."""
    if process is None or process.returncode is not None:
        return
    try:
        process.terminate()
    except ProcessLookupError:
        return
    try:
        await asyncio.wait_for(process.wait(), timeout=1.0)
    except asyncio.TimeoutError:
        try:
            process.kill()
        except ProcessLookupError:
            return
        await process.wait()


async def journal_snapshot(source: str, lines: int) -> list[dict[str, Any]]:
    """Run a bounded one-shot journal query and normalize its records."""
    process: asyncio.subprocess.Process | None = None
    try:
        process = await asyncio.create_subprocess_exec(
            *build_journal_command(source, lines=lines, follow=False),
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT,
        )
        stdout, _ = await asyncio.wait_for(process.communicate(), timeout=15.0)
        return [
            parse_journal_line(line.decode("utf-8", errors="replace"), source=source)
            for line in stdout.splitlines()
        ]
    finally:
        await stop_process(process)


async def collect_rosout_snapshot(node: DashboardNode, *, duration_sec: float) -> list[dict[str, Any]]:
    """Collect a short, request-scoped /rosout snapshot with no background reader."""
    loop = asyncio.get_running_loop()
    queue: asyncio.Queue[dict[str, Any]] = asyncio.Queue(maxsize=2048)

    def enqueue(record: dict[str, Any]) -> None:
        if queue.full():
            try:
                queue.get_nowait()
            except asyncio.QueueEmpty:
                pass
        try:
            queue.put_nowait(record)
        except asyncio.QueueFull:
            pass

    def on_log(message: Any) -> None:
        loop.call_soon_threadsafe(enqueue, format_rosout_record(message))

    subscription = await asyncio.to_thread(node.create_rosout_subscription, on_log)
    try:
        await asyncio.sleep(max(0.1, min(3.0, duration_sec)))
    finally:
        await asyncio.to_thread(node.destroy_rosout_subscription, subscription)
    records: list[dict[str, Any]] = []
    while not queue.empty():
        records.append(queue.get_nowait())
    return records


async def send_periodic(socket, payload, period):
    while True:
        await socket.send_json(await payload())
        await asyncio.sleep(period)


async def stream_periodic(request, payload, period, watch_camera):
    socket = web.WebSocketResponse(heartbeat=10.0, max_msg_size=4096)
    await socket.prepare(request)

    async def receive():
        async for message in socket:
            if message.type == WSMsgType.TEXT and message.data in {"visible", "hidden"}:
                watch_camera(message.data == "visible")

    # Older status clients watch frames for the lifetime of their connection.
    watch_camera(request.query.get("visibility") != "1")
    tasks = (asyncio.create_task(receive()), asyncio.create_task(send_periodic(socket, payload, period)))
    try:
        done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for task in done:
            task.result()
    except ConnectionError:
        pass
    finally:
        watch_camera(False)
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        await socket.close()
    return socket


async def stream_latest_pose(request, snapshot, period, watch_pose):
    """Grant one frame at a time, including through TCP and nginx buffers."""
    socket = web.WebSocketResponse(heartbeat=10.0, timeout=1.0, max_msg_size=64)
    await socket.prepare(request)
    clock = asyncio.get_running_loop().time
    sequence = 0
    try:
        watch_pose(True)
        while not socket.closed:
            sequence += 1
            payload = await snapshot()
            payload["sequence"] = sequence
            payload["interval_ms"] = period * 1000
            deadline = clock() + period
            await asyncio.wait_for(socket.send_json(payload), timeout=1.0)
            message = await socket.receive(timeout=5.0)
            if message.type != WSMsgType.TEXT or message.data != str(sequence):
                break
            await asyncio.sleep(max(0.0, deadline - clock()))
    except (ConnectionError, asyncio.TimeoutError):
        pass
    finally:
        watch_pose(False)
        await socket.close()
    return socket


def encode_map_png(image) -> bytes:
    encoding = str(image.encoding)
    if encoding == "mono8":
        if image.width > image.step:
            raise ValueError("Invalid mono8 row stride")
        rows = np.frombuffer(image.data, dtype=np.uint8).reshape(image.height, image.step)
        frame = rows[:, :image.width]
    elif encoding in {"bgr8", "rgb8"}:
        row_bytes = image.width * 3
        if row_bytes > image.step:
            raise ValueError(f"Invalid {encoding} row stride")
        rows = np.frombuffer(image.data, dtype=np.uint8).reshape(image.height, image.step)
        frame = rows[:, :row_bytes].reshape(image.height, image.width, 3)
        if encoding == "rgb8":
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    else:
        raise ValueError(f"Unsupported ArUco map image encoding: {encoding}")
    ok, encoded = cv2.imencode(".png", frame)
    if not ok:
        raise ValueError("Unable to encode ArUco map")
    return encoded.tobytes()


def create_app(
    node: DashboardNode,
    config: dict[str, Any],
    map_info: dict[str, Any],
    *,
    config_path: Path | None = None,
    maps_dir: Path | None = None,
    cpu_metrics: CpuMetrics | None = None,
    wifi_reader: WifiStatusReader | None = None,
    log_directory: Path = LOG_DIRECTORY,
    image_version: str | None = None,
) -> web.Application:
    """Create the dashboard API. Supply config_path and maps_dir to watch the files."""
    app = web.Application()
    app["node"] = node
    app["cpu_metrics"] = cpu_metrics or CpuMetrics()
    app["wifi_reader"] = wifi_reader or WifiStatusReader()
    web_config = config.get("clover_web", {}) or {}
    status_period = 1.0 / max(0.1, min(10.0, float(web_config.get("status_rate_hz", 2.0))))
    telemetry_period = 1.0 / max(1.0, min(20.0, float(web_config.get("telemetry_rate_hz", 20.0))))

    async def health(_request: web.Request) -> web.Response:
        return web.json_response({"status": "ok"})

    resolved_version = image_version or read_image_version()
    config_lock = threading.Lock()
    features = dashboard_features(config)
    loaded_revision = None
    last_reload_error = None
    map_path = resolve_map_path(config, maps_dir) if maps_dir is not None else None

    def current_configuration():
        nonlocal map_info, features, loaded_revision, last_reload_error, map_path
        with config_lock:
            if config_path is not None and maps_dir is not None:
                try:
                    config_revision = file_revision(config_path)
                    revision = (config_revision, map_path, file_revision(map_path))
                    if revision != loaded_revision:
                        updated_config = read_config(config_path)
                        map_path = resolve_map_path(updated_config, maps_dir)
                        revision = (config_revision, map_path, file_revision(map_path))
                        map_info = load_map_info(updated_config, maps_dir)
                        features = dashboard_features(updated_config)
                        loaded_revision = revision
                    last_reload_error = None
                except (OSError, ValueError, TypeError, yaml.YAMLError) as exc:
                    if str(exc) != last_reload_error:
                        LOG.warning("Unable to reload Clover dashboard configuration: %s", exc)
                        last_reload_error = str(exc)
            return map_info, features, loaded_revision

    def current_map_state():
        info, features, revision = current_configuration()
        enabled = features["aruco_map"] and info.get("enabled", False)
        if not enabled:
            return {
                **info, "enabled": False, "markers": [], "marker_count": 0,
                "marker_sizes_m": [], "image_bounds": None,
            }, {**features, "aruco_map": False}
        getter = getattr(node, "map_markers", None)
        live_markers = getter() if callable(getter) else None
        info = apply_live_markers(info, live_markers)
        marker_revision = str(hash((revision, tuple(live_markers or ()), live_markers is None)))
        return {**info, "marker_revision": marker_revision}, features

    def read_status(**kwargs):
        return getattr(node, "status_snapshot", node.snapshot)(**kwargs)

    def current_map_info() -> dict[str, Any]:
        info, _features = current_map_state()
        return info

    def status_snapshot(include_topics=True):
        snapshot = read_status() if include_topics else read_status(include_topics=False)
        info, features = current_map_state()
        return build_status_payload(
            snapshot,
            wifi=app["wifi_reader"].snapshot(),
            map_info=info,
            cpu=app["cpu_metrics"].snapshot(),
            image_version=resolved_version,
            features=features,
        )

    async def status(_request: web.Request) -> web.Response:
        return web.json_response(await asyncio.to_thread(status_snapshot))

    async def map_json(_request: web.Request) -> web.Response:
        return web.json_response(await asyncio.to_thread(current_map_info))

    async def map_svg(_request: web.Request) -> web.Response:
        return web.Response(text=render_map_svg(await asyncio.to_thread(current_map_info)), content_type="image/svg+xml")

    map_lock = asyncio.Lock()
    cached_image = None
    cached_png = b""

    def current_map_image():
        return node.map_image() if current_map_info()["enabled"] else None

    async def map_image(request: web.Request) -> web.Response:
        nonlocal cached_image, cached_png
        async with map_lock:
            image = await asyncio.to_thread(current_map_image)
            if image is None:
                cached_image, cached_png = None, b""
                raise web.HTTPNotFound(text="No ArUco map image received")
            if image is not cached_image:
                cached_png = await asyncio.to_thread(encode_map_png, image)
                cached_image = image
            stamp = image.header.stamp
            etag = f"{stamp.sec}-{stamp.nanosec}"
            if request.if_none_match and any(tag.value == etag for tag in request.if_none_match):
                return web.Response(status=304, headers={"ETag": f'"{etag}"'})
            return web.Response(
                body=cached_png, content_type="image/png",
                headers={"ETag": f'"{etag}"', "Cache-Control": "no-cache"},
            )

    async def dismiss_alert(request: web.Request) -> web.Response:
        code = request.match_info["code"]
        dismissed = await asyncio.to_thread(node.dismiss_error, code)
        return web.json_response({"dismissed": dismissed})

    async def topic_preview(request: web.Request) -> web.Response:
        name = request.query.get("name", "")
        if len(name) > 200:
            raise web.HTTPBadRequest(text="topic name is too long")
        preview = await asyncio.to_thread(node.topic_preview, name)
        if preview is None:
            raise web.HTTPNotFound(text="ROS topic is not currently active")
        return web.json_response(preview)

    async def stream_journal(socket: web.WebSocketResponse, source: str) -> None:
        process: asyncio.subprocess.Process | None = None
        line_task: asyncio.Task[bytes] | None = None
        receive_task: asyncio.Task[Any] | None = None
        try:
            process = await asyncio.create_subprocess_exec(
                *build_journal_command(source, lines=200, follow=True),
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.STDOUT,
            )
            assert process.stdout is not None
            line_task = asyncio.create_task(process.stdout.readline())
            receive_task = asyncio.create_task(socket.receive())
            while not socket.closed:
                done, _pending = await asyncio.wait(
                    (line_task, receive_task), return_when=asyncio.FIRST_COMPLETED
                )
                if receive_task in done:
                    message = receive_task.result()
                    if message.type in (WSMsgType.CLOSE, WSMsgType.CLOSED, WSMsgType.ERROR):
                        break
                    receive_task = asyncio.create_task(socket.receive())
                if line_task in done:
                    chunk = line_task.result()
                    if not chunk:
                        break
                    record = parse_journal_line(chunk.decode("utf-8", errors="replace"), source=source)
                    await socket.send_json(record)
                    line_task = asyncio.create_task(process.stdout.readline())
        except OSError as exc:
            if not socket.closed:
                await socket.send_json(
                    {"source": source, "severity": "ERROR", "name": "journalctl", "message": str(exc)}
                )
        finally:
            pending_tasks = [
                task for task in (line_task, receive_task) if task is not None and not task.done()
            ]
            for task in pending_tasks:
                task.cancel()
            if pending_tasks:
                await asyncio.gather(*pending_tasks, return_exceptions=True)
            await stop_process(process)

    async def stream_rosout(socket: web.WebSocketResponse) -> None:
        loop = asyncio.get_running_loop()
        queue: asyncio.Queue[dict[str, Any]] = asyncio.Queue(maxsize=256)

        def enqueue(record: dict[str, Any]) -> None:
            if queue.full():
                try:
                    queue.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            try:
                queue.put_nowait(record)
            except asyncio.QueueFull:
                pass

        def on_log(message: Any) -> None:
            record = format_rosout_record(message)
            loop.call_soon_threadsafe(enqueue, record)

        subscription = await asyncio.to_thread(node.create_rosout_subscription, on_log)
        receive_task: asyncio.Task[Any] | None = asyncio.create_task(socket.receive())
        record_task: asyncio.Task[dict[str, Any]] | None = asyncio.create_task(queue.get())
        try:
            while not socket.closed:
                done, _pending = await asyncio.wait(
                    (receive_task, record_task), return_when=asyncio.FIRST_COMPLETED
                )
                if receive_task in done:
                    message = receive_task.result()
                    if message.type in (WSMsgType.CLOSE, WSMsgType.CLOSED, WSMsgType.ERROR):
                        break
                    receive_task = asyncio.create_task(socket.receive())
                if record_task in done:
                    await socket.send_json(record_task.result())
                    record_task = asyncio.create_task(queue.get())
        finally:
            pending_tasks = [
                task for task in (receive_task, record_task) if task is not None and not task.done()
            ]
            for task in pending_tasks:
                task.cancel()
            if pending_tasks:
                await asyncio.gather(*pending_tasks, return_exceptions=True)
            await asyncio.to_thread(node.destroy_rosout_subscription, subscription)

    async def logs_ws(request: web.Request) -> web.WebSocketResponse:
        try:
            source = validate_log_source(request.query.get("source", "all"))
        except ValueError as exc:
            raise web.HTTPBadRequest(text=str(exc))
        socket = web.WebSocketResponse(heartbeat=20.0, max_msg_size=4096)
        await socket.prepare(request)
        if source == "rosout":
            await stream_rosout(socket)
        else:
            await stream_journal(socket, source)
        if not socket.closed:
            await socket.close()
        return socket

    async def logs_files(_request: web.Request) -> web.Response:
        def list_files():
            result = []
            for path in reversed(session_files(log_directory)):
                try:
                    result.append({"id": path.name, "size": path.stat().st_size})
                except FileNotFoundError:
                    continue
            return result
        return web.json_response(await asyncio.to_thread(list_files))

    def archived_path(request: web.Request) -> Path:
        name = request.query.get("file")
        path = next((item for item in session_files(log_directory) if item.name == name), None)
        if path is None:
            raise web.HTTPNotFound(text="Log session not found")
        return path

    async def logs_page(request: web.Request) -> web.Response:
        try:
            path = await asyncio.to_thread(archived_path, request)
            before, after = request.query.get("before"), request.query.get("after")
            page = await asyncio.to_thread(
                log_page, path, before=None if before is None else int(before),
                after=None if after is None else int(after), source=request.query.get("source", "all"),
                level=request.query.get("level", "ALL").upper(), query=request.query.get("q", ""),
            )
        except ValueError as exc:
            raise web.HTTPBadRequest(text=str(exc)) from exc
        except FileNotFoundError as exc:
            raise web.HTTPNotFound(text="Log session was rotated") from exc
        return web.json_response(page)

    async def logs_download(request: web.Request) -> web.StreamResponse:
        if "file" in request.query:
            path = await asyncio.to_thread(archived_path, request)
            return web.FileResponse(path, headers={
                "Content-Disposition": f'attachment; filename="{path.name}"',
                "Content-Type": "text/plain; charset=utf-8",
            })
        try:
            source = validate_log_source(request.query.get("source", "all"))
        except ValueError as exc:
            raise web.HTTPBadRequest(text=str(exc))
        try:
            lines = int(request.query.get("lines", "2000"))
        except ValueError:
            raise web.HTTPBadRequest(text="lines must be an integer")
        if not 1 <= lines <= 10_000:
            raise web.HTTPBadRequest(text="lines must be between 1 and 10000")
        try:
            if source == "rosout":
                records = await collect_rosout_snapshot(node, duration_sec=0.75)
                records = records[-lines:]
            else:
                records = await journal_snapshot(source, lines)
        except (OSError, asyncio.TimeoutError) as exc:
            raise web.HTTPServiceUnavailable(text=f"Unable to read journal logs: {exc}")
        return web.Response(
            text=await asyncio.to_thread(render_log_text, records),
            content_type="text/plain",
            charset="utf-8",
            headers={"Content-Disposition": f'attachment; filename="clover-logs-{source}.txt"'},
        )

    async def await_ros_future(future: Any, timeout_sec: float = 6.0) -> Any:
        """Await an rclpy future without blocking aiohttp's event loop."""
        loop = asyncio.get_running_loop()
        result = loop.create_future()

        def completed(ros_future: Any) -> None:
            def finish() -> None:
                if result.done():
                    return
                try:
                    result.set_result(ros_future.result())
                except Exception as exc:  # surfaced as a JSON service error below
                    result.set_exception(exc)

            loop.call_soon_threadsafe(finish)

        future.add_done_callback(completed)
        return await asyncio.wait_for(result, timeout=timeout_sec)

    async def calibration_trigger(_request: web.Request) -> web.Response:
        future = await asyncio.to_thread(node.calibration_trigger_future)
        if future is None:
            return web.json_response({"success": False, "message": "Сервис калибровки недоступен"})
        try:
            response = await await_ros_future(future)
            return web.json_response({"success": bool(response.success), "message": str(response.message)})
        except asyncio.TimeoutError:
            return web.json_response({"success": False, "message": "Истекло время ожидания ответа автокалибровки"})
        except Exception as exc:
            LOG.warning("Calibration trigger service failed: %s", exc)
            return web.json_response({"success": False, "message": "Не удалось вызвать сервис калибровки"})

    async def paused_state() -> bool:
        snapshot = await asyncio.to_thread(read_status, include_topics=False)
        return bool(snapshot.get("calibration", {}).get("paused", False))

    async def calibration_pause(request: web.Request) -> web.Response:
        try:
            body = await request.json()
        except (json.JSONDecodeError, web.HTTPBadRequest):
            raise web.HTTPBadRequest(text="JSON body is required")
        if not isinstance(body, dict) or not isinstance(body.get("paused"), bool):
            raise web.HTTPBadRequest(text="JSON field 'paused' must be a boolean")
        paused = body["paused"]
        future = await asyncio.to_thread(node.calibration_pause_future, paused)
        if future is None:
            return web.json_response(
                {"success": False, "paused": await paused_state(), "message": "Сервис автокалибровки недоступен"}
            )
        try:
            response = await await_ros_future(future)
            return web.json_response(
                {"success": bool(response.success), "paused": paused if response.success else await paused_state(), "message": str(response.message)}
            )
        except asyncio.TimeoutError:
            return web.json_response(
                {"success": False, "paused": await paused_state(), "message": "Истекло время ожидания ответа автокалибровки"}
            )
        except Exception as exc:
            LOG.warning("Calibration pause service failed: %s", exc)
            return web.json_response(
                {"success": False, "paused": await paused_state(), "message": "Не удалось вызвать сервис автокалибровки"}
            )

    async def status_ws(request: web.Request) -> web.WebSocketResponse:
        include_topics = request.query.get("topics") != "0"
        client = object()

        def watch_camera(visible):
            node.set_view_topics(client, frozenset({"camera"}) if visible else frozenset())

        async def payload():
            return await asyncio.to_thread(status_snapshot, include_topics)

        return await stream_periodic(request, payload, status_period, watch_camera)

    async def topics_json(_request: web.Request) -> web.Response:
        snapshot = await asyncio.to_thread(read_status)
        return web.json_response(snapshot.get("topics", []))

    async def telemetry_ws(request: web.Request) -> web.WebSocketResponse:
        clock = asyncio.get_running_loop().time
        refresh_at = 0.0
        raw = request.query.get("raw") == "1"
        attitude_only = raw and request.query.get("view") == "calibration"
        client = object()
        topics = frozenset({"pose", "imu"} if attitude_only else {"pose", "imu", "velocity", "tf"})

        def watch_pose(active):
            node.set_view_topics(client, topics if active else frozenset())

        async def snapshot():
            nonlocal refresh_at
            if config_path is not None and clock() >= refresh_at:
                await asyncio.to_thread(current_configuration)
                refresh_at = clock() + 0.5
            if raw:
                return node.pose_snapshot(aruco_map_enabled=features["aruco_map"],
                                          raw=True, attitude_only=attitude_only)
            return node.pose_snapshot(aruco_map_enabled=features["aruco_map"])

        period = max(telemetry_period, 1 / 12) if raw else telemetry_period
        return await stream_latest_pose(request, snapshot, period, watch_pose)

    app.router.add_get("/api/health", health)
    app.router.add_get("/api/status", status)
    app.router.add_get("/api/aruco_map.json", map_json)
    app.router.add_get("/api/aruco_map.svg", map_svg)
    app.router.add_get("/api/aruco_map.png", map_image)
    app.router.add_post("/api/errors/{code}/dismiss", dismiss_alert)
    app.router.add_post("/api/calibration/trigger", calibration_trigger)
    app.router.add_post("/api/calibration/pause", calibration_pause)
    app.router.add_get("/api/ws/logs", logs_ws)
    app.router.add_get("/api/logs/files", logs_files)
    app.router.add_get("/api/logs/page", logs_page)
    app.router.add_get("/api/logs/download", logs_download)
    app.router.add_get("/api/topic-preview", topic_preview)
    app.router.add_get("/api/topics", topics_json)
    app.router.add_get("/api/ws/status", status_ws)
    app.router.add_get("/api/ws/3d", telemetry_ws)
    return app


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, help="Clover bringup YAML (defaults to installed clover_bringup config)")
    parser.add_argument("--host", help="HTTP bind address (defaults to clover.yaml)")
    parser.add_argument("--port", type=int, help="HTTP port (defaults to clover.yaml)")
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.executors import SingleThreadedExecutor

    from .ros_node import DashboardNode

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")

    try:
        path = args.config or resolve_config_path()
        config, maps_dir = load_config(path)
        map_info = load_map_info(config, maps_dir)
    except (OSError, ValueError, yaml.YAMLError) as exc:
        LOG.exception("Unable to load Clover dashboard configuration: %s", exc)
        return 2

    rclpy.init(args=None)
    features = config.get("features", {})
    web_config = config.get("clover_web", {}) or {}
    node = DashboardNode(
        rangefinder_enabled=bool(features.get("rangefinder", True)),
        camera_enabled=bool(features.get("camera", True)),
        stale_timeout_sec=float(web_config.get("stale_timeout_sec", 3.0)),
        startup_grace_sec=float(web_config.get("startup_grace_sec", 35.0)),
        range_topic=str((config.get("rangefinder") or {}).get("topic", "/rangefinder/range")),
    )
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, name="clover-web-ros", daemon=True)
    spin_thread.start()
    app = create_app(node, config, map_info, config_path=path, maps_dir=maps_dir)
    try:
        host = args.host or str(web_config.get("host", "127.0.0.1"))
        port = args.port or int(web_config.get("port", 8000))
        web.run_app(app, host=host, port=port, print=None, shutdown_timeout=3.0, access_log=None)
    except OSError as exc:
        LOG.error("Unable to bind dashboard API: %s", exc)
        return 1
    finally:
        executor.shutdown(timeout_sec=2.0)
        spin_thread.join(timeout=2.0)
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
