"""aiohttp dashboard API backed by a lightweight ROS 2 telemetry node."""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import math
from pathlib import Path
import threading
from typing import Any

from aiohttp import web
import rclpy
from rclpy.executors import SingleThreadedExecutor
import yaml

from .critical import hardware_alert
from .map_data import load_map_info, render_map_svg
from .ros_node import DashboardNode
from .system_info import CpuMetrics, WifiStatusReader
from .telemetry import (
    BATTERY_TITLE,
    CPU_TITLE,
    battery_is_critical,
    is_finite_number,
    status_payload,
    telemetry_3d_payload,
)


LOG = logging.getLogger("clover_web_backend")


def load_config(path: Path | None = None) -> tuple[dict[str, Any], Path]:
    if path is None:
        import os

        env_path = os.environ.get("CLOVER_CONFIG")
        if env_path:
            path = Path(env_path)
        else:
            from ament_index_python.packages import get_package_share_directory

            path = Path(get_package_share_directory("clover_bringup")) / "config" / "clover.yaml"
    config = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    from ament_index_python.packages import get_package_share_directory

    maps_dir = Path(get_package_share_directory("clover_bringup")) / "maps"
    if path.parent.name == "config" and path.parent.parent.name == "clover_bringup":
        maps_dir = path.parent.parent / "maps"
    return config, maps_dir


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
) -> dict[str, Any]:
    return status_payload(
        snapshot,
        wifi=wifi,
        aruco_map=map_info,
        cpu=cpu,
        critical_errors=critical_alerts(snapshot, cpu),
    )


def create_app(
    node: DashboardNode,
    config: dict[str, Any],
    map_info: dict[str, Any],
    *,
    cpu_metrics: CpuMetrics | None = None,
    wifi_reader: WifiStatusReader | None = None,
) -> web.Application:
    app = web.Application()
    app["node"] = node
    app["config"] = config
    app["map_info"] = map_info
    app["cpu_metrics"] = cpu_metrics or CpuMetrics()
    app["wifi_reader"] = wifi_reader or WifiStatusReader()
    web_config = config.get("clover_web", {}) or {}
    status_period = 1.0 / max(0.1, min(10.0, float(web_config.get("status_rate_hz", 2.0))))
    telemetry_period = 1.0 / max(1.0, min(30.0, float(web_config.get("telemetry_rate_hz", 20.0))))

    async def health(_request: web.Request) -> web.Response:
        return web.json_response({"status": "ok"})

    async def status(_request: web.Request) -> web.Response:
        wifi = await asyncio.to_thread(app["wifi_reader"].snapshot)
        payload = build_status_payload(
            node.snapshot(),
            wifi=wifi,
            map_info=map_info,
            cpu=app["cpu_metrics"].snapshot(),
        )
        return web.json_response(payload)

    async def map_json(_request: web.Request) -> web.Response:
        return web.json_response(map_info)

    async def map_svg(_request: web.Request) -> web.Response:
        return web.Response(text=render_map_svg(map_info), content_type="image/svg+xml")

    async def dismiss_alert(request: web.Request) -> web.Response:
        code = request.match_info["code"]
        dismissed = node.dismiss_error(code)
        return web.json_response({"dismissed": dismissed})

    async def topic_preview(request: web.Request) -> web.Response:
        name = request.query.get("name", "")
        if len(name) > 200:
            raise web.HTTPBadRequest(text="topic name is too long")
        preview = node.topic_preview(name)
        if preview is None:
            raise web.HTTPNotFound(text="ROS topic is not currently active")
        return web.json_response(preview)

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
        future = node.calibration_trigger_future()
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

    async def calibration_pause(request: web.Request) -> web.Response:
        try:
            body = await request.json()
        except (json.JSONDecodeError, web.HTTPBadRequest):
            raise web.HTTPBadRequest(text="JSON body is required")
        if not isinstance(body, dict) or not isinstance(body.get("paused"), bool):
            raise web.HTTPBadRequest(text="JSON field 'paused' must be a boolean")
        paused = body["paused"]
        future = node.calibration_pause_future(paused)
        if future is None:
            return web.json_response(
                {"success": False, "paused": bool(node.snapshot().get("calibration", {}).get("paused", False)), "message": "Сервис автокалибровки недоступен"}
            )
        try:
            response = await await_ros_future(future)
            return web.json_response(
                {"success": bool(response.success), "paused": paused if response.success else bool(node.snapshot().get("calibration", {}).get("paused", False)), "message": str(response.message)}
            )
        except asyncio.TimeoutError:
            return web.json_response(
                {"success": False, "paused": bool(node.snapshot().get("calibration", {}).get("paused", False)), "message": "Истекло время ожидания ответа автокалибровки"}
            )
        except Exception as exc:
            LOG.warning("Calibration pause service failed: %s", exc)
            return web.json_response(
                {"success": False, "paused": bool(node.snapshot().get("calibration", {}).get("paused", False)), "message": "Не удалось вызвать сервис автокалибровки"}
            )

    async def status_ws(request: web.Request) -> web.WebSocketResponse:
        socket = web.WebSocketResponse(heartbeat=10.0, max_msg_size=4096)
        await socket.prepare(request)
        try:
            while not socket.closed:
                wifi = await asyncio.to_thread(app["wifi_reader"].snapshot)
                payload = build_status_payload(
                    node.snapshot(),
                    wifi=wifi,
                    map_info=map_info,
                    cpu=app["cpu_metrics"].snapshot(),
                )
                await socket.send_json(payload)
                await asyncio.sleep(status_period)
        except (ConnectionError, asyncio.CancelledError):
            pass
        return socket

    async def telemetry_ws(request: web.Request) -> web.WebSocketResponse:
        socket = web.WebSocketResponse(heartbeat=10.0, max_msg_size=4096)
        await socket.prepare(request)
        try:
            while not socket.closed:
                await socket.send_json(telemetry_3d_payload(node.snapshot(include_topics=False)))
                await asyncio.sleep(telemetry_period)
        except (ConnectionError, asyncio.CancelledError):
            pass
        return socket

    app.router.add_get("/api/health", health)
    app.router.add_get("/api/status", status)
    app.router.add_get("/api/aruco_map.json", map_json)
    app.router.add_get("/api/aruco_map.svg", map_svg)
    app.router.add_post("/api/errors/{code}/dismiss", dismiss_alert)
    app.router.add_post("/api/calibration/trigger", calibration_trigger)
    app.router.add_post("/api/calibration/pause", calibration_pause)
    app.router.add_get("/api/topic-preview", topic_preview)
    app.router.add_get("/api/ws/status", status_ws)
    app.router.add_get("/api/ws/3d", telemetry_ws)
    return app


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, help="Clover bringup YAML (defaults to installed clover_bringup config)")
    parser.add_argument("--host", help="HTTP bind address (defaults to clover.yaml)")
    parser.add_argument("--port", type=int, help="HTTP port (defaults to clover.yaml)")
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")

    try:
        config, maps_dir = load_config(args.config)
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
    )
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, name="clover-web-ros", daemon=True)
    spin_thread.start()
    app = create_app(node, config, map_info)
    try:
        host = args.host or str(web_config.get("host", "127.0.0.1"))
        port = args.port or int(web_config.get("port", 8000))
        web.run_app(app, host=host, port=port, print=None, shutdown_timeout=3.0)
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
