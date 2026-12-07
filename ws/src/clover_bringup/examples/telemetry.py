#!/usr/bin/env python3
"""Continuously print drone telemetry in the map frame."""

from __future__ import annotations

import time

from clover_peripherals.clover_client import CloverClient
import rclpy
from rclpy.executors import ExternalShutdownException


def main() -> None:
    rclpy.init()
    clover = CloverClient("example_telemetry")
    try:
        while rclpy.ok():
            t = clover.get_telemetry(frame_id="map")
            print(
                f"connected={t.connected} armed={t.armed} mode={t.mode or '-'} "
                f"xyz=({t.x:.2f}, {t.y:.2f}, {t.z:.2f}) V={t.voltage:.2f}"
            )
            time.sleep(0.5)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        clover.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
