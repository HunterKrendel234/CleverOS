#!/usr/bin/env python3
"""Cycle through basic Clover LED strip effects."""

from __future__ import annotations

import time

from clover_peripherals.clover_client import CloverClient
import rclpy
from rclpy.executors import ExternalShutdownException


def main() -> None:
    rclpy.init()
    clover = CloverClient("example_led_demo")
    try:
        for effect, rgb, duration in (
            ("fill", (0, 180, 255), 2.0),
            ("blink", (255, 160, 0), 2.0),
            ("rainbow", (0, 0, 0), 3.0),
            ("fill", (0, 0, 0), 0.0),
        ):
            result = clover.set_effect(effect, *rgb)
            if not result.success:
                raise RuntimeError(result.message)
            time.sleep(duration)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        clover.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
