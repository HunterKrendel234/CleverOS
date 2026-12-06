#!/usr/bin/env python3
"""Cycle through basic Clover LED strip effects."""

from __future__ import annotations

import time

from clover_peripherals.clover_client import CloverClient
import rclpy


def main() -> None:
    rclpy.init()
    clover = CloverClient("example_led_demo")
    try:
        clover.set_effect("fill", 0, 180, 255)
        time.sleep(2.0)
        clover.set_effect("blink", 255, 160, 0)
        time.sleep(2.0)
        clover.set_effect("rainbow")
        time.sleep(3.0)
        clover.set_effect("fill", 0, 0, 0)
    finally:
        clover.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
