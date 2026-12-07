#!/usr/bin/env python3
"""Take off to 1 m, fly 1 m forward in body frame, and land."""

from __future__ import annotations

import time

from clover_peripherals.clover_client import CloverClient
import rclpy
from rclpy.executors import ExternalShutdownException


def main() -> None:
    rclpy.init()
    clover = CloverClient("example_flight")
    try:
        print("Taking off to 1.0 m...")
        clover.navigate_wait(x=0.0, y=0.0, z=1.0, frame_id="body", auto_arm=True)
        time.sleep(2.0)
        print("Flying forward 1.0 m...")
        clover.navigate_wait(x=1.0, y=0.0, z=0.0, frame_id="body")
        time.sleep(2.0)
        print("Landing...")
        clover.land_wait()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        clover.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
