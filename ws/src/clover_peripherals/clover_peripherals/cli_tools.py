"""Interactive terminal CLI commands for Clover LED, telemetry, and landing."""

from __future__ import annotations

import argparse
import sys

import rclpy

from .clover_client import CloverClient


def led_main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="clover-led",
        description="Control the Clover WS281x LED strip via /led/set_effect.",
    )
    parser.add_argument(
        "effect",
        choices=["fill", "blink", "blink_fast", "fade", "wipe", "flash", "rainbow", "rainbow_fill", "off"],
        help="LED effect name",
    )
    parser.add_argument("r", type=int, nargs="?", default=0, help="red channel 0..255")
    parser.add_argument("g", type=int, nargs="?", default=0, help="green channel 0..255")
    parser.add_argument("b", type=int, nargs="?", default=0, help="blue channel 0..255")
    args = parser.parse_args(argv)

    effect = "fill" if args.effect == "off" else args.effect
    r, g, b = (0, 0, 0) if args.effect == "off" else (args.r, args.g, args.b)

    rclpy.init(args=[])
    client = CloverClient("clover_led_cli")
    try:
        res = client.set_effect(effect=effect, r=r, g=g, b=b)
        if not res.success:
            print(res.message or "LED effect rejected", file=sys.stderr)
            return 1
        print(res.message or f"LED effect '{args.effect}' applied")
        return 0
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    finally:
        client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def telemetry_main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="clover-telemetry",
        description="Print current drone telemetry from /get_telemetry.",
    )
    parser.add_argument("--frame", default="map", help="coordinate frame (default: map)")
    args = parser.parse_args(argv)

    rclpy.init(args=[])
    client = CloverClient("clover_telemetry_cli")
    try:
        t = client.get_telemetry(frame_id=args.frame)
        print(
            f"frame={t.frame_id or args.frame} connected={t.connected} armed={t.armed} mode={t.mode or '-'}\n"
            f"pos=({t.x:.3f}, {t.y:.3f}, {t.z:.3f}) vel=({t.vx:.3f}, {t.vy:.3f}, {t.vz:.3f})\n"
            f"rpy=({t.roll:.3f}, {t.pitch:.3f}, {t.yaw:.3f}) voltage={t.voltage:.2f}V (cell {t.cell_voltage:.2f}V)"
        )
        return 0
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    finally:
        client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def land_main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="clover-land", description="Send /land command to Clover.")
    parser.parse_args(argv)

    rclpy.init(args=[])
    client = CloverClient("clover_land_cli")
    try:
        res = client.land()
        print(res.message or ("Landing initiated" if res.success else "Land failed"))
        return 0 if res.success else 1
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    finally:
        client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
