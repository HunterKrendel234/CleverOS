#!/usr/bin/env python3
"""Generate an ArUco marker grid map file compatible with CopterExpress Clover v0.25."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="genmap.py",
        description="Generate a Clover ArUco marker map (id length x y z rot_z rot_y rot_x).",
    )
    parser.add_argument("length", type=float, help="marker side length in meters")
    parser.add_argument("x", type=int, help="number of markers along the X axis")
    parser.add_argument("y", type=int, help="number of markers along the Y axis")
    parser.add_argument("dist_x", type=float, help="distance between marker centers along X (meters)")
    parser.add_argument("dist_y", type=float, help="distance between marker centers along Y (meters)")
    parser.add_argument("first", type=int, nargs="?", default=0, help="first marker ID (default: 0)")
    parser.add_argument("--x0", type=float, default=0.0, help="X origin offset in meters (default: 0)")
    parser.add_argument("--y0", type=float, default=0.0, help="Y origin offset in meters (default: 0)")
    order = parser.add_mutually_exclusive_group()
    order.add_argument(
        "--top-left",
        action="store_true",
        help="start numbering from the top-left corner (default, matches Clover v0.25)",
    )
    order.add_argument(
        "--bottom-left",
        action="store_true",
        help="start numbering from the bottom-left corner (ascending Y)",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        default=None,
        help="output map file path (defaults to stdout)",
    )
    return parser


def generate_map_lines(
    length: float,
    count_x: int,
    count_y: int,
    dist_x: float,
    dist_y: float,
    first: int = 0,
    *,
    bottom_left: bool = False,
    x0: float = 0.0,
    y0: float = 0.0,
) -> list[str]:
    if length <= 0:
        raise ValueError("length must be positive")
    if count_x <= 0 or count_y <= 0:
        raise ValueError("x and y marker counts must be positive")
    if dist_x <= 0 or dist_y <= 0:
        raise ValueError("dist_x and dist_y must be positive")
    if first < 0:
        raise ValueError("first marker ID must be non-negative")

    lines = ["# id\tlength\tx\ty\tz\trot_z\trot_y\trot_x"]
    max_y = (count_y - 1) * dist_y
    marker_id = first

    if bottom_left:
        for iy in range(count_y):
            py = round(y0 + iy * dist_y, 6)
            for ix in range(count_x):
                px = round(x0 + ix * dist_x, 6)
                lines.append(f"{marker_id}\t{length:g}\t{px:g}\t{py:g}\t0\t0\t0\t0")
                marker_id += 1
    else:
        # Upstream Clover v0.25 default: top-left to bottom-right (descending Y).
        for iy in range(count_y):
            py = round(y0 + max_y - iy * dist_y, 6)
            for ix in range(count_x):
                px = round(x0 + ix * dist_x, 6)
                lines.append(f"{marker_id}\t{length:g}\t{px:g}\t{py:g}\t0\t0\t0\t0")
                marker_id += 1
    return lines


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        lines = generate_map_lines(
            args.length,
            args.x,
            args.y,
            args.dist_x,
            args.dist_y,
            args.first,
            bottom_left=args.bottom_left,
            x0=args.x0,
            y0=args.y0,
        )
    except ValueError as exc:
        parser.error(str(exc))

    output_text = "\n".join(lines) + "\n"
    if args.output is not None:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(output_text, encoding="utf-8")
    else:
        sys.stdout.write(output_text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
