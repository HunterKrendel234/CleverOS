"""Pure watchdog calculations shared by the ROS node and hardware-free tests."""

from __future__ import annotations

import math
from dataclasses import dataclass


def distance3d(first: tuple[float, float, float] | None,
               second: tuple[float, float, float] | None) -> float:
    if first is None or second is None:
        return math.nan
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(first, second)))


@dataclass(frozen=True)
class WatchdogDecision:
    action: str | None
    visual_age: float
    position_delta: float


def evaluate_watchdog(*, enabled: bool, mode: str, armed: bool, arm_age: float,
                      visual_age: float, visual_timeout: float,
                      position_delta: float, position_delta_max: float,
                      action: str) -> WatchdogDecision:
    """Apply Clover's post-arm delay and zero-disables-check thresholds."""
    selected = None
    if enabled and mode == "OFFBOARD" and armed and arm_age > 0:
        visual_failed = visual_timeout != 0.0 and visual_age > visual_timeout
        position_failed = position_delta_max != 0.0 and position_delta > position_delta_max
        if visual_failed or position_failed:
            selected = action if action in ("land", "emergency_land", "disarm") else "land"
    return WatchdogDecision(selected, visual_age, position_delta)
