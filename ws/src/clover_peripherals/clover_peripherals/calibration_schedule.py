"""Monotonic countdown logic for automatic PX4 calibration."""

from __future__ import annotations


class CalibrationSchedule:
    """Track startup delay, periodic checks, and a frozen paused countdown."""

    def __init__(self, initial_delay_sec: float, interval_sec: float) -> None:
        if initial_delay_sec < 0 or interval_sec <= 0:
            raise ValueError("initial delay must be nonnegative and interval must be positive")
        self.initial_delay_sec = float(initial_delay_sec)
        self.interval_sec = float(interval_sec)
        self.connected = False
        self.paused = False
        self.startup_pending = False
        self.next_due: float | None = None
        self._paused_remaining: float | None = None

    def connect(self, now: float) -> None:
        self.connected = True
        self.startup_pending = True
        self.next_due = None if self.paused else now + self.initial_delay_sec
        self._paused_remaining = self.initial_delay_sec if self.paused else None

    def disconnect(self) -> None:
        self.connected = False
        self.startup_pending = False
        self.next_due = None
        self._paused_remaining = None

    def due(self, now: float) -> bool:
        if not self.connected or self.paused or self.next_due is None or now < self.next_due:
            return False
        self.startup_pending = False
        self.next_due = now + self.interval_sec
        return True

    def manual_trigger(self, now: float) -> None:
        """Restart the automatic interval after an operator-triggered run."""
        self.startup_pending = False
        self.next_due = None if self.paused or not self.connected else now + self.interval_sec
        self._paused_remaining = self.interval_sec if self.paused and self.connected else None

    def pause(self, now: float) -> None:
        if self.paused:
            return
        if self.connected and self.next_due is not None:
            self._paused_remaining = max(0.0, self.next_due - now)
        else:
            self._paused_remaining = None
        self.paused = True
        self.next_due = None

    def resume(self, now: float) -> None:
        self.paused = False
        self._paused_remaining = None
        if self.connected:
            self.startup_pending = False
            self.next_due = now + self.interval_sec

    def seconds_until_next(self, now: float) -> float | None:
        if not self.connected:
            return None
        if self.paused:
            return self._paused_remaining
        if self.next_due is None:
            return None
        return max(0.0, self.next_due - now)


def calibration_state(
    *, connected: bool, armed: bool, paused: bool, calibrating: bool, waiting_boot: bool
) -> str:
    """Map internal flags to the stable public state vocabulary."""
    if not connected:
        return "waiting_boot" if waiting_boot else "disconnected"
    if armed:
        return "armed"
    if calibrating:
        return "calibrating"
    if paused:
        return "paused"
    return "waiting_boot" if waiting_boot else "idle"
