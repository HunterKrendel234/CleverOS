"""Critical alert detection and lifecycle management."""

from __future__ import annotations

import hashlib
import re
from typing import Iterable


CRITICAL_STATUS_KEYWORDS = (
    "preflight fail",
    "calibration",
    "mag",
    "compass",
    "accel",
    "gyro",
    "ekf",
    "arming denied",
    "sensor",
)
PREFLIGHT_TITLE = "Полёт невозможен: сбита калибровка или ошибка датчиков"


def is_critical_statustext(severity: int, text: str) -> bool:
    """Return true for MAVLink ERROR-or-higher and known preflight failures."""
    normalized = text.casefold()
    return int(severity) <= 3 or (int(severity) <= 4 and any(
        word in normalized for word in CRITICAL_STATUS_KEYWORDS
    )) or normalized.startswith(("preflight fail", "arming denied"))


def _status_code(text: str) -> str:
    digest = hashlib.sha1(text.casefold().encode("utf-8")).hexdigest()[:10]
    slug = re.sub(r"[^a-z0-9]+", "_", text.casefold()).strip("_")[:24]
    return f"px4_{slug or 'status'}_{digest}"


class CriticalErrorStore:
    """Tracks auto-resolved hardware alerts and dismissible PX4 messages."""

    def __init__(self) -> None:
        self._transient: dict[str, dict[str, object]] = {}

    def add_statustext(self, severity: int, text: str) -> str | None:
        clean_text = " ".join(text.split())
        if not clean_text or not is_critical_statustext(severity, clean_text):
            return None
        code = _status_code(clean_text)
        self._transient[code] = {
            "code": code,
            "title": PREFLIGHT_TITLE,
            "detail": clean_text[:500],
            "severity": "critical",
            "dismissible": True,
        }
        return code

    def dismiss(self, code: str) -> bool:
        return self._transient.pop(code, None) is not None

    def snapshot(
        self, persistent: Iterable[dict[str, object]] = ()
    ) -> list[dict[str, object]]:
        alerts = [dict(alert) for alert in persistent]
        alerts.extend(dict(alert) for alert in self._transient.values())
        return alerts


def hardware_alert(
    code: str, title: str, detail: str, *, severity: str = "critical"
) -> dict[str, object]:
    return {
        "code": code,
        "title": title,
        "detail": detail,
        "severity": severity,
        "dismissible": False,
    }


class SensorAlertGate:
    """Keep discovery and short disarmed reconnects out of persistent alerts."""

    def __init__(self, started_at: float, startup_grace_sec: float, confirm_sec: float = 3.0):
        self._until = started_at + startup_grace_sec
        self._confirm_sec = confirm_sec
        self._pending: dict[str, float] = {}
        self._active: dict[str, dict[str, object]] = {}
        self._recovering: dict[str, float] = {}
        self.starting = True

    def update(self, alerts, now: float, *, ready: bool, armed: bool):
        if self.starting:
            self.starting = not (ready or armed or now >= self._until)
            if self.starting:
                return []
        faults = {alert["code"]: alert for alert in alerts}
        for code, alert in faults.items():
            self._recovering.pop(code, None)
            since = self._pending.setdefault(code, now)
            if armed or code in self._active or now - since >= self._confirm_sec:
                self._active[code] = alert
        for code in self._pending.keys() - faults.keys():
            self._pending.pop(code)
        for code in self._active.keys() - faults.keys():
            if now - self._recovering.setdefault(code, now) >= 1.0:
                self._active.pop(code)
                self._recovering.pop(code)
        return list(self._active.values())


def sensor_timeout_alerts(
    *,
    fcu_age: float,
    fcu_received: bool,
    fcu_connected: bool,
    camera_age: float,
    camera_enabled: bool,
    range_age: float,
    range_enabled: bool,
    timeout_sec: float = 3.0,
    range_message_age: float | None = None,
) -> list[dict[str, object]]:
    """Build persistent FCU, camera, and rangefinder alerts from their ages."""
    timeout = max(0.1, float(timeout_sec))
    alerts = []
    if fcu_age > timeout or (fcu_received and not fcu_connected):
        detail = (
            f"Нет сообщений MAVROS более {timeout:g} секунд"
            if fcu_age > timeout
            else "MAVROS сообщает: connected = false"
        )
        alerts.append(hardware_alert("fcu_disconnected", "Нет связи с полётным контроллером", detail))
    if camera_enabled and camera_age > timeout:
        alerts.append(
            hardware_alert(
                "camera_lost",
                "Нет сигнала с камеры",
                f"Нет кадров в /main_camera/image_raw более {timeout:g} секунд",
            )
        )
    if range_enabled and range_age > timeout:
        detail = f"Нет корректных измерений /rangefinder/range более {timeout:g} секунд"
        if range_message_age is not None and range_message_age > timeout:
            detail = f"Нет сообщений /rangefinder/range более {timeout:g} секунд"
        alerts.append(
            hardware_alert(
                "rangefinder_lost",
                "Нет данных с лазерного дальномера",
                detail,
            )
        )
    return alerts
