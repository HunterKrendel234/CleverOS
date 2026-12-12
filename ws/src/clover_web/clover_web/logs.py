"""Allowlisted journal and ROS log source helpers."""

from __future__ import annotations

import json
import re
from typing import Any


SYSTEMD_UNITS = {
    "clover": "clover.service",
    "led": "clover-led.service",
    "web": "clover-web.service",
    "backend": "clover-web-backend.service",
    "terminal": "clover-ttyd.service",
    "wifi": "clover-wifi.service",
    "autocalib": "clover-autocalib.service",
    "show": "clover-show.service",
}
ALL_UNITS = tuple(SYSTEMD_UNITS)
LOG_SOURCES = frozenset(("all", "clover", "rosout", "led", "terminal", "autocalib", "wifi", "web", "show", "system"))
SEVERITIES = frozenset(("DEBUG", "INFO", "WARN", "ERROR", "FATAL"))
_TEXT_SEVERITY = re.compile(r"\b(EMERG|ALERT|CRIT(?:ICAL)?|FATAL|ERROR|ERR|WARN(?:ING)?|NOTICE|INFO|DEBUG)\b", re.I)
_WRAPPED_LEVEL = re.compile(r"\[(DEBUG|INFO|NOTICE|WARN(?:ING)?|ERROR|FATAL|CRIT(?:ICAL)?)\](?=\s|$)", re.I)
_UNIT_SOURCE = {unit: name for name, unit in SYSTEMD_UNITS.items()}
_UNIT_SOURCE[SYSTEMD_UNITS["backend"]] = "web"

_PRIORITY_TO_SEVERITY = {
    0: "FATAL",
    1: "FATAL",
    2: "FATAL",
    3: "ERROR",
    4: "WARN",
    5: "INFO",
    6: "INFO",
    7: "DEBUG",
}
_ROS_LEVEL_TO_SEVERITY = {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}


def validate_log_source(source: str | None) -> str:
    """Return a supported source key or raise ValueError."""
    name = (source or "all").strip().lower()
    if name not in LOG_SOURCES:
        raise ValueError(f"unsupported log source: {name or '(empty)'}")
    return name


def build_journal_command(
    source: str,
    *,
    lines: int = 200,
    follow: bool = True,
) -> list[str]:
    """Build a shell-free journalctl argv for a validated source."""
    source = validate_log_source(source)
    if source == "rosout":
        raise ValueError("rosout is provided by a temporary ROS subscription")
    if isinstance(lines, bool) or not isinstance(lines, int) or not 1 <= lines <= 10_000:
        raise ValueError("lines must be between 1 and 10000")

    if source == "system":
        command = ["journalctl", "-k", "-n", str(lines)]
        if follow:
            command.append("-f")
        command.extend(("--no-pager", "-o", "json"))
    else:
        command = ["journalctl"]
        if follow:
            command.append("-f")
        command.extend(("-n", str(lines), "--no-pager", "-o", "json"))
    if source == "all":
        for key in ALL_UNITS:
            command.extend(("-u", SYSTEMD_UNITS[key]))
    elif source != "system":
        command.extend(("-u", SYSTEMD_UNITS[source]))
        if source == "web":
            command.extend(("-u", SYSTEMD_UNITS["backend"]))
    return command


def _severity_from_text(value: str) -> str:
    match = _TEXT_SEVERITY.search(value)
    if not match:
        return "INFO"
    word = match.group(1).upper()
    if word in {"EMERG", "ALERT", "CRIT", "CRITICAL", "FATAL"}:
        return "FATAL"
    if word in {"ERROR", "ERR"}:
        return "ERROR"
    if word in {"WARN", "WARNING"}:
        return "WARN"
    if word in {"DEBUG"}:
        return "DEBUG"
    return "INFO"


def parse_journal_line(line: str, *, source: str) -> dict[str, Any]:
    """Normalize a journalctl JSON or plain text line for the WebSocket/UI."""
    source = validate_log_source(source)
    try:
        entry = json.loads(line)
    except (json.JSONDecodeError, TypeError):
        entry = None
    if isinstance(entry, dict):
        try:
            priority = int(entry.get("PRIORITY", 6))
        except (TypeError, ValueError):
            priority = 6
        unit = str(entry.get("_SYSTEMD_UNIT", ""))
        message = str(entry.get("MESSAGE", ""))
        # ROS launch wraps node output with its own level and process label.
        levels = list(_WRAPPED_LEVEL.finditer(message))
        level = _severity_from_text(levels[-1][1]) if levels else _PRIORITY_TO_SEVERITY.get(priority, "INFO")
        return {
            "source": _UNIT_SOURCE.get(unit, "system") if source == "all" else source,
            "timestamp": str(entry.get("__REALTIME_TIMESTAMP", "")),
            "severity": level,
            "name": str(entry.get("SYSLOG_IDENTIFIER") or entry.get("_SYSTEMD_UNIT") or "journal"),
            "unit": unit,
            "message": _WRAPPED_LEVEL.sub("", message).strip() if levels else message,
            "ros": bool(levels and re.search(r"\[\d+\.\d+\]\s+\[[^\]]+\]:", message)),
        }
    return {
        "source": source,
        "timestamp": "",
        "severity": _severity_from_text(line),
        "name": "journal",
        "unit": "",
        "message": line.rstrip("\r\n"),
    }


def format_rosout_record(message: Any) -> dict[str, Any]:
    """Convert rcl_interfaces/msg/Log to the shared log record shape."""
    try:
        level = int(message.level)
    except (AttributeError, TypeError, ValueError):
        level = 20
    stamp = getattr(message, "stamp", None)
    timestamp = ""
    if stamp is not None:
        timestamp = f"{int(getattr(stamp, 'sec', 0))}.{int(getattr(stamp, 'nanosec', 0)):09d}"
    return {
        "source": "rosout",
        "timestamp": timestamp,
        "severity": _ROS_LEVEL_TO_SEVERITY.get(level, "INFO"),
        "name": str(getattr(message, "name", "rosout")),
        "unit": "",
        "message": str(getattr(message, "msg", "")),
    }


def severity_matches(record: dict[str, Any], selected: str) -> bool:
    """Match a record against the UI severity filter (selected level and above)."""
    selected = str(selected or "ALL").upper()
    if selected == "ALL":
        return True
    if selected not in SEVERITIES:
        raise ValueError(f"unsupported severity: {selected}")
    rank = {"DEBUG": 10, "INFO": 20, "WARN": 30, "ERROR": 40, "FATAL": 50}
    severity = str(record.get("severity", "INFO")).upper()
    if severity not in rank:
        severity = _severity_from_text(severity)
    return rank[severity] >= rank[selected]


def render_log_text(records: list[dict[str, Any]]) -> str:
    """Render normalized records as a portable plain text download."""
    lines = []
    for record in records:
        timestamp = str(record.get("timestamp") or "-")
        severity = str(record.get("severity") or "INFO")
        name = str(record.get("name") or record.get("unit") or record.get("source") or "log")
        message = str(record.get("message", ""))
        lines.append(f"{timestamp} [{severity}] [{name}] {message}")
    return "\n".join(lines) + ("\n" if lines else "")
