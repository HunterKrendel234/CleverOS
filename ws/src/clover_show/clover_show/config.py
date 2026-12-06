"""Small ConfigObj-compatible reader/writer for the drone's client.ini."""

from __future__ import annotations

import json
import math
import os
import random
import socket
import tempfile
from pathlib import Path
from typing import Any


DEFAULTS: dict[str, dict[str, Any]] = {
    "": {"config_name": "client", "config_version": 1.0, "id": "/hostname", "clover_dir": "auto"},
    "SERVER": {"port": 25000, "host": "192.168.1.101", "buffer_size": 1024},
    "BROADCAST": {"use": True, "port": 8181},
    "TELEMETRY": {"transmit": True, "frequency": 1.0, "log_resources": False},
    "FLIGHT": {"frame_id": "map", "arming_time": 0.5, "takeoff_height": 1.0,
               "takeoff_time": 5.0, "reach_first_point_time": 5.0, "land_delay": 1.0,
               "land_timeout": 10.0},
    "FLOOR FRAME": {"parent": "map", "translation": [0.0, 0.0, 0.0], "rotation": [0.0, 0.0, 0.0]},
    "GPS FRAME": {"lat": "0", "lon": "0", "yaw": 0.0, "amsl": "current"},
    "ANIMATION": {"start_action": "auto", "takeoff_level": 0.5, "ground_level": "current",
                  "check_ground": True, "frame_delay": 0.1, "yaw": "nan", "ratio": [1.0, 1.0, 1.0],
                  "private_offset": [0.0, 0.0, 0.0], "common_offset": [0.0, 0.0, 0.0],
                  "OUTPUT": {"static_begin": True, "takeoff": True, "route": True,
                             "land": True, "static_end": True}},
    "LED": {"use": True, "takeoff_indication": True, "land_indication": True},
    "FAILSAFE": {"enabled": False, "log_state": False, "action": "emergency_land",
                 "vision_pose_delay_after_arm": 3.0, "vision_pose_timeout": 0.0,
                 "position_delta_max": 3.0, "disarm_timeout": 10.0},
    "EMERGENCY LAND": {"thrust": 0.45, "decrease_thrust_after": 3.0},
    "SYSTEM": {"change_hostname": False, "restart_after_rename": False},
    "NTP": {"use": False, "host": "ntp1.stratum2.ru", "port": 123},
}


def _parse_scalar(value: str, sample: Any) -> Any:
    value = value.strip()
    if isinstance(sample, bool):
        if value.lower() not in ("true", "false", "yes", "no", "1", "0", "on", "off"):
            raise ValueError(f"Invalid boolean value: {value}")
        return value.lower() in ("true", "yes", "1", "on")
    if isinstance(sample, list):
        return [_parse_scalar(item, sample[0] if sample else 0.0) for item in value.strip("[]").split(",") if item.strip()]
    if isinstance(sample, int) and not isinstance(sample, bool):
        return int(value)
    if isinstance(sample, float):
        return float("nan") if value.lower() == "nan" else float(value)
    return value


def _flatten(raw: dict[str, dict[str, Any]]) -> dict[str, Any]:
    flattened: dict[str, Any] = {}
    for section, fields in raw.items():
        for key, value in fields.items():
            if isinstance(value, dict):
                for inner_key, inner_value in value.items():
                    if isinstance(inner_value, dict):
                        for nested_key, nested_value in inner_value.items():
                            flattened[
                                f"{section.lower().replace(' ', '_')}_{inner_key.lower()}_{nested_key.lower()}"
                            ] = nested_value
                    else:
                        flattened[
                            f"{section.lower().replace(' ', '_')}_{key.lower()}_{inner_key.lower()}"
                        ] = inner_value
            else:
                prefix = section.lower().replace(" ", "_")
                flattened[f"{prefix}_{key.lower()}" if section else key.lower()] = value
    return flattened


class ShowConfig:
    def __init__(self, path: str | Path):
        self.path = Path(path)
        self.data: dict[str, dict[str, Any]] = json.loads(json.dumps(DEFAULTS))
        self.load()

    def load(self) -> None:
        self.data = json.loads(json.dumps(DEFAULTS))
        if not self.path.is_file():
            return
        section = ""
        subsection: str | None = None
        for line_number, raw_line in enumerate(self.path.read_text(encoding="utf-8").splitlines(), 1):
            line = raw_line.strip()
            if not line or line.startswith(("#", ";")):
                continue
            if line.startswith("[") and line.endswith("]"):
                depth = len(line) - len(line.lstrip("["))
                name = line.strip("[] ").strip().upper()
                if depth >= 2:
                    subsection = name
                    self.data.setdefault(section, {}).setdefault(subsection, {})
                else:
                    section = name
                    subsection = None
                continue
            key, separator, value = line.partition("=")
            if not separator:
                raise ValueError(f"Invalid client.ini line {line_number}")
            key = key.strip()
            target = self.data.setdefault(section, {})
            if subsection:
                target = target.setdefault(subsection, {})
            default_section = DEFAULTS.get(section, {})
            default_values = default_section.get(subsection, {}) if subsection else default_section
            sample: Any = target.get(key, default_values.get(key, ""))
            target[key] = _parse_scalar(value.split("#", 1)[0].strip(), sample)

    def save(self) -> None:
        lines: list[str] = []
        for section, values in self.data.items():
            if section:
                lines.append(f"[{section}]")
            for key, value in values.items():
                if isinstance(value, dict):
                    lines.append(f"[[{key}]]")
                    lines.extend(f"{name} = {_serialize(item)}" for name, item in value.items())
                else:
                    lines.append(f"{key} = {_serialize(value)}")
            lines.append("")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd, temporary = tempfile.mkstemp(prefix="client.ini.", dir=self.path.parent, text=True)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                stream.write("\n".join(lines))
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)

    def full_dict(self) -> dict[str, Any]:
        return json.loads(json.dumps(self.data, allow_nan=True))

    def merge(self, incoming: dict[str, Any], replace: bool = False) -> None:
        if replace:
            self.data = json.loads(json.dumps(DEFAULTS))
        for section, values in incoming.items():
            if not isinstance(values, dict):
                continue
            target = self.data.setdefault(str(section).upper(), {})
            for key, value in values.items():
                key = str(key)
                expected = target.get(key, DEFAULTS.get(str(section).upper(), {}).get(key))
                if expected is not None and not isinstance(value, type(expected)):
                    try:
                        value = _parse_scalar(str(value), expected)
                    except (TypeError, ValueError):
                        continue
                target[key] = value

    def get(self, section: str, key: str, fallback: Any = None) -> Any:
        return self.data.get(section.upper(), {}).get(key, fallback)

    def set(self, section: str, key: str, value: Any, write: bool = False) -> None:
        self.data.setdefault(section.upper(), {})[key] = value
        if write:
            self.save()

    def __getattr__(self, name: str) -> Any:
        if name.startswith("_"):
            raise AttributeError(name)
        for key, value in _flatten(self.data).items():
            if key == name:
                return value
        raise AttributeError(name)

    def client_id(self) -> str:
        configured = str(self.get("", "id", "/hostname")).lower()
        if configured == "/hostname":
            return socket.gethostname()
        if configured == "/ip":
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                    probe.connect(("8.8.8.8", 80))
                    return probe.getsockname()[0]
            except OSError:
                return "localhost"
        if configured == "/default":
            generated = "copter" + str(random.randrange(9999)).zfill(4)
            self.set("", "id", generated, write=True)
            return generated
        return configured


def _serialize(value: Any) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, list):
        return ", ".join(_serialize(item) for item in value)
    if isinstance(value, float) and math.isnan(value):
        return "nan"
    return str(value)
