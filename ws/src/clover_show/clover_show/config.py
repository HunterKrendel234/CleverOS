"""Small ConfigObj-compatible reader/writer for the drone's client.ini."""

from __future__ import annotations

import copy
import math
import os
import random
import re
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


_SECTION = re.compile(r"^(\[\[?)([^\[\]]+)(\]\]?)(?:\s*[#;].*)?$")
_ITEM = re.compile(r'''\s*(?:"([^"]*)"|'([^']*)'|([^,'"#;]*))\s*(,|$)''')


def _parse_value(value: str, sample: Any) -> Any:
    if isinstance(sample, list):
        values = []
        rest = value.removeprefix("[").removesuffix("]")
        while rest.strip():
            match = _ITEM.match(rest)
            if not match:
                raise ValueError(f"Invalid list: {value}")
            item = next(group for group in match.groups()[:3] if group is not None)
            values.append(item)
            rest = rest[match.end():]
        return _coerce(values, sample)
    return _parse_scalar(value, sample)


def _parse_scalar(value: str, sample: Any) -> Any:
    value = value.strip()
    if value.startswith(('"', "'")):
        if len(value) < 2 or value[-1] != value[0]:
            raise ValueError("Unterminated quoted value")
        value = value[1:-1]
    if isinstance(sample, bool):
        if value.lower() not in ("true", "false", "yes", "no", "1", "0", "on", "off"):
            raise ValueError(f"Invalid boolean value: {value}")
        return value.lower() in ("true", "yes", "1", "on")
    if isinstance(sample, int) and not isinstance(sample, bool):
        return int(value)
    if isinstance(sample, float):
        converted = float(value)
        if not math.isfinite(converted):
            raise ValueError(f"Value must be finite: {value}")
        return converted
    return value


def _coerce(value: Any, sample: Any) -> Any:
    if isinstance(sample, list):
        if isinstance(value, str):
            return _parse_value(value, sample)
        if not isinstance(value, (list, tuple)) or len(value) != len(sample):
            raise ValueError(f"Expected {len(sample)} values")
        return [_parse_scalar(str(item), sample[0]) for item in value]
    if isinstance(sample, str) and isinstance(value, str):
        return value
    return _parse_scalar(str(value), sample)


def _strip_comment(line: str) -> str:
    quote = None
    for index, char in enumerate(line):
        if char == quote:
            quote = None
        elif quote is None and char in "\"'":
            quote = char
        elif quote is None and char in "#;":
            return line[:index].rstrip()
    return line


def _parse_ini(contents: str, defaults: dict) -> dict:
    data = copy.deepcopy(defaults)
    section = ""
    target = data.setdefault("", {})
    for line_number, raw_line in enumerate(contents.splitlines(), 1):
        line = _strip_comment(raw_line.strip())
        if not line:
            continue
        try:
            section_match = _SECTION.fullmatch(line)
            if section_match:
                opening, name, closing = section_match.groups()
                if len(opening) != len(closing) or (len(opening) == 2 and not section):
                    raise ValueError("Invalid section nesting")
                if len(opening) == 1:
                    section = name.strip().upper()
                    target = data.setdefault(section, {})
                else:
                    target = data[section].setdefault(name.strip().upper(), {})
                continue
            key, separator, value = line.partition("=")
            if not separator or not key.strip():
                raise ValueError("Expected key = value")
            key = key.strip()
            sample = target.get(key)
            if isinstance(sample, dict):
                raise ValueError(f"{key} is a section")
            target[key] = _parse_value(value.strip(), sample) if sample is not None else value.strip()
        except (ValueError, AttributeError, TypeError) as exc:
            raise ValueError(f"Invalid client.ini line {line_number}: {exc}") from exc
    return data


def _validate(data: dict) -> None:
    for name in ("SERVER", "BROADCAST", "NTP"):
        if not 1 <= data[name]["port"] <= 65535:
            raise ValueError(f"[{name}] port must be between 1 and 65535")
    for section, key in (
        ("SERVER", "buffer_size"), ("FLIGHT", "takeoff_height"), ("ANIMATION", "frame_delay"),
    ):
        if data[section][key] <= 0:
            raise ValueError(f"[{section}] {key} must be positive")
    for section, keys in (
        ("TELEMETRY", ("frequency",)),
        ("FLIGHT", ("arming_time", "takeoff_time", "reach_first_point_time", "land_delay", "land_timeout")),
        ("FAILSAFE", ("vision_pose_delay_after_arm", "vision_pose_timeout", "position_delta_max", "disarm_timeout")),
        ("EMERGENCY LAND", ("decrease_thrust_after",)),
    ):
        for key in keys:
            if data[section][key] < 0:
                raise ValueError(f"[{section}] {key} must be nonnegative")
    if not 0 <= data["EMERGENCY LAND"]["thrust"] <= 1:
        raise ValueError("[EMERGENCY LAND] thrust must be between 0 and 1")
    frame = data["FLIGHT"]["frame_id"]
    if not frame or frame.startswith("/") or any(char.isspace() for char in frame):
        raise ValueError("[FLIGHT] frame_id must be a valid TF frame name")
    if frame == "floor" and data["FLOOR FRAME"]["parent"] == "floor":
        raise ValueError("[FLOOR FRAME] floor cannot be its own parent")
    gps = data["GPS FRAME"]
    if not (-90 <= float(gps["lat"]) <= 90 and -180 <= float(gps["lon"]) <= 180):
        raise ValueError("[GPS FRAME] latitude or longitude is out of range")
    if gps["amsl"] != "current" and not math.isfinite(float(gps["amsl"])):
        raise ValueError("[GPS FRAME] amsl must be finite or current")


def config_spec() -> dict:
    """Return the ConfigObj validator expressions expected by the laptop editor."""
    def validators(values: dict) -> dict:
        result = {}
        for name, value in values.items():
            if isinstance(value, dict):
                result[name] = validators(value)
            elif isinstance(value, list):
                result[name] = f"float_list(default=list({', '.join(map(str, value))}), min=3, max=3)"
            else:
                kind = {bool: "boolean", int: "integer", float: "float", str: "string"}[type(value)]
                result[name] = f"{kind}(default={value!r})"
        return result

    return validators({**DEFAULTS[""], **{name: section for name, section in DEFAULTS.items() if name}})


def _wire_values(values: dict, *, unwrap: bool = False) -> dict:
    result = {}
    for name, item in values.items():
        if name in {"initial_comment", "final_comment"}:
            continue
        if isinstance(item, dict):
            if unwrap and "__value__" in item:
                if not item.get("unchanged"):
                    result[name] = item["__value__"]
            else:
                result[name] = _wire_values(item, unwrap=unwrap)
        else:
            result[name] = item if unwrap else {"__value__": copy.deepcopy(item)}
    return result


def atomic_write(path: Path, contents: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=path.name + ".", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(contents)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


class ShowConfig:
    def __init__(self, path: str | Path):
        self.path = Path(path)
        self.load()

    def load(self) -> None:
        if self.path.is_file():
            self.data = self.parse(self.path.read_bytes())
        else:
            self.data = copy.deepcopy(DEFAULTS)

    @staticmethod
    def parse(contents: bytes) -> dict:
        data = _parse_ini(contents.decode("utf-8-sig"), DEFAULTS)
        _validate(data)
        return data

    def save(self) -> None:
        lines: list[str] = []
        for section, values in self.data.items():
            if section:
                lines.append(f"[{section}]")
            lines.extend(f"{key} = {_serialize(value)}" for key, value in values.items()
                         if not isinstance(value, dict))
            for key, value in values.items():
                if isinstance(value, dict):
                    lines.append(f"[[{key}]]")
                    lines.extend(f"{name} = {_serialize(item)}" for name, item in value.items())
            lines.append("")
        atomic_write(self.path, "\n".join(lines).encode("utf-8"))

    def full_dict(self) -> dict[str, Any]:
        values = {**self.data[""], **{name: section for name, section in self.data.items() if name}}
        return {**_wire_values(values), "initial_comment": [], "final_comment": []}

    def merge(self, incoming: dict[str, Any], replace: bool = False, *, write: bool = False) -> None:
        data = copy.deepcopy(DEFAULTS if replace else self.data)
        for section, values in _wire_values(incoming, unwrap=True).items():
            if not isinstance(values, dict):
                section, values = "", {section: values}
            target = data.setdefault(section.upper(), {})
            for key, value in values.items():
                if isinstance(value, dict):
                    nested = target.setdefault(key.upper(), {})
                    for name, item in value.items():
                        nested[name] = _coerce(item, nested.get(name, ""))
                else:
                    target[key] = _coerce(value, target.get(key, ""))
        _validate(data)
        previous, self.data = self.data, data
        if write:
            try:
                self.save()
            except (OSError, ValueError):
                self.data = previous
                raise

    def get(self, section: str, key: str, fallback: Any = None) -> Any:
        return self.data.get(section.upper(), {}).get(key, fallback)

    def set(self, section: str, key: str, value: Any, write: bool = False) -> None:
        self.merge({section: {key: value}}, write=write)

    def __getattr__(self, name: str) -> Any:
        if name.startswith("_"):
            raise AttributeError(name)
        for section, values in self.data.items():
            prefix = section.lower().replace(" ", "_") + "_" if section else ""
            if not name.startswith(prefix):
                continue
            field = name[len(prefix):]
            if field in values:
                return values[field]
            if field.startswith("output_") and "OUTPUT" in values:
                return values["OUTPUT"][field.removeprefix("output_")]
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
    if isinstance(value, str) and any(char in value for char in "\r\n"):
        raise ValueError("INI value must fit on one line")
    if isinstance(value, str) and (value != value.strip() or any(char in value for char in "#;,'\"")):
        for quote in ('"', "'"):
            if quote not in value:
                return quote + value + quote
        raise ValueError("INI value contains both kinds of quote")
    return str(value)
