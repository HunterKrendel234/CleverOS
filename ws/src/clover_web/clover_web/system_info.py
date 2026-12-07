"""Low-cost Raspberry Pi CPU and NetworkManager status readers."""

from __future__ import annotations

import ipaddress
from pathlib import Path
import subprocess
import threading
import time
from typing import Any


class CpuMetrics:
    def __init__(self) -> None:
        self._previous: tuple[int, int] | None = None
        self._lock = threading.Lock()

    @staticmethod
    def temperature_c(paths: tuple[Path, ...] = (
        Path("/sys/class/thermal/thermal_zone0/temp"),
        Path("/sys/devices/virtual/thermal/thermal_zone0/temp"),
    )) -> float | None:
        for path in paths:
            try:
                raw = float(path.read_text(encoding="ascii").strip())
            except (OSError, ValueError):
                continue
            value = raw / 1000.0 if raw > 200.0 else raw
            if 0.0 <= value <= 150.0:
                return value
        return None

    @staticmethod
    def _cpu_counters(path: Path = Path("/proc/stat")) -> tuple[int, int] | None:
        try:
            fields = path.read_text(encoding="ascii").splitlines()[0].split()
            if fields[0] != "cpu":
                return None
            values = [int(value) for value in fields[1:]]
        except (OSError, ValueError, IndexError):
            return None
        if len(values) < 4:
            return None
        idle = values[3] + (values[4] if len(values) > 4 else 0)
        return sum(values), idle

    def load_percent(self) -> float | None:
        current = self._cpu_counters()
        if current is None:
            return None
        previous, self._previous = self._previous, current
        if previous is None:
            return 0.0
        total_delta = current[0] - previous[0]
        idle_delta = current[1] - previous[1]
        if total_delta <= 0:
            return 0.0
        return max(0.0, min(100.0, 100.0 * (total_delta - idle_delta) / total_delta))

    def snapshot(self) -> dict[str, float | None]:
        temperature = self.temperature_c()
        with self._lock:
            load = self.load_percent()
        return {
            "temperature_c": round(temperature, 1) if temperature is not None else None,
            "load_pct": round(load, 1) if load is not None else None,
        }


def _run(command: list[str], timeout: float = 1.5) -> str:
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=timeout, check=False)
    except (OSError, subprocess.SubprocessError):
        return ""
    return result.stdout.strip() if result.returncode == 0 else ""


def _active_connections(text: str) -> list[tuple[str, str, str]]:
    rows = []
    for line in text.splitlines():
        fields = line.split(":", 2)
        if len(fields) == 3:
            rows.append((fields[0], fields[1], fields[2]))
    return rows


def _client_ips(interface: str) -> list[str]:
    addresses: set[str] = set()
    now = time.time()
    for lease_file in Path("/var/lib/NetworkManager").glob("dnsmasq-*.leases"):
        try:
            content = lease_file.read_text(encoding="utf-8", errors="replace")
        except OSError:
            continue
        for line in content.splitlines():
            fields = line.split()
            if len(fields) < 3:
                continue
            try:
                expires = int(fields[0])
                address = ipaddress.ip_address(fields[2])
            except ValueError:
                continue
            if (expires == 0 or expires > now) and isinstance(address, ipaddress.IPv4Address) and address.is_private and not address.is_loopback:
                addresses.add(str(address))
    neighbors = _run(["ip", "-o", "neigh", "show", "dev", interface])
    for line in neighbors.splitlines():
        fields = line.split()
        if fields and any(state in fields for state in ("REACHABLE", "DELAY", "PROBE")):
            try:
                address = ipaddress.ip_address(fields[0])
            except ValueError:
                continue
            if isinstance(address, ipaddress.IPv4Address) and address.is_private and str(address) != "192.168.11.1":
                addresses.add(str(address))
    return sorted(addresses)


class WifiStatusReader:
    """Poll NetworkManager only once per cache interval for the 2 Hz UI."""

    def __init__(self, cache_seconds: float = 15.0) -> None:
        self._cache_seconds = cache_seconds
        self._cached_at = 0.0
        self._cached: dict[str, Any] = {"mode": "unknown", "clients": [], "ssid": None}
        self._lock = threading.Lock()

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return self._snapshot_locked()

    def _snapshot_locked(self) -> dict[str, Any]:
        now = time.monotonic()
        if now - self._cached_at < self._cache_seconds:
            return dict(self._cached)
        connections = _active_connections(
            _run(["nmcli", "-t", "--escape", "no", "-f", "NAME,TYPE,DEVICE", "connection", "show", "--active"])
        )
        wifi = next((row for row in connections if row[1] in {"802-11-wireless", "wifi"}), None)
        if wifi is None:
            self._cached = {"mode": "unknown", "clients": [], "ssid": None}
        else:
            name, _kind, interface = wifi
            if name == "clover-hotspot":
                self._cached = {
                    "mode": "ap",
                    "clients": _client_ips(interface),
                    "ssid": name,
                }
            else:
                mode = _run(["nmcli", "-g", "802-11-wireless.mode", "connection", "show", name])
                if mode == "ap":
                    self._cached = {
                        "mode": "ap",
                        "clients": _client_ips(interface),
                        "ssid": name,
                    }
                else:
                    ssid = _run(["nmcli", "-g", "802-11-wireless.ssid", "connection", "show", name])
                    self._cached = {"mode": "client", "clients": [], "ssid": ssid or name}
        self._cached_at = now
        return dict(self._cached)


def read_image_version(
    paths: tuple[Path, ...] = (
        Path("/etc/clover-version"),
        Path("/usr/share/clover/version"),
    ),
    default: str = "v1.0.0",
) -> str:
    """Return the built image release tag written during image configuration."""
    for path in paths:
        try:
            text = path.read_text(encoding="utf-8").strip()
        except OSError:
            continue
        if text:
            return text.splitlines()[0].strip()
    return default
