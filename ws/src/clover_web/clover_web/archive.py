"""Capture journal entries in bounded session logs and page their stored records."""

from __future__ import annotations

import json
import os
import re
import signal
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path

from .logs import SEVERITIES, SYSTEMD_UNITS, parse_journal_line, validate_log_source


LOG_DIRECTORY = Path("/var/log/clover")
MAX_FILES = 10
MAX_BYTES = 100_000_000
PAGE_BYTES = 2 * 1024 * 1024
_SESSION_NAME = re.compile(r"clover-(?:(\d{12})-)?\d{8}T\d{12}Z\.log")


def session_files(directory: Path) -> list[Path]:
    entries = []
    for path in directory.glob("clover-*.log"):
        match = _SESSION_NAME.fullmatch(path.name)
        if match is None or path.is_symlink() or not path.is_file():
            continue
        try:
            entries.append((int(match[1] or 0), path.stat().st_mtime_ns, path))
        except FileNotFoundError:
            continue
    return [path for _, _, path in sorted(entries)]


class LogWriter:
    def __init__(self, directory: Path, max_files: int = MAX_FILES, max_bytes: int = MAX_BYTES):
        self.directory = directory
        self.max_files = max_files
        self.max_bytes = max_bytes
        self.directory.mkdir(parents=True, exist_ok=True)
        self.saved = [(path, path.stat().st_size) for path in session_files(directory)]
        self.sequence = max((int(_SESSION_NAME.fullmatch(path.name)[1] or 0)
                             for path, _ in self.saved), default=0)
        self.total = sum(size for _, size in self.saved)
        self.stream = None
        self._open_session()

    def _trim(self, incoming: int = 0) -> None:
        while self.saved and (len(self.saved) >= self.max_files or self.total + incoming > self.max_bytes):
            path, size = self.saved.pop(0)
            path.unlink(missing_ok=True)
            self.total -= size

    def _open_session(self) -> None:
        if self.stream is not None:
            path = Path(self.stream.name)
            self.stream.close()
            self.saved.append((path, self.size))
        self._trim()
        # The Pi's wall clock can move backwards between boots before time sync.
        self.sequence += 1
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
        self.stream = (self.directory / f"clover-{self.sequence:012d}-{stamp}.log").open("xb", buffering=0)
        self.size = 0

    def append(self, record: dict) -> None:
        text = str(record["message"]).replace("\r", r"\r").replace("\n", r"\n")[:32_768]
        name = str(record["name"]).replace("\t", " ").replace("\n", " ")
        source = record["source"] + ("/rosout" if record.get("ros") else "")
        line = f"{record['timestamp']}\t{record['severity']}\t{source}\t{name}\t{text}\n".encode("utf-8")
        if len(line) > self.max_bytes:
            return
        if self.size + len(line) > self.max_bytes:
            self._open_session()
        self._trim(len(line))
        self.stream.write(line)
        self.size += len(line)
        self.total += len(line)

    def close(self):
        self.stream.close()


def _older(stream, end: int, floor: int):
    suffix = b""
    while end > floor:
        start = max(floor, end - 65536)
        stream.seek(start)
        data = stream.read(end - start) + suffix
        parts = data.split(b"\n")
        edge = start + len(data)
        for line in reversed(parts[1:]):
            offset = edge - len(line)
            if line:
                yield offset, edge + 1, line
            edge = offset - 1
        suffix = parts[0]
        end = start
    if suffix:
        yield floor, floor + len(suffix) + 1, suffix


def _newer(stream, start: int, end: int):
    stream.seek(start)
    while stream.tell() < end:
        offset = stream.tell()
        line = stream.readline()
        if not line:
            break
        edge = stream.tell()
        yield offset, edge, line.rstrip(b"\n")


def log_page(path: Path, *, before=None, after=None, source="all", level="ALL", query="", limit=100):
    source = validate_log_source(source)
    if level != "ALL" and level not in SEVERITIES:
        raise ValueError("unsupported log level")
    if not 1 <= limit <= 100 or (before is not None and after is not None):
        raise ValueError("invalid log page")
    query = query.casefold()[:200]
    with path.open("rb") as stream:
        size = os.fstat(stream.fileno()).st_size
        cursor = before if before is not None else after if after is not None else size
        if not 0 <= cursor <= size:
            raise ValueError("invalid log cursor")
        if after is None:
            # Include a full line at the lower boundary without reading the entire file.
            floor = max(0, cursor - PAGE_BYTES)
            if floor:
                stream.seek(floor - 1)
                stream.readline()
                floor = min(cursor, stream.tell())
            lines = _older(stream, cursor, floor)
            next_cursor = floor
        else:
            lines = _newer(stream, cursor, min(size, cursor + PAGE_BYTES))
            next_cursor = cursor
        records = []
        for offset, edge, line in lines:
            if after is not None:
                next_cursor = edge
            fields = line.decode("utf-8", errors="replace").split("\t", 4)
            if len(fields) != 5:
                continue
            timestamp, severity, tags, name, message = fields
            if (source != "all" and source not in tags.split("/")) or level not in ("ALL", severity):
                continue
            if query and query not in f"{name} {message}".casefold():
                continue
            records.append(dict(offset=offset, end=edge, timestamp=timestamp, severity=severity,
                                source=tags.split("/")[0], name=name, message=message))
            if len(records) == limit:
                next_cursor = offset if after is None else edge
                break
        if after is None:
            records.reverse()
        return {"rows": records, "cursor": next_cursor, "size": size,
                "more": next_cursor > 0 if after is None else next_cursor < size}


def main() -> int:
    cursor = Path("/run/clover-logs/cursor")
    journal = ["journalctl", "-b", "-f", "--no-tail", "--no-pager", "-o", "json"]
    if cursor.is_file():
        journal.extend(("--after-cursor", cursor.read_text().strip()))
    journal.extend(f"_SYSTEMD_UNIT={unit}" for unit in SYSTEMD_UNITS.values())
    journal.append("+")
    journal.extend(f"UNIT={unit}" for unit in SYSTEMD_UNITS.values())
    journal.extend(("+", "_TRANSPORT=kernel"))
    writer = LogWriter(LOG_DIRECTORY)
    latest = None
    last_saved = 0.0

    def save_cursor():
        if latest:
            temporary = cursor.with_suffix(".tmp")
            temporary.write_text(latest)
            temporary.replace(cursor)

    def stop(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    try:
        with subprocess.Popen(journal, stdout=subprocess.PIPE, text=True, errors="replace") as proc:
            try:
                for line in proc.stdout:
                    if not line.startswith("{"):
                        continue
                    writer.append(parse_journal_line(line, source="all"))
                    latest = json.loads(line).get("__CURSOR")
                    if time.monotonic() - last_saved >= 1:
                        save_cursor()
                        last_saved = time.monotonic()
            except KeyboardInterrupt:
                return 0
            finally:
                if proc.poll() is None:
                    proc.terminate()
                save_cursor()
        return proc.returncode or 1
    finally:
        writer.close()


if __name__ == "__main__":
    raise SystemExit(main())
