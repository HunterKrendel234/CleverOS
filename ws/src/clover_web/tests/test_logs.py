"""Hardware-independent tests for log source and severity helpers."""

from __future__ import annotations

import unittest
import json
from datetime import datetime, timezone
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

from clover_web.archive import LogWriter, log_page, session_files
from clover_web.critical import SensorAlertGate
from clover_web.logs import (
    build_journal_command,
    format_rosout_record,
    parse_journal_line,
    severity_matches,
    validate_log_source,
)


class LogSourceTests(unittest.TestCase):
    def test_supported_sources_validate_and_unknown_sources_are_rejected(self) -> None:
        for source in ("all", "clover", "rosout", "autocalib", "wifi", "web", "show", "system"):
            self.assertEqual(validate_log_source(source), source)
        with self.assertRaises(ValueError):
            validate_log_source("clover; touch /tmp/injected")

    def test_combined_and_system_commands_are_fixed_argv(self) -> None:
        self.assertEqual(
            build_journal_command("all", lines=200, follow=True),
            [
                "journalctl", "-f", "-n", "200", "--no-pager", "-o", "json",
                "-u", "clover.service", "-u", "clover-led.service",
                "-u", "clover-web.service", "-u", "clover-web-backend.service",
                "-u", "clover-ttyd.service", "-u", "clover-wifi.service",
                "-u", "clover-autocalib.service", "-u", "clover-show.service",
            ],
        )
        self.assertEqual(
            build_journal_command("system", lines=37, follow=True),
            ["journalctl", "-k", "-n", "37", "-f", "--no-pager", "-o", "json"],
        )
        self.assertEqual(
            build_journal_command("web", lines=20, follow=False),
            ["journalctl", "-n", "20", "--no-pager", "-o", "json",
             "-u", "clover-web.service", "-u", "clover-web-backend.service"],
        )

    def test_command_limits_and_rosout_reject_journal_command(self) -> None:
        with self.assertRaises(ValueError):
            build_journal_command("rosout")
        with self.assertRaises(ValueError):
            build_journal_command("all", lines=0)
        with self.assertRaises(ValueError):
            build_journal_command("all", lines=10_001)


class LogSeverityTests(unittest.TestCase):
    def test_inner_ros_severity_wins_over_launch_and_journal(self) -> None:
        record = parse_journal_line(json.dumps({
            "PRIORITY": "6", "_SYSTEMD_UNIT": "clover.service",
            "MESSAGE": "[INFO] [worker-1] [WARN] [123.4] [worker]: sensor late",
        }), source="all")
        self.assertEqual(record["severity"], "WARN")
        self.assertTrue(record["ros"])
        self.assertNotIn("[INFO]", record["message"])
        self.assertNotIn("[WARN]", record["message"])
    def test_all_logs_retains_led_service_errors(self) -> None:
        record = parse_journal_line(
            '{"PRIORITY":"3","_SYSTEMD_UNIT":"clover-led.service","MESSAGE":"Failed to open mailbox"}',
            source="all",
        )
        self.assertEqual(record["unit"], "clover-led.service")
        self.assertEqual(record["message"], "Failed to open mailbox")
        self.assertTrue(severity_matches(record, "ERROR"))

    def test_journal_json_parsing_includes_unit_and_systemd_severity(self) -> None:
        record = parse_journal_line(
            '{"PRIORITY":"3","_SYSTEMD_UNIT":"clover.service","MESSAGE":"Preflight failed","__REALTIME_TIMESTAMP":"123"}',
            source="clover",
        )
        self.assertEqual(record["severity"], "ERROR")
        self.assertEqual(record["unit"], "clover.service")
        self.assertEqual(record["message"], "Preflight failed")
        self.assertEqual(record["timestamp"], "123")

    def test_plain_text_and_rosout_severity_parsing_and_filtering(self) -> None:
        warning = parse_journal_line("kernel: WARN Wi-Fi firmware retry", source="system")
        self.assertEqual(warning["severity"], "WARN")
        rosout = format_rosout_record(
            SimpleNamespace(level=50, name="/flight/controller", msg="failsafe", stamp=SimpleNamespace(sec=4, nanosec=12))
        )
        self.assertEqual(rosout["severity"], "FATAL")
        self.assertEqual(rosout["name"], "/flight/controller")
        self.assertEqual(rosout["timestamp"], "4.000000012")
        self.assertTrue(severity_matches(rosout, "ERROR"))
        self.assertFalse(severity_matches(warning, "ERROR"))
        self.assertTrue(severity_matches(warning, "ALL"))
        with self.assertRaises(ValueError):
            severity_matches(warning, "TRACE")


class ArchiveTests(unittest.TestCase):
    def test_session_order_survives_a_backwards_boot_clock(self) -> None:
        with TemporaryDirectory() as root, patch("clover_web.archive.datetime") as clock:
            directory = Path(root)
            clock.now.return_value = datetime(2026, 12, 11, 20, tzinfo=timezone.utc)
            LogWriter(directory).close()
            clock.now.return_value = datetime(2026, 12, 11, 12, tzinfo=timezone.utc)
            LogWriter(directory).close()
            older, newer = session_files(directory)
            self.assertIn("T2000", older.name)
            self.assertIn("T1200", newer.name)
            self.assertTrue(newer.name.startswith("clover-000000000002-"))

    def test_filtered_pages_walk_the_file_in_both_directions(self) -> None:
        with TemporaryDirectory() as root:
            directory = Path(root)
            writer = LogWriter(directory)
            for i in range(450):
                writer.append(dict(timestamp=str(i), severity="WARN" if i % 2 else "INFO",
                                   source="clover", name="worker", message=f"line {i}", ros=True))
            writer.close()
            path, = session_files(directory)
            newest = log_page(path, source="rosout", level="WARN")
            self.assertEqual([r["message"] for r in newest["rows"]], [f"line {i}" for i in range(251, 450, 2)])
            older = log_page(path, before=newest["cursor"], source="rosout", level="WARN")
            self.assertEqual(older["rows"][-1]["message"], "line 249")
            newer = log_page(path, after=older["rows"][-1]["end"], source="rosout", level="WARN")
            self.assertEqual(newer["rows"], newest["rows"])
            first = log_page(path, before=older["cursor"], source="rosout", level="WARN")
            self.assertEqual(len(first["rows"]), 25)
            self.assertFalse(first["more"])

    def test_count_and_byte_rotation_remove_oldest(self) -> None:
        with TemporaryDirectory() as root:
            directory = Path(root)
            for i in range(13):
                writer = LogWriter(directory, max_files=10, max_bytes=200)
                writer.append(dict(timestamp=str(i), severity="INFO", source="clover",
                                   name="worker", message="x"))
                writer.close()
            files = session_files(directory)
            self.assertLessEqual(len(files), 10)
            self.assertLessEqual(sum(path.stat().st_size for path in files), 200)
            self.assertTrue(files[-1].read_text().startswith("12\t"))
        with TemporaryDirectory() as root:
            directory = Path(root)
            for _ in range(11):
                LogWriter(directory, max_files=10).close()
            self.assertEqual(len(session_files(directory)), 10)

    def test_startup_and_short_reconnect_are_debounced(self) -> None:
        gate = SensorAlertGate(0.0, 35.0)
        fault = {"code": "fcu_disconnected"}
        self.assertEqual(gate.update([fault], 25, ready=False, armed=False), [])
        self.assertEqual(gate.update([], 26, ready=True, armed=False), [])
        self.assertEqual(gate.update([fault], 63, ready=False, armed=False), [])
        self.assertEqual(gate.update([], 65, ready=True, armed=False), [])
        self.assertEqual(gate.update([fault], 70, ready=False, armed=False), [])
        self.assertEqual(gate.update([fault], 73, ready=False, armed=False), [fault])
        self.assertEqual(gate.update([], 73.5, ready=True, armed=False), [fault])
        self.assertEqual(gate.update([], 75, ready=True, armed=False), [])
        self.assertEqual(gate.update([fault], 76, ready=False, armed=True), [fault])


if __name__ == "__main__":
    unittest.main()
