"""Hardware-independent tests for log source and severity helpers."""

from __future__ import annotations

import unittest
from types import SimpleNamespace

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
                "-u", "clover-web.service", "-u", "clover-wifi.service",
                "-u", "clover-autocalib.service", "-u", "clover-show.service",
            ],
        )
        self.assertEqual(
            build_journal_command("system", lines=37, follow=True),
            ["journalctl", "-k", "-n", "37", "-f", "--no-pager", "-o", "json"],
        )
        self.assertEqual(
            build_journal_command("web", lines=20, follow=False),
            ["journalctl", "-n", "20", "--no-pager", "-o", "json", "-u", "clover-web.service"],
        )

    def test_command_limits_and_rosout_reject_journal_command(self) -> None:
        with self.assertRaises(ValueError):
            build_journal_command("rosout")
        with self.assertRaises(ValueError):
            build_journal_command("all", lines=0)
        with self.assertRaises(ValueError):
            build_journal_command("all", lines=10_001)


class LogSeverityTests(unittest.TestCase):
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


if __name__ == "__main__":
    unittest.main()
