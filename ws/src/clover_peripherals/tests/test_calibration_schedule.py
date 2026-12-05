"""Hardware-independent tests for autocalibration timing and state."""

from __future__ import annotations

import unittest

from clover_peripherals.calibration_schedule import CalibrationSchedule, calibration_state


class CalibrationScheduleTests(unittest.TestCase):
    def setUp(self) -> None:
        self.schedule = CalibrationSchedule(initial_delay_sec=30.0, interval_sec=120.0)
        self.schedule.connect(10.0)

    def test_manual_trigger_resets_interval_countdown(self) -> None:
        self.assertAlmostEqual(self.schedule.seconds_until_next(25.0), 15.0)
        self.schedule.manual_trigger(25.0)
        self.assertAlmostEqual(self.schedule.seconds_until_next(25.0), 120.0)
        self.assertFalse(self.schedule.due(144.9))
        self.assertTrue(self.schedule.due(145.0))
        self.assertAlmostEqual(self.schedule.seconds_until_next(145.0), 120.0)

    def test_pause_freezes_countdown_and_resume_resets_interval(self) -> None:
        self.schedule.pause(20.0)
        self.assertTrue(self.schedule.paused)
        self.assertAlmostEqual(self.schedule.seconds_until_next(500.0), 20.0)
        self.assertFalse(self.schedule.due(500.0))
        self.schedule.resume(500.0)
        self.assertFalse(self.schedule.paused)
        self.assertAlmostEqual(self.schedule.seconds_until_next(500.0), 120.0)
        self.assertFalse(self.schedule.due(619.9))
        self.assertTrue(self.schedule.due(620.0))

    def test_public_state_transitions(self) -> None:
        self.assertEqual(
            calibration_state(connected=True, armed=False, paused=False, calibrating=False, waiting_boot=True),
            "waiting_boot",
        )
        self.assertEqual(
            calibration_state(connected=True, armed=False, paused=True, calibrating=False, waiting_boot=False),
            "paused",
        )
        self.assertEqual(
            calibration_state(connected=True, armed=True, paused=False, calibrating=False, waiting_boot=False),
            "armed",
        )
        self.assertEqual(
            calibration_state(connected=False, armed=False, paused=False, calibrating=True, waiting_boot=False),
            "disconnected",
        )


if __name__ == "__main__":
    unittest.main()
