"""Unit tests for the ROS 1 Clover compatibility layer."""

from __future__ import annotations

import math
import time
import unittest

import numpy as np

import clover
import rospy
import tf.transformations as tft
from clover_compat_runtime._coerce import coerce_value, populate_ros_message
from clover_compat_runtime._tf_patch import _quat_rotate_vec


class CompatCoreTests(unittest.TestCase):
    def test_time_and_duration_arithmetic(self) -> None:
        t0 = rospy.Time(10, 500_000_000)
        t1 = rospy.Time.from_sec(12.25)
        dt = t1 - t0
        self.assertIsInstance(dt, rospy.Duration)
        self.assertAlmostEqual(dt.to_sec(), 1.75, places=6)
        self.assertEqual((t0 + dt).to_nsec(), t1.to_nsec())
        self.assertTrue(t1 > t0)
        self.assertAlmostEqual((rospy.Duration(0.2) * 3).to_sec(), 0.6, places=6)

    def test_field_coercion_handles_int_and_numpy_for_float_fields(self) -> None:
        class FakeReq:
            def __init__(self) -> None:
                self.x = 0.0
                self.y = 0.0
                self.z = 0.0
                self.frame_id = ""
                self.auto_arm = False

            @staticmethod
            def get_fields_and_field_types() -> dict[str, str]:
                return {
                    "x": "float",
                    "y": "float",
                    "z": "float",
                    "frame_id": "string",
                    "auto_arm": "boolean",
                }

        req = populate_ros_message(FakeReq(), z=1, x=np.float32(2.5), frame_id="body", auto_arm=1)
        self.assertIsInstance(req.z, float)
        self.assertIsInstance(req.x, float)
        self.assertEqual(req.z, 1.0)
        self.assertAlmostEqual(req.x, 2.5)
        self.assertEqual(req.frame_id, "body")
        self.assertIs(req.auto_arm, True)
        self.assertIsInstance(coerce_value(np.int64(400), "uint16"), int)

    def test_tf_transformations_roundtrip(self) -> None:
        q = tft.quaternion_from_euler(0.2, -0.35, 1.1)
        r, p, y = tft.euler_from_quaternion(q)
        self.assertAlmostEqual(r, 0.2, places=6)
        self.assertAlmostEqual(p, -0.35, places=6)
        self.assertAlmostEqual(y, 1.1, places=6)
        inv = tft.quaternion_inverse(q)
        ident = tft.quaternion_multiply(q, inv)
        self.assertAlmostEqual(ident[3], 1.0, places=6)

    def test_long_callback_drops_stale_frames(self) -> None:
        seen: list[int] = []

        @clover.long_callback
        def slow_cb(val: int) -> None:
            time.sleep(0.05)
            seen.append(val)

        for i in range(10):
            slow_cb(i)
            time.sleep(0.005)
        time.sleep(0.18)
        self.assertIn(9, seen)
        self.assertLess(len(seen), 10)

    def test_topic_remapping(self) -> None:
        self.assertEqual(rospy._normalize_topic("mavlink/to"), "/uas1/mavlink_sink")
        self.assertEqual(rospy._normalize_topic("/mavlink/from"), "/uas1/mavlink_source")
        self.assertEqual(rospy._normalize_topic("main_camera/image_raw"), "/main_camera/image_raw")

    def test_quaternion_rotation(self) -> None:
        q = (0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
        rx, ry, rz = _quat_rotate_vec(q, (1.0, 0.0, 0.0))
        self.assertAlmostEqual(rx, 0.0, places=6)
        self.assertAlmostEqual(ry, 1.0, places=6)
        self.assertAlmostEqual(rz, 0.0, places=6)


if __name__ == "__main__":
    unittest.main()
