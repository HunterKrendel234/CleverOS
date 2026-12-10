"""Deterministic 3D snapshots using the production ROS-frame resolver."""

import math
from types import SimpleNamespace
import unittest

from clover_web.map_data import markers_from_ros_msg
from clover_web.telemetry import telemetry_3d_payload


UPRIGHT = (0.0, 0.0, 0.0, 1.0)
HALF = math.sqrt(0.5)
YAW_90 = (0.0, 0.0, HALF, HALF)
PITCH_90 = (0.0, HALF, 0.0, HALF)


class PoseSnapshotTests(unittest.TestCase):
    def setUp(self):
        self.sample = {
            "sample_time": 10.0,
            "pose": {"x": 42.0, "y": -26.0, "z": 3.5, "frame_id": "map", "quaternion": UPRIGHT, "received_at": 10.0},
            "imu": {"quaternion": PITCH_90, "received_at": 10.0},
            "velocity": {"vx": 0.3, "vy": 0.4, "vz": 0.2, "frame_id": "map", "received_at": 10.0},
            "rangefinder": {"enabled": True, "valid": True, "range_m": 1.25, "frame_id": "rangefinder", "last_received": 10.0},
            "led": {"effect": "fill", "r": 255, "g": 30, "b": 10, "active": True},
            "target": None,
            "armed": False,
            "tf": [],
        }

    def snapshot(self, aruco=True):
        return telemetry_3d_payload(self.sample, aruco_map_enabled=aruco, range_timeout_sec=3.0)

    def assertVectorAlmostEqual(self, actual, expected):
        self.assertEqual(len(actual), len(expected))
        for value, reference in zip(actual, expected):
            self.assertAlmostEqual(value, reference)

    def test_flow_pins_xy_uses_range_and_prefers_imu_for_attitude(self):
        self.sample["tf"] = [("aruco_map", "base_link", (1.0, 2.0, 3.0), YAW_90, 10.0)]
        payload = self.snapshot(aruco=False)
        self.assertEqual(payload["mode"], "flow")
        self.assertEqual(payload["position"], (0.0, 0.0, 1.25))
        self.assertVectorAlmostEqual(payload["quaternion"], PITCH_90)
        self.assertEqual(payload["velocity"], (0.3, 0.4, 0.2))
        self.assertIsNone(payload["range_ray"])
        self.sample["imu"]["received_at"] = 9.0
        self.assertEqual(self.snapshot(aruco=False)["quaternion"], UPRIGHT)

    def test_flow_falls_back_to_pose_z_for_invalid_stale_and_disabled_range(self):
        for overrides in ({"valid": False}, {"last_received": 6.0}, {"enabled": False}):
            with self.subTest(overrides=overrides):
                self.sample["rangefinder"] = {**self.sample["rangefinder"], **overrides}
                payload = self.snapshot()
                self.assertEqual(payload["position"], (0.0, 0.0, 3.5))
                self.assertIsNone(payload["range_m"])
                self.sample["rangefinder"].update(enabled=True, valid=True, last_received=10.0)
        self.sample["rangefinder"]["valid"] = False
        self.sample["pose"]["z"] = -0.9
        self.assertEqual(self.snapshot()["position"], (0.0, 0.0, 0.0))

    def test_static_vpe_alignment_never_enables_aruco_and_stale_observation_drops_out(self):
        self.sample["tf"] = [
            ("map", "aruco_map", (0.0, 0.0, 12.0), UPRIGHT, None),
            ("map", "base_link", (4.0, 8.0, 3.0), UPRIGHT, 10.0),
            ("base_link", "main_camera_optical", (0.0, 0.0, 0.0), UPRIGHT, None),
        ]
        self.assertEqual(self.snapshot()["mode"], "flow")
        observed = ("main_camera_optical", "aruco_map_detected", (0.0, 0.0, -2.0), UPRIGHT)
        self.sample["tf"].append((*observed, 10.0))
        self.assertEqual(self.snapshot()["mode"], "aruco")
        self.assertEqual(self.snapshot()["position"], (0.0, 0.0, 2.0))
        self.sample["tf"][-1] = (*observed, 9.0)
        self.assertEqual(self.snapshot()["mode"], "flow")
        self.assertEqual(self.snapshot()["position"], (0.0, 0.0, 1.25))

    def test_aruco_pose_keeps_all_three_axes_and_transforms_vectors_and_target(self):
        self.sample["tf"] = [
            ("aruco_map", "map", (8.0, 9.0, 10.0), YAW_90, None),
            ("aruco_map", "base_link", (3.0, -2.0, 2.5), YAW_90, 10.0),
            ("base_link", "rangefinder", (0.0, 0.0, -0.05), PITCH_90, None),
        ]
        self.sample["target"] = {"active": True, "marker_id": 9, "position_in_map": {"x": 2.0, "y": 1.0, "z": -1.0}}
        payload = self.snapshot()
        self.assertEqual(payload["mode"], "aruco")
        self.assertEqual(payload["position"], (3.0, -2.0, 2.5))
        self.assertVectorAlmostEqual(payload["quaternion"], YAW_90)
        self.assertVectorAlmostEqual(payload["local_attitude"], PITCH_90)
        self.assertVectorAlmostEqual(payload["velocity"], (-0.4, 0.3, 0.2))
        self.assertVectorAlmostEqual(payload["range_ray"][0], (3.0, -2.0, 2.45))
        self.assertVectorAlmostEqual(payload["range_ray"][1], (3.0, -2.0, 1.2))
        self.assertVectorAlmostEqual(payload["target"]["position"], (7.0, 11.0, 9.0))
        self.assertEqual(payload["target"]["marker_id"], 9)
        self.assertEqual(payload["led"]["r"], 255)

        self.sample["rangefinder"]["valid"] = False
        self.sample["velocity"]["received_at"] = 9.0
        payload = self.snapshot()
        self.assertEqual(payload["position"], (3.0, -2.0, 2.5))
        self.assertIsNone(payload["range_ray"])
        self.assertIsNone(payload["velocity"])

    def test_camera_pose_is_inverted_with_extrinsics_and_ray_follows_body(self):
        self.sample["tf"] = [
            ("base_link", "main_camera_optical", (0.2, 0.0, 0.0), YAW_90, None),
            ("main_camera_optical", "aruco_map", (2.0, 1.0, -3.0), YAW_90, 10.0),
        ]
        payload = self.snapshot()
        self.assertVectorAlmostEqual(payload["position"], (-0.8, 2.0, 3.0))
        self.assertAlmostEqual(abs(payload["quaternion"][2]), 1.0)
        self.assertIsNone(payload["velocity"], "Velocity in a disconnected frame has no direction in the scene")
        self.sample["tf"] = [("aruco_map", "base_link", (0.0, 0.0, 3.0), PITCH_90, 10.0)]
        self.assertVectorAlmostEqual(self.snapshot()["range_ray"][1], (-1.25, 0.0, 3.0))

    def test_live_marker_retains_quaternion_at_euler_singularity(self):
        rotation = SimpleNamespace(x=0.5, y=0.5, z=-0.5, w=0.5)
        pose = SimpleNamespace(position=SimpleNamespace(x=1.0, y=2.0, z=3.0), orientation=rotation)
        markers = markers_from_ros_msg(SimpleNamespace(markers=[SimpleNamespace(id=7, length=0.3, pose=pose)]))
        self.assertEqual(markers[0].to_dict()["quaternion"], (0.5, 0.5, -0.5, 0.5))
