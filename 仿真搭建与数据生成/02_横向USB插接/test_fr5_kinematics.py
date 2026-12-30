"""Offline transform and analytical-kinematics regressions, with no device modules."""

import json
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import zarr
from fr5_kinematics import export, forward, map_trajectory, rotation_z, transform

ANCHOR = [-455.2755432128906, 17.081096649169922, 356.3875427246094, 180.0, 0.0, 136.5]


def example():
    positions = np.array([[0.001, -0.025, 0.353], [0.002, -0.02, 0.3535], [0.003, -0.015, 0.354]])
    yaw = np.deg2rad([15.0, 16.0, 17.0])
    quaternions = np.column_stack([np.cos(yaw / 2), np.zeros((3, 2)), np.sin(yaw / 2)])
    return positions, quaternions, np.array([0.0, 0.008, 0.016])


class KinematicsTests(unittest.TestCase):
    def test_no_communication_import(self):
        for name in ("internal.servo_joint", "internal.relative_control", "internal.gripper", "serial"):
            self.assertNotIn(name, sys.modules)

    def test_saved_anchor_fk_and_shared_inverse(self):
        arrays, registration = map_trajectory(*example(), ANCHOR, [1.0, 0.0])
        expected = [
            -15.08580589294433,
            -94.66326904296875,
            112.228187561035,
            -107.5649261474609,
            -90.0,
            -61.58580780029297,
        ]
        np.testing.assert_allclose(arrays["joint_positions_deg"][0], expected, atol=5e-6, rtol=0)
        np.testing.assert_allclose(arrays["tcp_pose_mm_deg"][0], ANCHOR, atol=1e-9)
        self.assertLess(registration["validation"]["max_fk_translation_error_mm"], 1e-8)
        self.assertLess(registration["validation"]["max_fk_rotation_error_deg"], 1e-4)
        for tcp, q in zip(arrays["T_base_tool"], arrays["joint_positions_deg"]):
            np.testing.assert_allclose(forward(q), tcp, atol=1e-12)

    def test_stage_tool_composition_and_direction(self):
        positions, quaternions, stamps = example()
        direction = [1.0, 2.0]
        arrays, registration = map_trajectory(
            positions, quaternions, stamps, ANCHOR, direction, anchor_sample=1
        )
        base_world, stage_tool = np.array(registration["T_base_world"]), np.array(registration["T_stage_tool"])
        np.testing.assert_allclose(base_world[:3, :3] @ [0, 1, 0], np.array([1, 2, 0]) / np.sqrt(5))
        for p, q, expected in zip(positions, quaternions, arrays["T_base_tool"]):
            rotation = rotation_z(2 * np.arctan2(q[3], q[0]))
            world_stage = transform(rotation, p - rotation @ [0, 0, 0.162])
            np.testing.assert_allclose(base_world @ world_stage @ stage_tool, expected, atol=1e-12)
        self.assertFalse(np.allclose(stage_tool[:3, :3], np.diag([1.0, -1.0, -1.0])))

    def test_quaternion_sign_and_unwrapped_yaw(self):
        p, q, t = example()
        q[1] *= -1
        arrays, _ = map_trajectory(p, q, t, ANCHOR, [0, 1])
        np.testing.assert_allclose(arrays["tcp_pose_mm_deg"][:, 5], [136.5, 137.5, 138.5])

    def test_invalid_or_unreachable(self):
        p, q, t = example()
        for xyz in ([0, 0, 0, 180, 0, 0], [2000, 0, 0, 180, 0, 0], [0, 0, 300, 179, 0, 0]):
            with self.assertRaises(ValueError):
                map_trajectory(p, q, t, xyz, [0, 1])
        for direction in ([0, 0], [1, float("nan")]):
            with self.assertRaises(ValueError):
                map_trajectory(p, q, t, ANCHOR, direction)
        with self.assertRaises(ValueError):
            map_trajectory(p, q, [0, 0, 1], ANCHOR, [0, 1])
        with self.assertRaises(ValueError):
            map_trajectory(p, q, t, ANCHOR, [0, 1], anchor_sample=20)
        q[0] = [0.995004165278, 0.099833416647, 0, 0]
        with self.assertRaisesRegex(ValueError, "倾斜"):
            map_trajectory(p, q, t, ANCHOR, [0, 1])

    def test_export_preserves_inputs_and_refuses_overwrite(self):
        p, q, t = example()
        with tempfile.TemporaryDirectory() as name:
            root = Path(name)
            episode = root / "episode"
            episode.mkdir()
            wrist = {"plate_to_grip": 130, "plate": 4, "sensor_slices": [9, 2, 10, 7]}
            (episode / "episode.json").write_text(
                json.dumps({"schema": "horizontal_usb.v1", "dimensions": {"wrist": wrist}})
            )
            store = zarr.open_group(str(episode / "control.zarr"), mode="w")
            for key, value in [("eef_pos", p), ("eef_quat_wxyz", q), ("timestamp", t[:, None])]:
                store.create_dataset("data/" + key, data=value)
            with self.assertRaisesRegex(ValueError, "输出目录"):
                export(episode, episode / "control.zarr" / "prediction", ANCHOR, [1, 0], "assumed")
            result = export(episode, root / "prediction", ANCHOR, [1, 0], "assumed")
            self.assertEqual(result["status"], "assumed")
            self.assertEqual(result["flange_height_from_stage_m"], 0.162)
            with np.load(root / "prediction" / "kinematics.npz") as data:
                np.testing.assert_allclose(data["joint_positions_rad"], np.deg2rad(data["joint_positions_deg"]))
                np.testing.assert_array_equal(data["timestamp"], t)
            np.testing.assert_array_equal(store["data/eef_pos"][:], p)
            np.testing.assert_array_equal(store["data/eef_quat_wxyz"][:], q)
            with self.assertRaises(FileExistsError):
                export(episode, root / "prediction", ANCHOR, [1, 0], "assumed")


if __name__ == "__main__":
    unittest.main(verbosity=2)
