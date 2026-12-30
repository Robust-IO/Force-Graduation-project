import unittest

import cv2
import numpy as np
from calibration_core import (
    board,
    detect,
    inverse,
    pose_error,
    project_points,
    transform,
)
from rigid_fit import expand_corners, fit_views, pnp, validation


class RigidFitTest(unittest.TestCase):
    def test_recover_missing_corners_without_edits(self):
        image = board().generateImage((1200, 900), marginSize=30)
        cam = {
            "image_size": [1200, 900],
            "K": [[1100, 0, 600], [0, 1100, 450], [0, 0, 1]],
            "D": [0.0] * 5,
            "distortion_model": "none",
        }
        full = detect(image)
        partial = {k: v[::2] for k, v in full.items()}
        pts, px = expand_corners(image, cam, partial)
        self.assertEqual(len(pts), 88)
        np.testing.assert_allclose(px[:44], partial["corners"])
        self.assertEqual(len(partial["ids"]), 44)
        with self.assertRaises(ValueError):
            expand_corners(None, cam, partial)

    def test_disjoint_corners_and_holdout(self):
        rng = np.random.default_rng(101)
        stereo = transform(cv2.Rodrigues(np.array([0.08, 0.36, -0.02]))[0], [0.153, 0.002, 0.01])
        cameras = [
            {
                "image_size": [640, 480],
                "K": [[600, 0, 320], [0, 605, 240], [0, 0, 1]],
                "D": [0] * 5,
                "distortion_model": "none",
            }
        ] * 2
        points = board().getChessboardCorners()
        views = []
        for i in range(20):
            target = transform(
                cv2.Rodrigues(rng.uniform(-0.35, 0.35, 3))[0],
                rng.uniform([-0.10, -0.08, 0.32], [-0.01, 0.01, 0.47]),
            )
            poses = [target, inverse(stereo) @ target]
            data = []
            for camera, pose, ids in zip(cameras, poses, (np.arange(0, 44), np.arange(44, 88))):
                p = points[ids]
                pixels = project_points(p, pose, camera) + rng.normal(0, 0.08, (len(p), 2))
                data.append((p, pixels))
            views.append(
                {
                    "sample_id": str(i),
                    "data": data,
                    "poses": [pnp(p, uv, c) for (p, uv), c in zip(data, cameras)],
                }
            )
        result = fit_views(views, cameras)
        distance, angle = pose_error(stereo, np.array(result["T_camera_0_camera_1"]))
        self.assertLess(distance, 0.0005)
        self.assertLess(angle, 0.1)
        self.assertEqual(len(result["heldout"]), 4)
        self.assertEqual(len(result["training"]), 16)
        self.assertLess(
            result["solver"]["final_squared_pixel_error"], result["solver"]["initial_squared_pixel_error"]
        )
        views[0]["data"][1][1][:, 0] += 12
        views[0]["poses"][1] = pnp(*views[0]["data"][1], cameras[1])
        altered = fit_views(views, cameras)
        np.testing.assert_array_equal(result["T_camera_0_camera_1"], altered["T_camera_0_camera_1"])
        self.assertTrue(any("留出" in w for w in altered["warnings"]))
        a, b = [dict(cam, serial=str(i)) for i, cam in enumerate(cameras)]
        prior = dict(result, source_session="original", cameras={"camera_0": a, "camera_1": b})
        check = validation(views[:3], [a, b], prior)
        self.assertEqual(check["T_camera_0_camera_1"], result["T_camera_0_camera_1"])
        self.assertIn("0", check["failed_views"])
        with self.assertRaisesRegex(ValueError, "串号"):
            validation(views, [b, a], prior)

    def test_collinear_rejected(self):
        points = np.column_stack([np.arange(12) * 0.015, np.zeros((12, 2))]).astype(np.float32)
        with self.assertRaisesRegex(ValueError, "共线"):
            pnp(points, np.zeros((12, 2)), {})

    def test_insufficient_rejected(self):
        with self.assertRaisesRegex(ValueError, "15"):
            fit_views([], [])


if __name__ == "__main__":
    unittest.main()
