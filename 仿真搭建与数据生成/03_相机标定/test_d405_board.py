import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np
from calibration_core import BOARD, board, inverse, transform
from d405_board import solve, template_points


class D405Test(unittest.TestCase):
    def test_bad_edge_corners_are_logged_and_widespread_errors_fail(self):
        pattern = board().generateImage((600, 450), marginSize=0)
        quad = [[0, 0], [599, 0], [599, 449], [0, 449]]

        def shift_first(_gray, coords, *args):
            coords[:1] += 3.0

        with patch("d405_board.cv2.cornerSubPix", side_effect=shift_first):
            objects, pixels, detail = template_points(pattern, quad)
        self.assertEqual(len(objects), 87)
        self.assertEqual(len(pixels), 87)
        self.assertEqual(detail["excluded_point_ids"], [0])
        self.assertGreater(detail["excluded_shifts_px"][0], 2)

        def shift_many(_gray, coords, *args):
            coords[:20] += 3.0

        with (
            patch("d405_board.cv2.cornerSubPix", side_effect=shift_many),
            self.assertRaisesRegex(ValueError, "80%"),
        ):
            template_points(pattern, quad)

    def test_template_orientation_and_corners(self):
        pattern = board().generateImage((600, 450), marginSize=0)
        for turn in range(4):
            image = cv2.copyMakeBorder(
                np.rot90(pattern, turn).copy(), 30, 30, 30, 30, cv2.BORDER_CONSTANT, value=255
            )
            h, w = image.shape
            quad = [[30, 30], [w - 31, 30], [w - 31, h - 31], [30, h - 31]]
            objects, pixels, detail = template_points(image, quad)
            self.assertEqual(len(objects), 88)
            self.assertEqual(pixels.shape, (88, 2))
            self.assertEqual(detail["rotation_quarters"], turn)
            self.assertGreater(detail["ecc"], 0.95)
            self.assertEqual(detail["point_ids_source"], "template_geometry_not_decoded_markers")
            with self.assertRaises(ValueError):
                template_points(image, [[0, 0], [1, 1], [2, 2], [3, 3]])

    def test_occlusion_and_missing_rejected(self):
        with self.assertRaises(ValueError):
            template_points(np.ones((480, 640), np.uint8) * 255, [[30, 30], [600, 30], [600, 450], [30, 450]])
        with self.assertRaises(ValueError):
            template_points(np.ones((480, 640), np.uint8) * 255, [[-1, 30], [600, 30], [600, 450], [30, 450]])

    def test_session_and_pose_chain(self):
        camera = {
            "mount": "base",
            "serial": "d405",
            "image_size": [640, 480],
            "K": [[600, 0, 320], [0, 600, 240], [0, 0, 1]],
            "D": [0] * 5,
            "distortion_model": "none",
        }
        target = transform(np.eye(3), [0.02, 0.04, 0.5])
        fixed = transform(np.eye(3), [0.5, 0.1, 0.3])
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "manifest.json").write_text(
                json.dumps(
                    {"schema_version": 1, "mode": "handeye", "board": BOARD, "cameras": {"camera_2": camera}}
                )
            )
            handeye = root / "handeye.json"
            handeye.write_text(
                json.dumps(
                    {
                        "source_session": str(root),
                        "T_base_board": fixed.tolist(),
                        "cameras": {"camera_0": {"status": "candidate_handeye_passed_holdout"}},
                    }
                )
            )
            for i in range(20):
                folder = root / f"sample_{i:04d}"
                folder.mkdir()
                cv2.imwrite(str(folder / "camera_2.png"), np.zeros((480, 640, 3), np.uint8))
                (folder / "sample.json").write_text(
                    json.dumps(
                        {
                            "sample_id": folder.name,
                            "cameras": {"camera_2": {"image": f"{folder.name}/camera_2.png"}},
                        }
                    )
                )
            with (
                patch("d405_board.detect", return_value={"ids": list(range(30))}),
                patch("d405_board.estimate_board", return_value=(target, 0.1)),
            ):
                only = solve(root, None)
                self.assertNotIn("T_base_camera", only)
                self.assertEqual(only["status"], "board_relative_only")
                np.testing.assert_allclose(only["T_camera_board"], target)
                result = solve(root, handeye)
            np.testing.assert_allclose(result["T_base_camera"], fixed @ inverse(target))
            self.assertEqual(len(result["samples"]), 20)
            altered = json.loads(handeye.read_text())
            altered["source_session"] = "/different"
            handeye.write_text(json.dumps(altered))
            with self.assertRaisesRegex(ValueError, "同一个"):
                solve(root, handeye)


if __name__ == "__main__":
    unittest.main()
