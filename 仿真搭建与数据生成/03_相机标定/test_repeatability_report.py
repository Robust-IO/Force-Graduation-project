"""Synthetic saved-board images exercise repeatability without opening devices."""

import copy
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

from calibration_core import BOARD, CAMERAS, board, tcp_transform, write_json
from repeatability_report import _intrinsics, patch_displacement, summarize


class RepeatabilityReportTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.folder = Path(self.directory.name)
        self.camera = {
            "image_size": [640, 480],
            "K": [[600, 0, 320], [0, 600, 240], [0, 0, 1]],
            "D": [0.0] * 5,
            "distortion_model": "none",
            "serial": "synthetic",
        }
        self.manifest = {
            "mode": "repeatability",
            "board": BOARD,
            "cameras": {name: copy.deepcopy(self.camera) for name in CAMERAS},
        }
        write_json(self.folder / "manifest.json", self.manifest)
        self.pattern = np.full((480, 640), 255, np.uint8)
        self.pattern[15:465, 20:620] = board().generateImage((600, 450), marginSize=0)

    def sample(self, index, endpoint, visit, *, dx=0.0, image_dx=0, blind=False):
        sid = f"sample_{index:04d}"
        child = self.folder / sid
        child.mkdir()
        tcp = [
            (-450.0 if endpoint == "A" else -410.0) + dx,
            20.0,
            350.0,
            180.0,
            0.0,
            136.5,
        ]
        row = {
            "sample_id": sid,
            "endpoint": endpoint,
            "visit": visit,
            "robot": {
                "T_base_tool": tcp_transform(tcp).tolist(),
                "tcp_mm_deg": tcp,
                "joint_positions_deg": [0.0, 0.01 * visit, -10.0, 0.0, 0.0, 0.0],
                "stationarity": {},
            },
            "cameras": {},
        }
        for name in CAMERAS:
            pixels = cv2.warpAffine(
                self.pattern,
                np.float32([[1, 0, image_dx], [0, 1, 0]]),
                (640, 480),
                borderValue=255,
            )
            if name == "camera_2" and blind:
                pixels[:] = 140
            cv2.imwrite(str(child / f"{name}.png"), pixels)
            # Stored corners are deliberately false. The report must detect the PNG itself.
            row["cameras"][name] = {
                "image": f"{sid}/{name}.png",
                "observation": None,
                "board_stable": True,
            }
        write_json(child / "sample.json", row)
        return child

    def test_endpoint_separation_and_actual_png_corners(self):
        self.sample(0, "B", 0)
        self.sample(1, "A", 0)
        self.sample(2, "B", 1, dx=0.04, image_dx=2)
        self.sample(3, "A", 1, dx=0.02)
        report = summarize(self.folder)
        json.dumps(report, allow_nan=False)
        self.assertEqual(report["status"], "diagnostic_only")
        a, b = [report["endpoints"][key] for key in ("A", "B")]
        self.assertEqual(b["reference_sample"], "sample_0000")
        self.assertEqual(a["reference_sample"], "sample_0001")
        self.assertAlmostEqual(b["robot"]["maxima"]["translation_mm"], 0.04)
        self.assertAlmostEqual(a["robot"]["maxima"]["translation_mm"], 0.02)
        self.assertAlmostEqual(b["robot"]["maxima"]["joint_max_deg"], 0.01)
        camera = b["cameras"]["camera_0"]
        self.assertEqual(camera["status"], "measured")
        self.assertEqual(camera["compared_visits"], 1)
        self.assertGreater(camera["samples"][0]["corner_count"], 70)
        self.assertAlmostEqual(camera["maxima"]["corner_rms_px"], 2.0, places=3)
        self.assertGreater(camera["maxima"]["board_translation_mm"], 0.4)
        self.assertEqual(report["global_fixed_board"]["compared_visits"], 3)
        self.assertEqual(report["intrinsics_sources"]["camera_0"], "session_manifest")

    def test_no_decoded_global_board_is_insufficient(self):
        self.sample(0, "B", 0, blind=True)
        self.sample(1, "A", 0, blind=True)
        report = summarize(self.folder)
        self.assertEqual(report["endpoints"]["B"]["status"], "reference_only")
        self.assertEqual(report["global_fixed_board"]["status"], "insufficient_evidence")
        self.assertIsNone(report["global_fixed_board"]["maxima"]["corner_rms_px"])
        self.assertEqual(
            report["global_fixed_board"]["missing_or_unmatched_samples"],
            ["sample_0000", "sample_0001"],
        )
        self.assertEqual(
            report["endpoints"]["A"]["cameras"]["camera_0"]["status"],
            "insufficient_evidence",
        )

    def test_rigid_patch_motion_and_ambiguous_texture(self):
        source = np.random.default_rng(17).integers(0, 256, (80, 100), dtype=np.uint8)
        result = patch_displacement(source, np.roll(source, (3, -2), (0, 1)))
        self.assertAlmostEqual(result["dx_px"], -2, delta=0.05)
        self.assertAlmostEqual(result["dy_px"], 3, delta=0.05)
        self.assertIsNone(patch_displacement(source, np.roll(source, 12, axis=1)))
        self.assertIsNone(patch_displacement(source, np.zeros_like(source)))

    def test_global_template_requires_boundary_and_keeps_provenance(self):
        self.sample(0, "B", 0)
        self.sample(1, "A", 0)
        with patch("repeatability_report.detect", return_value=None):
            report = summarize(self.folder, quad=[20, 15, 619, 15, 619, 464, 20, 464])
        result = report["global_fixed_board"]
        self.assertEqual(result["status"], "measured")
        self.assertEqual(result["samples"][0]["corner_source"], "manual_boundary_template_ecc")
        self.assertAlmostEqual(result["maxima"]["corner_rms_px"], 0.0)
        self.assertEqual(report["endpoints"]["B"]["cameras"]["camera_0"]["status"], "insufficient_evidence")

    def test_missing_and_invalid_inputs_are_not_accepted(self):
        with self.assertRaisesRegex(ValueError, "No complete"):
            summarize(self.folder)
        child = self.sample(0, "B", 0)
        self.assertEqual(summarize(self.folder)["endpoints"]["A"]["status"], "missing_endpoint")
        row = json.loads((child / "sample.json").read_text())
        row["robot"]["T_base_tool"][0][3] += 0.01
        (child / "sample.json").write_text(json.dumps(row))
        with self.assertRaisesRegex(ValueError, "robot pose"):
            summarize(self.folder)
        row["robot"]["T_base_tool"][0][3] -= 0.01
        row["cameras"]["camera_2"]["image"] = "../elsewhere.png"
        (child / "sample.json").write_text(json.dumps(row))
        with self.assertRaisesRegex(ValueError, "image path"):
            summarize(self.folder)
        row["cameras"]["camera_2"]["image"] = "sample_0000/camera_2.png"
        (child / "sample.json").write_text(json.dumps(row))
        (child / "camera_2.png").write_bytes(b"broken")
        with self.assertRaisesRegex(ValueError, "unreadable"):
            summarize(self.folder)

    def test_refined_intrinsics_require_matching_serial_and_resolution(self):
        fitted = dict(
            self.camera,
            intrinsics_source="charuco",
            K=[[620, 0, 321], [0, 621, 240], [0, 0, 1]],
        )
        selected, source = _intrinsics("camera_0", self.camera, {"cameras": {"camera_0": fitted}})
        self.assertEqual(selected["K"], fitted["K"])
        self.assertNotEqual(source, "session_manifest")
        for replacement in (
            dict(fitted, serial="another"),
            dict(fitted, image_size=[1280, 720]),
        ):
            selected, source = _intrinsics("camera_0", self.camera, {"cameras": {"camera_0": replacement}})
            self.assertEqual(source, "session_manifest")
            self.assertEqual(selected["K"], self.camera["K"])

    def test_solver_failure_keeps_pixel_evidence_and_visit_identity(self):
        self.sample(0, "B", 0)
        self.sample(1, "B", 0, image_dx=1)
        self.sample(2, "B", 1, image_dx=3)
        with patch(
            "repeatability_report.estimate_board",
            side_effect=ValueError("test rejected PnP"),
        ):
            report = summarize(self.folder)
        endpoint = report["endpoints"]["B"]
        self.assertEqual(endpoint["visits"], 2)
        comparison = endpoint["cameras"]["camera_0"]
        self.assertEqual(comparison["compared_visits"], 1)
        self.assertAlmostEqual(comparison["maxima"]["corner_rms_px"], 3.0, places=3)
        self.assertIsNone(comparison["maxima"]["board_translation_mm"])
        self.assertEqual(comparison["samples"][2]["pnp_error"], "test rejected PnP")


if __name__ == "__main__":
    unittest.main()
