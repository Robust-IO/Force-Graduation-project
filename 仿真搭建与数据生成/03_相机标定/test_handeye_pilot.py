"""Fixed-board geometric diagnostics do not fit or bless a hand-eye transform."""

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import handeye_pilot as hp
from calibration_core import BOARD, CAMERAS, inverse, write_json
from test_calibration import camera, observation, pose, samples


class PilotTest(unittest.TestCase):
    def test_conjugate_rotations_and_pure_translation(self):
        handeye, fixed, rows = samples(8)
        known = {r["sample_id"]: r for r in rows}
        result = hp.motion_checks(known)
        self.assertLess(result["rotation_abs_max_deg"], 1e-5)
        self.assertEqual(len(result["pairs"]), 28)
        tool = pose([0.1, 0.2, -0.1], [0.25, 0.15, 0.08])
        straight = []
        for i in range(3):
            other = tool.copy()
            other[:3, 3] += [i * 0.01, i * 0.002, 0]
            straight.append(
                {
                    "sample_id": str(i),
                    "T_base_tool": other,
                    "T_camera_board": inverse(handeye) @ inverse(other) @ fixed,
                }
            )
        result = hp.motion_checks({r["sample_id"]: r for r in straight})
        self.assertEqual(len(result["near_translation_pairs"]), 3)
        self.assertTrue(
            all(abs(p["translation_difference_mm"]) < 1e-8 for p in result["near_translation_pairs"])
        )
        known["sample_0004"] = dict(known["sample_0004"])
        known["sample_0004"]["T_base_tool"] = known["sample_0004"]["T_base_tool"] @ pose(
            [0.05, 0, 0], [0, 0, 0]
        )
        self.assertGreater(hp.motion_checks(known)["rotation_abs_max_deg"], 0.5)

    def test_small_session_stereo_partial_sample_and_reference_rejection(self):
        _, _, rows = samples(8)
        stereo = pose([0.02, -0.03, 0.01], [0.025, 0, 0])
        cameras = {
            name: dict(camera(), **CAMERAS[name], status="candidate_intrinsics_passed_holdout")
            for name in ("camera_0", "camera_1")
        }
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            ref = folder / "reference.json"
            write_json(ref, {"cameras": cameras, "T_camera_0_camera_1": stereo.tolist()})
            manifest = {"schema_version": 1, "mode": "handeye", "board": BOARD, "cameras": cameras}
            write_json(folder / "manifest.json", manifest)
            for row in rows:
                sample = folder / row["sample_id"]
                sample.mkdir()
                write_json(
                    sample / "sample.json",
                    {
                        "sample_id": row["sample_id"],
                        "robot": {"T_base_tool": row["T_base_tool"].tolist()},
                        "cameras": {
                            key: {
                                "board_stable": True,
                                "observation": observation(
                                    row["T_camera_board"]
                                    if key == "camera_0"
                                    else inverse(stereo) @ row["T_camera_board"],
                                    cam,
                                ),
                            }
                            for key, cam in cameras.items()
                        },
                    },
                )
            (folder / "sample_0008").mkdir()
            (folder / "sample_0008" / "sample.json.tmp").write_text("{unfinished")
            with patch.object(hp, "REFERENCE", ref):
                result = hp.pilot(folder)
                self.assertEqual(result["samples"], 8)
                self.assertEqual(result["status"], "diagnostic_only_no_calibration")
                self.assertEqual(len(result["stereo"]), 8)
                self.assertLess(result["wrists"]["camera_0"]["rotation_abs_max_deg"], 0.001)
                self.assertLess(max(max(s["cross_rms_px"]) for s in result["stereo"]), 0.001)
                self.assertTrue(hp.summary_lines(result))
                self.assertNotIn("T_tool_camera", json.dumps(result))
                cameras["camera_0"]["serial"] = "different"
                (folder / "manifest.json").write_text(json.dumps(manifest))
                with self.assertRaisesRegex(ValueError, "串号"):
                    hp.pilot(folder)

    def test_insufficient_samples_are_explicit(self):
        for count in (0, 1, 2):
            _, _, rows = samples(count)
            result = hp.motion_checks({r["sample_id"]: r for r in rows})
            self.assertEqual(result["coverage"], "MORE POSES")
            self.assertEqual(len(result["pairs"]), count * (count - 1) // 2)


if __name__ == "__main__":
    unittest.main()
