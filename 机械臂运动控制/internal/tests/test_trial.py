"""Trial profile and sensor-only demand checks. No hardware."""

import csv
import io
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from internal.teleop_benchmark import main
from internal.teleop_limits import (
    DEFAULT_WORKSPACE,
    TRIAL_WORKSPACE,
    WORKSPACE_BRAKE,
    limit_step,
    workspace_from_args,
)
from internal.teleop_live import Session
from internal.teleop_mapping import FINAL_LIMITS, SO101_LIMITS, Mapping
from .test_teleop import CAL, START, sample


class TrialTest(unittest.TestCase):
    def test_only_trial_changes_coarse_and_upper_z(self):
        for stage in ("final", "trial"):
            m = Mapping(START, stage=stage)
            self.assertIs(m.fine.limits, FINAL_LIMITS)
            m.toggle(None)
            limits = FINAL_LIMITS if stage == "trial" else SO101_LIMITS
            self.assertIs(m.gear.limits, limits)
            self.assertEqual(
                (m.gear.speed, m.gear.yaw_speed), (limits.speed, limits.yaw_speed)
            )
            self.assertEqual((m.gear.xyz_scale, m.gear.yaw_scale), (1.5, 1.0))
            session = Session(sample(), True, stage=stage)
            self.assertEqual(session.workspace, workspace_from_args(None, stage))
            self.assertEqual(session.workspace.low, DEFAULT_WORKSPACE.low)
            self.assertEqual(session.workspace.high[:2], DEFAULT_WORKSPACE.high[:2])
            self.assertEqual(
                session.workspace.high[2], 540.0 if stage == "trial" else 480.0
            )
        self.assertEqual(
            workspace_from_args((-510, -310, -264, -24, 295, 480), "trial"),
            DEFAULT_WORKSPACE,
        )

    def test_upward_motion_and_braking(self):
        step = (0.0, 0.0, 0.01, 0.0)

        def reason(height, delta, box):
            return limit_step(
                (-460.0, -110.0, height), 142.0, delta, box, (0.0,) * 4, FINAL_LIMITS
            )[1]

        self.assertEqual(reason(475.0, step, DEFAULT_WORKSPACE), WORKSPACE_BRAKE)
        self.assertEqual(reason(475.0, step, TRIAL_WORKSPACE), "")
        self.assertEqual(reason(535.0, step, TRIAL_WORKSPACE), WORKSPACE_BRAKE)
        self.assertEqual(
            reason(300.0, (0.0, 0.0, -0.01, 0.0), TRIAL_WORKSPACE), WORKSPACE_BRAKE
        )

    def test_peak_is_offline_only(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "input.csv"
            with path.open("w") as stream:
                writer = csv.writer(stream)
                writer.writerow(
                    [
                        "t_s",
                        "master_x",
                        "master_y",
                        "master_z",
                        "master_yaw",
                        "tilt_deg",
                        *[f"j{i}" for i in range(1, 7)],
                    ]
                )
                for i in range(20):
                    writer.writerow(
                        [i * 0.01, 0.0, 0.0, -2 * i, i, 0.0, *[lo for _, lo, _ in CAL]]
                    )
            start = Path(tmp) / "start.json"
            start.write_text('{"tcp":[-410,-144,360,180,0,142]}')
            with (
                patch("sys.argv", ["bench", str(path), "--stage", "trial"]),
                patch("internal.teleop_benchmark.load_calibration", return_value=CAL),
                patch("internal.teleop_benchmark.START", start),
                patch(
                    "socket.create_connection", side_effect=AssertionError("hardware")
                ),
                redirect_stdout(io.StringIO()) as output,
            ):
                main()
            self.assertIn("78.000 mm/s、130.000°/s", output.getvalue())
            self.assertIn("390.000 mm/s、130.000°/s", output.getvalue())
            self.assertIn("粗调 trial · Z 上界 540", output.getvalue())
            self.assertEqual(FINAL_LIMITS.speed, 35.0)
