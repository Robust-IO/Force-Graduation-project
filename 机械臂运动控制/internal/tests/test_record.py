"""Offline recording check: FR packets, serial responses and three GStreamer test streams."""
from contextlib import nullcontext
from io import BytesIO
import json
from pathlib import Path
import struct
import tempfile
import time
import unittest
from unittest.mock import patch

from 真实数据采集 import record
from .test_control import packet


class RecorderTest(unittest.TestCase):
    def test_sources(self):
        data = bytearray(packet(17, (10, 20, 30)))
        data[548] = 1
        struct.pack_into("<6d", data, 452, 1, 2, 3, 4, 5, 6)
        struct.pack_into("<6d", data, 500, 11, 12, 13, 14, 15, 16)
        struct.pack_into("<H", data, len(data)-2, sum(data[:-2]) % 65536)
        with patch.object(record, "mark"), patch.object(record.socket, "create_connection") as connect:
            connect.return_value.__enter__.return_value.makefile.return_value = BytesIO(data)
            row = next(record.robot_samples())
            self.assertEqual(row["tcp_pose"][:3], (10,20,30))
            self.assertEqual(row["wrench_raw"], (1,2,3,4,5,6))
            self.assertEqual(row["wrench_reference"], (11,12,13,14,15,16))
            self.assertEqual(len(row["joint_positions"]), 6)
        with patch.object(record, "mark"), patch.object(record.gripper, "connect", return_value=nullcontext()), \
                patch.object(record.gripper, "read", return_value=record.gripper.State(0, 5, 4)):
            self.assertIsNone(next(record.gripper_samples())["gripper_state"]["opening_mm"])

    def test_independent_streams(self):
        def fake(interval):
            while True:
                time.sleep(interval)
                yield {"timestamp": time.monotonic_ns()}

        record.Gst.init(None)
        launch = record.Gst.parse_launch
        def synthetic(spec):
            return launch(spec.replace("v4l2src device=fake", "videotestsrc is-live=true pattern=black"))

        with tempfile.TemporaryDirectory() as tmp, patch.object(record, "mark"), \
                patch.object(record.Gst, "parse_launch", side_effect=synthetic):
            folder = Path(tmp)/"run"
            sources = {"robot": fake(.01), "gripper": fake(.045)}
            for i, serial in enumerate(record.CAMERAS):
                sources[f"camera_{i}"] = record.camera_samples(serial, "fake")
            self.assertTrue(record.record(folder, sources, seconds=.5))
            manifest = json.loads((folder/"manifest.json").read_text())
            counts = {}
            for name in sources:
                rows = [json.loads(line) for line in (folder/f"{name}.jsonl").read_text().splitlines()]
                counts[name] = len(rows)
                self.assertEqual(len(rows), manifest["streams"][name]["count"])
                stamps = [r["timestamp"] - manifest["start_monotonic_ns"] for r in rows]
                self.assertTrue(0 <= stamps[0] < stamps[-1] < 500_000_000)
                self.assertEqual(stamps, sorted(set(stamps)))
                if name.startswith("camera_"):
                    self.assertEqual([r[name] for r in rows], list(range(len(rows))))
                    with (folder/f"{name}.yuy2").open("rb") as video:
                        video.seek(rows[-1][name] * record.SIZE)
                        self.assertEqual(len(video.read()), record.SIZE)
            self.assertGreater(counts["robot"], counts["gripper"] * 2)

    def test_missing_source(self):
        def broken():
            raise OSError("offline")
            yield
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)/"run"
            self.assertFalse(record.record(folder, {"robot": broken()}, seconds=.05))
            self.assertEqual(json.loads((folder/"manifest.json").read_text())["streams"]["robot"]["error"], "offline")

    def test_repeated_raw_torque_flag(self):
        def stream(duplicate):
            i = 0
            while True:
                time.sleep(.002)
                value = (i % 2) * .01
                i += 1
                yield {"timestamp": time.monotonic_ns(), "ft_active": True,
                       "wrench_raw": [0, 0, 0, 0, value, value if duplicate else .15]}

        with tempfile.TemporaryDirectory() as tmp:
            for duplicate in (True, False):
                folder = Path(tmp) / str(duplicate)
                self.assertTrue(record.record(folder, {"robot": stream(duplicate)}, seconds=.1))
                stats = json.loads((folder / "manifest.json").read_text())["streams"]["robot"]
                self.assertEqual(stats["invalid"], 0)
                self.assertEqual(stats["raw_ty_tz_repeated"], duplicate)
                self.assertEqual(stats["raw_tz_independence"], "unverified")
