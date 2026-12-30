"""Offline recording check: FR packets, serial responses and three GStreamer test streams."""
from contextlib import closing, nullcontext
from io import BytesIO
import json
from pathlib import Path
import struct
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

from 真实数据采集 import record
from .test_control import packet
from internal.feedback_stream import feedback_socket, relay


class RecorderTest(unittest.TestCase):
    def test_failed_shared_source_does_not_announce_keyboard_readiness(self):
        def broken():
            raise OSError("no feedback")
            yield

        with tempfile.TemporaryDirectory() as tmp, patch("builtins.print") as log:
            folder = Path(tmp)/"partial"
            self.assertFalse(record.record(folder, {"robot": broken()}, seconds=60, share_feedback=True))
            result = json.loads((folder/"manifest.json").read_text())
            self.assertIsNone(result["start_monotonic_ns"])
            self.assertEqual(result["streams"]["robot"]["error"], "no feedback")
            self.assertNotIn("开始采集", str(log.call_args_list))

    def test_duration_and_disk_preflight_before_sources_open(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp) / "missing" / "run"
            for seconds in (0, -1, float("nan"), float("inf"), 1e-12):
                with self.assertRaises(ValueError):
                    record.record(folder, {}, seconds)
            self.assertFalse(folder.exists())
            with patch.object(record.shutil, "disk_usage", return_value=Mock(free=10**10)):
                space = record.check_space(folder, 60, 3)
                self.assertEqual(space["estimated_video_bytes"], 60 * 30 * 3 * record.SIZE)
                self.assertGreater(space["required_free_bytes"], space["estimated_video_bytes"])
            with patch.object(record.shutil, "disk_usage", return_value=Mock(free=1)):
                with self.assertRaisesRegex(OSError, "空间不足"):
                    record.record(folder, {"camera_0": iter(())}, 10)
            self.assertFalse(folder.exists())

    def test_cli_rejects_invalid_duration_before_hardware(self):
        with patch.object(record, "video_nodes") as nodes, patch.object(record.Gst, "init") as init:
            for value in ("0", "-3", "nan", "inf"):
                with self.assertRaises(SystemExit):
                    record.main(["--seconds", value])
            nodes.assert_not_called()
            init.assert_not_called()

    def test_cli_passes_duration_and_share_mode(self):
        with patch.object(record, "video_nodes", return_value={}), patch.object(record.Gst, "init"), \
                patch.object(record, "check_space", return_value={"estimated_video_bytes": 1}), \
                patch.object(record, "record", return_value=True) as capture, \
                patch.object(record, "robot_samples", return_value=iter(())) as robot:
            record.main(["--seconds", "75", "--share-feedback", "--held-force-code", "96"])
            robot.assert_called_once_with(share_feedback=True)
            self.assertEqual(capture.call_args.args[2], 75)
            self.assertEqual(capture.call_args.kwargs, {"share_feedback": True, "held_force_code": 96,
                                                         "fixed_tool": False})
            record.main(["--fixed-tool"])
            self.assertTrue(capture.call_args.kwargs["fixed_tool"])
            self.assertIsNone(capture.call_args.kwargs["held_force_code"])

    def test_fixed_tool_does_not_claim_a_grip_force(self):
        with tempfile.TemporaryDirectory() as root:
            folder = Path(root) / "fixture"
            with self.assertRaisesRegex(ValueError, "固定夹具"):
                record.record(folder, {}, fixed_tool=True, held_force_code=128)
            self.assertFalse(folder.exists())
            with patch("builtins.print"):
                record.record(folder, {"gripper": iter(())}, fixed_tool=True)
            meta = json.loads((folder / "manifest.json").read_text())
            self.assertEqual(meta["operator_reported_mount"], "fixture")
            self.assertIsNone(meta["operator_reported_grip_force_code"])

    def test_shared_feedback_preserves_packets_and_both_force_arrays(self):
        packets = []
        for i in range(3):
            data = bytearray(packet(i))
            data[548] = 1
            struct.pack_into("<6d", data, 452, 1, 2, 3, 4, i, i)
            struct.pack_into("<6d", data, 500, 7, 8, 9, 10, i, i+1)
            struct.pack_into("<H", data, len(data)-2, sum(data[:-2]) % 65536)
            packets.append(bytes(data))
        with patch.object(record, "IP", "recorder-offline-test"), patch.object(record, "mark"), \
                patch.object(record.socket, "create_connection") as connect:
            connect.return_value.__enter__.return_value.makefile.return_value = BytesIO(b"".join(packets))
            with closing(record.robot_samples(share_feedback=True)) as samples:
                self.assertEqual(next(samples)["frame"], 0)
                with feedback_socket(record.IP) as local, local.makefile("rb") as stream:
                    row = next(samples)
                    self.assertEqual(record.read_packet(stream), packets[1][:-2])
                    self.assertEqual(row["wrench_raw"], (1, 2, 3, 4, 1, 1))
                    self.assertEqual(row["wrench_reference"], (7, 8, 9, 10, 1, 2))
                self.assertEqual(next(samples)["frame"], 2)
            self.assertEqual(connect.call_count, 1)
            with relay(record.IP):
                with self.assertRaises(OSError):
                    next(record.robot_samples(share_feedback=True))
            self.assertEqual(connect.call_count, 1)

    def test_interrupt_preserves_manifest_and_stops_sources(self):
        closed = threading.Event()
        def source():
            try:
                while True:
                    threading.Event().wait(.002)
                    yield {"timestamp": time.monotonic_ns()}
            finally:
                closed.set()
        with tempfile.TemporaryDirectory() as tmp, patch.object(record.time, "sleep", side_effect=KeyboardInterrupt):
            folder = Path(tmp) / "partial"
            self.assertFalse(record.record(folder, {"robot": source()}, 60))
            data = json.loads((folder / "manifest.json").read_text())
            self.assertTrue(data["interrupted"])
            self.assertTrue(closed.is_set())
            self.assertIn("robot", data["streams"])

    def test_slow_feedback_reader_does_not_stop_recording(self):
        count = 1500
        packets = b"".join(packet(i % 256) for i in range(count))
        with patch.object(record, "IP", "recorder-slow-test"), patch.object(record, "mark"), \
                patch.object(record.socket, "create_connection") as connect:
            connect.return_value.__enter__.return_value.makefile.return_value = BytesIO(packets)
            with closing(record.robot_samples(share_feedback=True)) as samples:
                self.assertEqual(next(samples)["frame"], 0)
                with feedback_socket(record.IP):
                    # No consumer reads: the relay must drop it without losing the upstream rows.
                    frames = [next(samples)["frame"] for _ in range(count-1)]
            self.assertEqual(frames, [i % 256 for i in range(1, count)])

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
                patch.object(record.gripper, "read", return_value=record.gripper.State(0, 5, 4, 77)):
            state = next(record.gripper_samples())["gripper_state"]
            self.assertIsNone(state["opening_mm"])
            self.assertEqual(state["current_raw"], 77)
        with tempfile.TemporaryDirectory() as directory, patch.object(record.gripper, "write") as write:
            folder = Path(directory)/"test"
            with self.assertRaisesRegex(ValueError, "力码"):
                record.record(folder, {}, held_force_code=255)
            self.assertFalse(folder.exists())
            record.record(folder, {}, held_force_code=128)
            self.assertEqual(json.loads((folder/"manifest.json").read_text())["operator_reported_grip_force_code"],128)
            write.assert_not_called()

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
