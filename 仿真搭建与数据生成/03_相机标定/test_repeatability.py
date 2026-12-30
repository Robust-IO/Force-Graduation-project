"""Offline only. No controller, USB device or serial port is opened."""

from contextlib import nullcontext
import json
from pathlib import Path
import struct
import tempfile
import time
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

import repeatability as r
from calibration_core import CAMERAS, tcp_transform
from internal.tests.test_control import packet
from internal import servo_joint

A = ((-455.0, 17.0, 356.0, 180.0, 0.0, 136.0), (0.0,) * 6)
B = ((-450.0, 17.0, 358.0, -175.0, 2.0, 136.0), (1.0, 0.0, 0.4, 1.0, 0.4, 0.0))
FORCE = (0.0, 6.0, -32.0, 0.08, 0.36, 0.36)


def state(point, index=1):
    tcp, q = point
    data = bytearray(packet(index, tcp[:3], orientation=tcp[3:]))
    struct.pack_into("<6d", data, 16, *q)
    struct.pack_into("<6d", data, 452, *FORCE)
    struct.pack_into("<6d", data, 500, 0.0, 6.0, -40.0, 0.09, 0.44, -0.04)
    data[548] = 1
    return data[:-2]


class Kinematics:
    """Invertible affine test double for the RPC checks, including equivalent Euler representations."""

    def GetSoftwareVersion(self):
        return [0, "FR5-V1-002(V6.0)", "v3.9.3"]

    def GetJointSoftLimitDeg(self, flag):
        return [0] + [-170.0, 170.0] * 6

    def GetInverseKinRef(self, _mode, pose, _ref):
        assert abs(pose[3]) <= 180.0
        return [0] + [
            (r.reset.difference(v, base) if i >= 3 else v - base) / 5
            for i, (v, base) in enumerate(zip(pose, A[0]))
        ]

    def GetForwardKin(self, q):
        return [0] + [
            r.reset.wrap(v * 5 + base) if i >= 3 else v * 5 + base for i, (v, base) in enumerate(zip(q, A[0]))
        ]


def group(stamp, number):
    return {
        key: {
            "host_monotonic_ns": stamp,
            "host_unix_ns": stamp + 15000000,
            "device_timestamp_ms": stamp / 1e6,
            "timestamp_domain": "timestamp_domain.global_time",
            "frame_number": number,
            "pixels": np.zeros((12, 16, 3), np.uint8),
        }
        for key in CAMERAS
    }


class TestRepeatability(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.session = Path(root.name) / "ab"
        start = Path(root.name) / "start.json"
        start.write_text(json.dumps(dict(tcp=A[0], joints=A[1])))
        started = patch.object(r.reset, "START", start)
        started.start()
        self.addCleanup(started.stop)
        self.robot = Kinematics()
        self.route = r.CheckedRoute(tuple(self.robot.GetJointSoftLimitDeg(1)[1:]), (B, A))
        rpc = patch.object(
            servo_joint, "request", side_effect=lambda _c, name, *args: getattr(self.robot, name)(*args)
        )
        self.rpc = rpc.start()
        self.addCleanup(rpc.stop)
        self.proxy = patch.object(r.xmlrpc.client, "ServerProxy", return_value=nullcontext(self.robot))
        self.proxy.start()
        self.addCleanup(self.proxy.stop)

    def test_preview_is_bidirectional_and_never_arms(self):
        with (
            patch.object(r.reset, "read_start", return_value=(*B, FORCE, 1)),
            patch.object(r.reset, "execute") as execute,
            patch.object(r, "cameras") as cams,
            patch.object(self.robot, "GetSoftwareVersion", wraps=self.robot.GetSoftwareVersion) as calls,
        ):
            r.run(False, self.session)
            self.assertEqual(calls.call_count, 2)
            execute.assert_not_called()
            cams.assert_not_called()
            self.assertFalse(self.session.exists())
        with (
            patch.object(r.sys.stdin, "isatty", return_value=False),
            patch.object(r.reset, "read_start") as read,
        ):
            with self.assertRaisesRegex(ValueError, "交互"):
                r.run(True, self.session)
            read.assert_not_called()
        with self.assertRaisesRegex(ValueError, "重合"):
            r.endpoints(A)
        with self.assertRaisesRegex(RuntimeError, "关节构型"):
            r.precheck({"A": A, "B": (B[0], A[1])})

    def test_continuous_tilt_and_time_limits(self):
        with self.assertRaisesRegex(ValueError, "Rx"):
            r.reset.continuous_target(A[0], B[0])
        for origin, goal in [(A, B), (B, A)]:
            result, seconds = r.plan_leg(origin, goal, self.robot)
            self.assertAlmostEqual(abs(result[3] - origin[0][3]), 5.0)
            self.assertGreaterEqual(seconds, 1.5 * 7 / r.ANGULAR_DEG_S)
        self.assertAlmostEqual(
            r.reset.continuous_target(
                (*A[0][:3], -180.0, 0.0, 136.0), (*A[0][:3], 170.0, 0.0, 136.0), tilt_return=True
            )[3],
            -190.0,
        )
        with self.assertRaisesRegex(ValueError, "Rx"):
            r.reset.continuous_target(A[0], (*B[0][:3], -118.0, 0.0, 136.0), tilt_return=True)
        with (
            patch.object(r.reset, "read_start", return_value=(*B, FORCE, 0)),
            patch.object(r.reset, "execute") as execute,
            patch.object(r.reset, "reset_live") as close,
        ):
            r.move("B", "A", dict(A=A, B=B), self.route)
            execute.assert_called_once()
            close.assert_not_called()
            with self.assertRaisesRegex(RuntimeError, "偏离"):
                r.move("A", "B", dict(A=A, B=B), self.route)
            execute.assert_called_once()

    def test_delayed_fk_only_during_preparation_and_verified_reverse(self):
        original = self.robot.GetForwardKin
        waited = []

        def slow_fk(q):
            if not waited and abs(q[0] - 0.5) < 0.01:
                time.sleep(0.012)
                waited.append(True)
            return original(q)

        with (
            patch.object(self.robot, "GetForwardKin", side_effect=slow_fk),
            patch.object(servo_joint, "call") as send,
        ):
            route = r.prepare(B, A, r.precheck(dict(A=A, B=B)))
            self.assertTrue(waited)
            send.assert_not_called()
        self.assertEqual(len(route.steps), 439)
        for src, dst, first in [("A", "B", A), ("B", "A", B)]:
            with (
                patch.object(r.reset, "read_start", return_value=(*first, FORCE, 0)),
                patch.object(r.reset, "execute") as execute,
            ):
                r.move(src, dst, dict(A=A, B=B), route)
            ready = execute.call_args.kwargs["prepared"]
            self.assertEqual(ready.steps[101:], route.steps if src == "B" else route.steps[::-1])
            self.assertEqual(len(ready.steps), len(route.steps) + 101)
            path = servo_joint.JointPath(None, *first)
            self.rpc.reset_mock()
            with patch.object(servo_joint, "call") as tx:
                for pose, q in ready.steps:
                    path.send_verified(q, 0.008, lambda: None, time.monotonic() + 0.008)
                self.assertEqual(tx.call_count, len(ready.steps))
                self.rpc.assert_not_called()
            np.testing.assert_allclose(path.q, dict(A=A, B=B)[dst][1], atol=1e-8)

    def test_failed_precompute_deadline_and_config_change_reject_motion(self):
        with (
            patch.object(self.robot, "GetForwardKin", return_value=[0, *A[0]]),
            patch.object(servo_joint, "call") as send,
        ):
            with self.assertRaisesRegex(RuntimeError, "正解回算"):
                r.prepare(B, A, 3.5)
            send.assert_not_called()
        path = servo_joint.JointPath(None, *A)
        with patch.object(servo_joint, "call") as send:
            with self.assertRaises(TimeoutError):
                path.send_verified(A[1], 0.008, lambda: None, time.monotonic() - 0.001)
            with self.assertRaisesRegex(RuntimeError, "跳变"):
                path.send_verified(B[1], 0.008, lambda: None, time.monotonic() + 1)
            with self.assertRaisesRegex(RuntimeError, "取消"):
                path.send_verified(
                    A[1], 0.008, MagicMock(side_effect=RuntimeError("取消")), time.monotonic() + 1
                )
            send.assert_not_called()
        changed = r.CheckedRoute((-90.0, 90.0) * 6, (B, A))
        with (
            patch.object(r.reset, "snapshot", return_value=(*B, FORCE, 0)),
            patch.object(r.reset, "feedback_socket"),
            patch.object(r.reset, "call") as start,
        ):
            with self.assertRaisesRegex(RuntimeError, "软限位"):
                r.reset.execute((*B, FORCE, 0), A[0], 3.5, tilt_return=True, prepared=changed)
            start.assert_not_called()

    def test_prepared_servoj_loop_uses_no_online_kinematics(self):
        near = ((-454.0, 17.0, 356.0, 180.0, 0.0, 136.0), (0.2, 0.0, 0.0, 0.0, 0.0, 0.0))
        start = (*near, FORCE, 0)
        route = r.prepare(near, A, 0.8)
        sent = []
        count = 0

        def sample(stream):
            nonlocal count
            time.sleep(0.009)
            count += 1
            return state(route.steps[max(0, len(sent) - 1)], count)

        def transmit(conn, name, q, *args):
            self.assertEqual(name, "ServoJ")
            sent.append(tuple(q))

        def lifecycle(conn, method):
            if method == "ServoMoveStart":
                self.rpc.reset_mock()

        with (
            patch.object(r.reset, "feedback_socket"),
            patch.object(r.reset, "snapshot", return_value=start),
            patch.object(r.reset, "read_packet", side_effect=sample),
            patch.object(r.reset, "call", side_effect=lifecycle) as life,
            patch.object(servo_joint, "call", side_effect=transmit),
        ):
            r.reset.execute(start, A[0], 0.8, tilt_return=True, prepared=route)
        self.assertEqual([c.args[1] for c in life.call_args_list], ["ServoMoveStart", "ServoMoveEnd"])
        self.assertEqual(sent, [q for p, q in route.steps])
        self.rpc.assert_not_called()

    def test_servo_interrupt_always_closes_without_another_target(self):
        current = (*B, FORCE, 0)
        with (
            patch.object(r.reset, "feedback_socket"),
            patch.object(r.reset, "snapshot", return_value=current),
            patch.object(r.reset, "read_packet", side_effect=lambda _: (time.sleep(0.01), state(B))[1]),
            patch.object(r.reset, "JointPath") as path,
            patch.object(r.reset, "call") as send,
            patch.object(r.reset.gripper, "connect") as gripper,
        ):
            path.return_value.send.side_effect = KeyboardInterrupt
            with self.assertRaises(KeyboardInterrupt):
                r.reset.execute(current, A[0], 4.0, tilt_return=True)
            self.assertEqual([c.args[1] for c in send.call_args_list], ["ServoMoveStart", "ServoMoveEnd"])
            gripper.assert_not_called()

    def test_snapshot_drain_and_fresh_stationary_feedback(self):
        i = 0

        def feed(_):
            nonlocal i
            i = (i + 1) % 256
            time.sleep(0.009)
            return state(B, i)

        def take(_):
            time.sleep(0.025)
            return group(time.monotonic_ns(), i)

        with (
            patch("calibration_capture.feedback_socket"),
            patch("calibration_capture.read_packet", side_effect=feed),
            patch.object(r, "frames", side_effect=take),
            patch.object(r, "detect", return_value=None),
        ):
            robot, images, window = r.snapshot({}, B)
        self.assertGreater(len(window), 20)
        self.assertAlmostEqual(robot["wrench_reference"][5], -0.04)
        self.assertEqual(robot["wrench_raw"][4], robot["wrench_raw"][5])
        self.assertLess(window[0]["host_monotonic_ns"], images["camera_0"]["host_monotonic_ns"])
        self.assertGreaterEqual(window[-1]["host_monotonic_ns"], images["camera_0"]["host_monotonic_ns"])
        self.assertGreater(images["camera_1"]["frame_number"], images["camera_1"]["previous_frame_number"])

    def test_reject_unavailable_or_old_or_frozen_cameras(self):
        first = group(1_000_000_000, 12)
        for key, value in [
            ("frame_number", 12),
            ("device_timestamp_ms", 1001.0),
            ("timestamp_domain", "hardware"),
            ("host_unix_ns", 2_300_000_000),
            ("host_monotonic_ns", 1_800_000_000),
        ]:
            new = group(1_550_000_000, 28)
            r.check_frames(first, new)
            new["camera_1"][key] = value
            with self.assertRaises(ValueError):
                r.check_frames(first, new)
        with self.assertRaisesRegex(ValueError, "三路"):
            r.check_frames(first, {})
        bad = MagicMock()
        bad.wait_for_frames.return_value.get_color_frame.return_value = None
        with self.assertRaisesRegex(RuntimeError, "缺少"):
            r.frames({"camera_0": bad})

    def test_invalid_feedback_is_never_a_stationary_photo(self):
        for offset in (5, 15, 548, 549, 550, 559, 771):
            data = state(B)
            data[offset] ^= 1
            with self.assertRaises(RuntimeError):
                r.StillHistory.decode_row(data, 0)
        with self.assertRaisesRegex(RuntimeError, "偏离"):
            r.require_endpoint((A[0], B[1]), A)

    def test_interactive_visits_reject_queued_or_duplicate_commands(self):
        def shot(_pipes, point):
            images = group(1_500_000_000, 24)
            for item in images.values():
                item.update(board_stable=False, observation=None)
            robot = r.StillHistory.decode_row(state(point), 0)
            return robot, images, [robot]

        with (
            patch.object(r, "snapshot", side_effect=shot),
            patch.object(r, "move") as motion,
            patch.object(r, "next_command", side_effect=["", "AB", "B", "S", "A", "A", "B", "A", "Q"]),
            patch.object(r, "frames", return_value=group(0, 0)),
        ):
            r.session(self.session, dict(A=A, B=B), {}, {}, self.route)
        self.assertEqual([c.args[:2] for c in motion.call_args_list], [("B", "A"), ("A", "B"), ("B", "A")])
        rows = [json.loads(f.read_text()) for f in sorted(self.session.glob("sample_*/sample.json"))]
        self.assertEqual(
            [(x["endpoint"], x["visit"]) for x in rows], [("B", 0), ("B", 0), ("A", 0), ("B", 1), ("A", 1)]
        )
        self.assertEqual(len(list(self.session.glob("sample_*/*.png"))), 15)
        self.assertEqual(json.loads((self.session / "session_end.json").read_text())["state"], "closed")
        for x in rows:
            self.assertEqual(x["target_tcp_mm_deg"], list(A[0] if x["endpoint"] == "A" else B[0]))
        with self.assertRaises(FileExistsError):
            r.session(self.session, dict(A=A, B=B), {}, {}, self.route)

    def test_motion_interruption_preserves_baseline_and_prevents_return(self):
        data = group(1_500_000_000, 24)
        for item in data.values():
            item.update(observation=None, board_stable=False)
        with (
            patch.object(r, "snapshot", return_value=({"T_base_tool": tcp_transform(B[0]).tolist()}, data, [])),
            patch.object(r, "next_command", side_effect=["A", "B"]),
            patch.object(r, "frames"),
            patch.object(r, "move", side_effect=TimeoutError("feedback lost")) as motion,
        ):
            with self.assertRaises(TimeoutError):
                r.session(self.session, dict(A=A, B=B), {}, {}, self.route)
            motion.assert_called_once()
        end = json.loads((self.session / "session_end.json").read_text())
        self.assertEqual(end["state"], "interrupted")
        self.assertEqual(end["samples"], ["sample_0000"])
        self.assertEqual(end["failure"]["phase"], "move_B_to_A")
        self.assertEqual(end["failure"]["type"], "TimeoutError")

    def test_failed_file_does_not_publish_half_an_episode(self):
        self.session.mkdir()
        with patch.object(r.cv2, "imwrite", side_effect=[True, False]):
            with self.assertRaises(OSError):
                r.save_shot(self.session, [], "B", 0, B, ({}, group(100, 1), []))
        self.assertFalse(list(self.session.iterdir()))
