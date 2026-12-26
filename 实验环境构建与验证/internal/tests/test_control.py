"""Synthetic FR5 and EPG responses only. No hardware commands."""
from contextlib import nullcontext
from io import BytesIO
import struct
import threading
from unittest.mock import Mock, patch
import unittest

from internal import gripper
from internal import feedback_stream
from internal import relative_control as rc
from keyboard_control import KEYS
from internal.motion_stats import MotionStats
from time import monotonic


def packet(count, xyz=(0, 0, 0), fault=0, program=1, orientation=(0, 0, 0), tool=0):
    data = bytearray(900)
    struct.pack_into("<2sBHBBiiB", data, 0, b"ZZ", count, 895, program, 1, fault, 0, 1)
    for off in (64, 112):
        struct.pack_into("<6d", data, off, *xyz, *orientation)
    struct.pack_into("<i", data, 432, tool)
    data[550] = data[771] = 1
    return data + struct.pack("<H", sum(data) % 65536)


class ControlTest(unittest.TestCase):
    def setUp(self):
        self.controller = rc.Controller()
        self.cancel = threading.Event()
        patcher = patch.object(rc, "rpc")
        self.rpc = patcher.start()
        self.addCleanup(patcher.stop)
        patcher = patch.object(rc, "feedback_socket")
        self.socket = patcher.start()
        self.addCleanup(patcher.stop)

    def feed(self, data):
        self.socket.return_value.__enter__.return_value.makefile.return_value = BytesIO(data)

    def test_local_feedback(self):
        with feedback_stream.relay("test-only") as send:
            with feedback_stream.feedback_socket("test-only") as client, client.makefile("rb") as stream:
                send(packet(255))
                send(packet(0))
                self.assertEqual(rc.preflight(stream)[1], 0)

    def test_jog(self):
        for key in "adswqe":
            delta = KEYS[key]
            axis, step = delta.axis_step()
            target = [delta.dx, delta.dy, delta.dz]
            self.feed(packet(1) + packet(2) + packet(3) + b"".join(packet(i, target) for i in range(4, 7)))
            self.controller.move(delta)
            self.rpc.assert_called_once_with(rc.IP, "StartJOG", 2, axis + 1, int(step > 0), 1., 10., 1.)
            self.rpc.reset_mock()

    def test_jog_timing(self):
        stats = MotionStats(monotonic())
        for _ in range(2):
            self.feed(packet(1) + packet(2) + b"".join(packet(i, (1, 0, 0)) for i in range(3, 6)))
            self.controller.move(KEYS["s"], stats=stats)
        self.assertEqual((stats.count, stats.distance, stats.target), (2, 2, 2))
        self.assertEqual(len(stats.intervals), 1)
        self.assertEqual(len(stats.steps), 2)
        self.assertIn("P50/95/99", stats.summary())

    def test_running_during_jog(self):
        target = (0, 0, -1)
        self.feed(packet(142) + packet(143) + packet(144, program=2)
                  + b"".join(packet(i, target, program=2) for i in range(145, 148))
                  + b"".join(packet(i, target) for i in range(148, 151)))
        self.assertIn("-1.000", self.controller.move(KEYS["e"]))
        self.rpc.assert_called_once_with(rc.IP, "StartJOG", 2, 3, 0, 1., 10., 1.)
        self.assertFalse(rc.feedback(packet(145, target, program=2), jogging=True)[1])

    def test_running_before_jog_and_pause_during_jog(self):
        self.feed(packet(1) + packet(2, program=2))
        with self.assertRaisesRegex(RuntimeError, "发令前.*program_state=2"):
            self.controller.move(KEYS["q"])
        self.rpc.assert_not_called()
        self.feed(packet(1) + packet(2) + packet(3, program=2) + packet(4, program=3))
        with self.assertRaisesRegex(RuntimeError, "点动后.*program_state=3"):
            self.controller.move(KEYS["q"])
        self.assertEqual([c.args[1] for c in self.rpc.call_args_list], ["StartJOG", "ImmStopJOG"])

    def test_refuse(self):
        for delta in [rc.Delta(), rc.Delta(1, 1), rc.Delta(float("nan")), rc.Delta(2), rc.Delta(opening=-2)]:
            with self.assertRaises(ValueError):
                self.controller.move(delta)
        self.socket.assert_not_called()
        for offset in (549, 559, 564, 565, 15, 771, 550, 555):
            bad = bytearray(packet(1))
            bad[offset] ^= 1
            bad[-2:] = struct.pack("<H", sum(bad[:-2]) % 65536)
            self.feed(bad + packet(2))
            with self.assertRaises(RuntimeError):
                self.controller.move(KEYS["a"])
        self.rpc.assert_not_called()

    def test_status_diagnostics(self):
        for offset, name in [(5, "program_state"), (6, "robot_state"), (15, "robot_mode"),
                             (550, "motion_done"), (771, "rbtEnableState")]:
            bad = bytearray(packet(3))
            bad[offset] = 4
            bad[-2:] = struct.pack("<H", sum(bad[:-2]) % 65536)
            self.feed(packet(2) + bad)
            with self.assertRaisesRegex(RuntimeError, f"发令前.*帧 3.*{name}=4"):
                self.controller.move(KEYS["d"])
            self.rpc.assert_not_called()
            self.feed(packet(1) + packet(2) + bad)
            with self.assertRaisesRegex(RuntimeError, f"点动后.*帧 3.*{name}=4"):
                self.controller.move(KEYS["d"])
            self.assertEqual([c.args[1] for c in self.rpc.call_args_list], ["StartJOG", "ImmStopJOG"])
            self.rpc.reset_mock()

    def test_stop(self):
        for bad in (b"", packet(3, fault=1), packet(3, (1, 0, 0)), packet(2)):
            self.feed(packet(1) + packet(2) + bad)
            with self.assertRaises((RuntimeError, ValueError)):
                self.controller.move(KEYS["w"])
            self.assertEqual([c.args[1] for c in self.rpc.call_args_list], ["StartJOG", "ImmStopJOG"])
            self.rpc.reset_mock()
        self.cancel.set()
        with self.assertRaises(InterruptedError):
            self.controller.move(KEYS["q"], self.cancel)
        self.rpc.assert_not_called()

    def test_response_loss(self):
        self.feed(packet(1) + packet(2))
        self.rpc.side_effect = [TimeoutError(), None]
        with self.assertRaises(TimeoutError):
            self.controller.move(KEYS["w"])
        self.assertEqual([c.args[1] for c in self.rpc.call_args_list], ["StartJOG", "ImmStopJOG"])

    def test_epg(self):
        self.assertEqual(gripper.crc16(b"123456789"), b"\x37\x4b")
        port = Mock()
        port.write.side_effect = len
        response = bytes.fromhex("09 04 06 00 31 80 00 00 00")
        port.read.return_value = response + gripper.crc16(response)
        state = gripper.read(port)
        self.assertEqual(state, gripper.State(49, 128, 0))
        self.assertEqual(rc.gripper_target(state, 1), 122)
        self.assertEqual(rc.gripper_target(state, -1), 134)
        port.read.return_value = response + b"xx"
        with self.assertRaises(OSError):
            gripper.read(port)
        with patch.object(gripper, "connect", return_value=nullcontext(port)), patch.object(
                gripper, "read") as read, patch.object(gripper, "write") as write:
            read.return_value = gripper.State(0, 0, 0)
            with self.assertRaises(RuntimeError):
                self.controller.move(KEYS["j"])
            write.assert_not_called()
            read.side_effect = [state, state, gripper.State(0xf9, 134, 0)]
            self.feed(packet(1) + packet(2))
            self.controller.move(KEYS["j"])
            write.assert_called_once_with(port, 9, 134 << 8, 0x1010)


if __name__ == "__main__":
    unittest.main()
