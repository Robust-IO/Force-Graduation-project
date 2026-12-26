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

    def test_motion_states(self):
        running = packet(4, program=2)
        self.assertFalse(rc.feedback(running, moving=True)[1])
        with self.assertRaisesRegex(RuntimeError, "发令前.*program_state=2"):
            rc.feedback(running)
        with self.assertRaisesRegex(RuntimeError, "伺服中.*program_state=3"):
            rc.feedback(packet(5, program=3), moving=True)

    def test_preflight(self):
        for offset in (549, 559, 564, 565, 15, 771, 550, 555):
            bad = bytearray(packet(1))
            bad[offset] ^= 1
            bad[-2:] = struct.pack("<H", sum(bad[:-2]) % 65536)
            with self.assertRaises(RuntimeError):
                rc.preflight(BytesIO(bad + packet(2)))

    def test_status_diagnostics(self):
        for offset, name in [(5, "program_state"), (6, "robot_state"), (15, "robot_mode"),
                             (550, "motion_done"), (771, "rbtEnableState")]:
            bad = bytearray(packet(3))
            bad[offset] = 4
            for moving in (True,False):
                with self.assertRaisesRegex(RuntimeError, f"帧 3.*{name}=4"):
                    rc.feedback(bad, moving=moving)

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
                rc.move_gripper(-1, threading.Event(), rc.IP)
            write.assert_not_called()
            read.side_effect = [state, state, gripper.State(0xf9, 134, 0)]
            self.feed(packet(1) + packet(2))
            rc.move_gripper(-1, threading.Event(), rc.IP)
            write.assert_called_once_with(port, 9, 134 << 8, 0x1010)


if __name__ == "__main__":
    unittest.main()
