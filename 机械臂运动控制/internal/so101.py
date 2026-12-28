"""Hiwonder SO-101 leader. Read-only register access; never configure motors."""
from contextlib import contextmanager
from dataclasses import dataclass
import json
from pathlib import Path
from time import monotonic

import scservo_sdk as sdk

from internal.so101_fk import tcp_pose
from internal.servo_joint import wrap

PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C4C125593-if00"
CALIBRATION = (Path.home() / ".cache/huggingface/lerobot/calibration/teleoperators"
               / "so_leader/my_awesome_leader_arm.json")
NAMES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
IDS = tuple(range(1, 7))


def load_calibration(path=CALIBRATION):
    data = json.loads(path.read_text())
    calibration = []
    for motor, name in zip(IDS, NAMES):
        entry = data[name]
        fields = ("id", "drive_mode", "homing_offset", "range_min", "range_max")
        if (any(type(entry[k]) is not int for k in fields)
                or entry["id"] != motor or entry["drive_mode"] != 0
                or not 0 <= entry["range_min"] < entry["range_max"] <= 4095
                or abs(entry["homing_offset"]) > 2047):
            raise ValueError(f"J{motor} 标定参数无效")
        calibration.append((entry["homing_offset"], entry["range_min"], entry["range_max"]))
    return tuple(calibration)


def checked(reply, motor, size):
    values, result, error = reply
    if result != sdk.COMM_SUCCESS or error or len(values) != size:
        raise OSError(f"J{motor} 读取失败，通信码 {result}，舵机状态 {error}，收到 {len(values)} 字节")
    return int.from_bytes(values, "little")


def verify(port, bus, calibration):
    for motor, expected in zip(IDS, calibration):
        def register(address, size=2):
            return checked(bus.readTxRx(port, motor, address, size), motor, size)
        if register(3) != 777:
            raise ValueError(f"J{motor} 型号寄存器不匹配")
        offset = sdk.SCS_TOHOST(register(31), 11)
        if (offset, register(9), register(11)) != expected:
            raise ValueError(f"J{motor} 零偏或行程与标定文件不符，未改写设备")
        if register(40, 1) != 0:
            raise ValueError(f"J{motor} 力矩已开启，请勿强行掰动主臂")


def positions(port, bus):
    # GroupSyncRead drops per-motor error flags. Check each reply explicitly.
    result = bus.syncReadTx(port, 56, 2, IDS, len(IDS))
    if result != sdk.COMM_SUCCESS:
        raise OSError(f"同步读取请求失败，通信码 {result}")
    return tuple(checked(bus.readRx(port, motor, 2), motor, 2) for motor in IDS)


@dataclass(frozen=True)
class Sample:
    stamp: float
    raw: tuple
    degrees: tuple
    xyz: tuple
    opening: float  # 0..1, larger means more open
    tcp_yaw: float | None
    tilt: float


class Decoder:
    def __init__(self, calibration, reverse_trigger=False):
        self.calibration = calibration
        self.reverse_trigger = reverse_trigger
        self.previous = None
        self.roll = 0.
        self.yaw = None

    def decode(self, raw):
        if len(raw) != 6 or any(type(x) is not int or not 0 <= x < 4096 for x in raw):
            raise ValueError("编码器读数无效")
        stamp = monotonic()
        # Present_Position already includes the motor's stored homing offset.
        angles = [(p - (lo + hi) / 2) * 360 / 4095
                  for p, (_, lo, hi) in zip(raw[:5], self.calibration)]
        if self.previous is None:
            self.roll = angles[4]
        else:
            step = (raw[4] - self.previous + 2048) % 4096 - 2048
            if abs(step) == 2048:
                raise ValueError("J5 跨越半圈，方向不明确")
            self.roll += step * 360 / 4096
        angles[4] = self.roll
        self.previous = raw[4]
        _, lo, hi = self.calibration[5]
        opening = min(1., max(0., (raw[5] - lo) / (hi - lo)))
        if self.reverse_trigger:
            opening = 1. - opening
        xyz, yaw, tilt = tcp_pose(angles)
        if yaw is not None and self.yaw is not None:
            yaw = self.yaw + wrap(yaw - self.yaw)
        self.yaw = yaw
        return Sample(stamp, raw, tuple(angles), xyz, opening, yaw, tilt)


@contextmanager
def leader(calibration):
    port = sdk.PortHandler(PORT)
    bus = sdk.PacketHandler(0)
    if not port.openPort():
        raise OSError(f"无法打开 {PORT}")
    try:
        port.ser.exclusive = True
        port.ser.write_timeout = 0.05
        verify(port, bus, calibration)
        yield port, bus
    finally:
        port.closePort()
