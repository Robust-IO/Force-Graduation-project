"""Jodell EPG40-050, Modbus RTU station 9. Opening the port never enables motion."""
from contextlib import contextmanager
from dataclasses import dataclass
import errno
import struct
import time

PORT = "/dev/serial/by-id/usb-FTDI_FT231X_USB_UART_D30JJBJZ-if00-port0"

SPEED = 16
OPEN_FORCE = 16
CLOSE_FORCE = 250
# Explicit keyboard trials only. These are drive codes, not calibrated force in N.
TRIAL_FORCES = (32, 48, 64, 96, 128, 192, 224, 250)


def motion_word(force):
    # EPG 0x03EA: force in the high byte, speed in the low byte.
    if type(force) is not int or force not in (OPEN_FORCE, CLOSE_FORCE, *TRIAL_FORCES):
        raise ValueError("夹爪力参数不在允许范围内")
    return (force << 8) | SPEED


@contextmanager
def connect():
    # Arm-only calibration runs in the camera environment without a serial driver.
    import serial

    # The dashboard and controller take turns, never interleave RTU transactions.
    deadline = time.monotonic() + 0.25
    while True:
        try:
            port = serial.Serial(PORT, 115200, timeout=0.12, write_timeout=0.12, exclusive=True)
            break
        except serial.SerialException as exc:
            if exc.errno != errno.EAGAIN or time.monotonic() >= deadline:
                raise
            time.sleep(0.01)
    with port:
        yield port


def crc16(data):
    crc = 0xffff
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xa001 if crc & 1 else 0)
    return crc.to_bytes(2, "little")


def exchange(port, request, length):
    time.sleep(0.002)
    packet = request + crc16(request)
    if port.write(packet) != len(packet):
        raise OSError("夹爪请求写入不完整")
    reply = port.read(length)
    if len(reply) != length or reply[:2] != request[:2] or crc16(reply[:-2]) != reply[-2:]:
        raise OSError(f"夹爪响应超时或校验失败 {reply.hex()}")
    return reply[:-2]


@dataclass(frozen=True)
class State:
    status: int
    position: int
    fault: int
    current_raw: int = 0

    @property
    def ready(self):
        return self.status & 0x31 == 0x31 and not self.fault

    @property
    def moving(self):
        return bool(self.status & 8) and self.status >> 6 == 0

    @property
    def opening(self):
        return (255 - self.position) * 40 / 255

    def display(self):
        raw = f"位置码 {self.position}/255"
        if self.fault:
            return "Error", f"故障 0x{self.fault:02x}   {raw}"
        if not self.ready:
            return "Warning", f"未完成使能，开度未知   {raw}"
        return "OK", f"gCU {self.current_raw} · {self.opening:.2f} mm ({self.opening * 2.5:.1f}%) · {raw}"


def read(port):
    reply = exchange(port, bytes.fromhex("09 04 07 d0 00 03"), 11)
    if reply[2] != 6:
        raise OSError("夹爪响应长度错误")
    return State(*reply[4:8])


def write(port, *words):
    header = struct.pack(">BBHH", 9, 16, 1000, len(words))
    request = header + struct.pack(f">B{len(words)}H", len(words) * 2, *words)
    if exchange(port, request, 8) != header:
        raise OSError("夹爪写入回执错误，禁止自动重试")
