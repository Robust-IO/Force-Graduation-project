"""FR5 V3.9.3 real-time feedback protocol."""
import math
import struct

IP = "192.168.58.2"


def read_packet(stream):
    # FAIRINO v2.2.3_robot3.9.3 RobotStatePkg, packed little-endian.
    header = stream.read(5)
    if len(header) != 5 or header[:2] != b'ZZ':
        raise ValueError("未收到完整的 FR 帧头")
    length = int.from_bytes(header[3:5], 'little')
    body = stream.read(length)
    crc = stream.read(2)
    if length < 544 or len(body) != length or len(crc) != 2:
        raise ValueError("状态帧长度异常")
    data = header + body
    if sum(data) % 65536 != int.from_bytes(crc, 'little'):
        raise ValueError("状态帧校验失败")
    return data


def frame(stream):
    return decode(read_packet(stream))


def decode(data):
    vectors = [struct.unpack_from('<6d', data, pos) for pos in (16, 64, 452, 500)]
    if data[548] > 1 or not all(math.isfinite(x) for v in vectors for x in v):
        raise ValueError("字段异常，请核对控制器版本")
    return data[2], vectors, data[548]
