from io import BytesIO
import struct
from internal.fr5 import frame


def packet(count):
    data = bytearray(900)
    struct.pack_into('<2sBH', data, 0, b'ZZ', count, len(data) - 5)
    struct.pack_into('<d', data, 16, -30.25)
    struct.pack_into('<d', data, 64, 350)
    struct.pack_into('<12dB', data, 452, *range(12), 1)
    return data + struct.pack('<H', sum(data) % 65536)


stream = BytesIO(packet(255) + packet(0))
count, (q, tcp, raw, ref), active = frame(stream)
assert (count, q[0], tcp[0], raw[5], ref[0], ref[5], active) == (255, -30.25, 350, 5, 6, 11, 1)
assert frame(stream)[0] == 0
bad = packet(1)
bad[452] ^= 1
for invalid in (bad, packet(1)[:-1], b''):
    try:
        frame(BytesIO(invalid))
    except ValueError:
        continue
    raise AssertionError("invalid frame accepted")
