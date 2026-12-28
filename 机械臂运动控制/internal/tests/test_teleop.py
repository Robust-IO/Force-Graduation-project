"""No real serial port or FR5. Exercise the installed SDK over an in-memory leader."""
import time
from dataclasses import replace
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from internal import so101
from internal.teleop_mapping import COARSE, FINE, Mapping
from teleop_control import Preview

CAL = ((-389,738,3278),(831,856,3249),(-116,864,3053),
       (-84,956,3123),(-999,0,4095),(-232,1127,2287))
RAW = (2011, 855, 3053, 2825, 2123, 1176)
START = (-410., -144., 360., 180., 0., 142.)


class Serial:
    def __init__(self):
        self.responses = bytearray()
        self.closed = False
        self.bad_id = None

    def reset_input_buffer(self):
        self.responses.clear()

    def flush(self):
        pass

    def close(self):
        self.closed = True

    def write(self, packet):
        assert packet[:2] == [255, 255] and sum(packet[2:]) % 256 == 255
        motor, op, addr, size = packet[2], packet[4], packet[5], packet[6]
        assert op in (2, 130), "attempt to send non-read instruction"
        if op == 130:
            assert motor == 254 and addr == 56 and packet[7:-1] == list(range(1,7))
        for idx in ([motor] if op == 2 else packet[7:-1]):
            offset, lo, hi = CAL[idx-1]
            word = abs(offset) | (2048 if offset < 0 else 0)
            value = {3:777, 9:lo, 11:hi, 31:word, 40:0, 56:RAW[idx-1]}[addr]
            body = bytes([idx, size+2, int(idx == self.bad_id)]) + value.to_bytes(size,'little')
            self.responses.extend(b'\xff\xff' + body + bytes([~sum(body) & 255]))
        return len(packet)

    def read(self, n):
        data = self.responses[:n]
        del self.responses[:n]
        return bytes(data)


def sample(x=0., roll=0., opening=1.):
    return so101.Sample(time.monotonic(), RAW, (0.,0.,0.,0.,roll), (x,0.,0.), opening, roll, 0.)


def feed_samples(session, mapping, *samples):
    # Timestamp synthetic encoder frames at the 100 Hz acquisition cadence.
    with patch("internal.teleop_live.monotonic") as clock:
        for frame in samples:
            clock.return_value = session.latest.stamp + .01
            session.feed(replace(frame, stamp=clock.return_value), mapping)


class LeaderTests(unittest.TestCase):
    def test_read_only(self):
        device = Serial()
        with patch("serial.Serial", return_value=device):
            with so101.leader(CAL) as link:
                self.assertEqual(so101.positions(*link), RAW)
                device.bad_id = 5
                with self.assertRaisesRegex(OSError, "J5"):
                    so101.positions(*link)
        self.assertTrue(device.closed)

    def test_wrong_calibration(self):
        device = Serial()
        with patch("serial.Serial", return_value=device):
            with self.assertRaisesRegex(ValueError, "J1"):
                with so101.leader(((0,0,4095), *CAL[1:])):
                    self.fail("unexpectedly accepted incorrect profile")
        self.assertTrue(device.closed)

    def test_roll_trigger(self):
        decoder = so101.Decoder(CAL)
        a = decoder.decode((*RAW[:4],4095,1127))
        b = decoder.decode((*RAW[:4],0,2287))
        c = decoder.decode((*RAW[:4],4095,2287))
        self.assertAlmostEqual(b.degrees[4] - a.degrees[4],360/4096)
        self.assertEqual(c.degrees[4], a.degrees[4])
        self.assertEqual(a.xyz, b.xyz)
        self.assertAlmostEqual(b.tcp_yaw - a.tcp_yaw,360/4096)
        self.assertEqual((a.opening, b.opening), (0,1))
        self.assertEqual(so101.Decoder(CAL,True).decode((*RAW[:5],1127)).opening, 1.)
        with self.assertRaises(ValueError):
            decoder.decode((*RAW[:5],4096))

    def test_tcp_unwrap_and_trigger(self):
        decoder = so101.Decoder(CAL)
        a = decoder.decode((2008,2052,1958,3063,2048,1127))
        b = decoder.decode((2008,2052,1958,3063,2120,1127))
        c = decoder.decode((2008,2052,1958,3063,2120,2287))
        self.assertTrue(a.tcp_yaw < 180 < b.tcp_yaw)
        self.assertAlmostEqual(b.tcp_yaw-a.tcp_yaw, 72*360/4096, places=6)
        self.assertEqual(b.tcp_yaw,c.tcp_yaw)
        self.assertEqual(b.xyz,c.xyz)
        self.assertEqual(c.opening,1.)
        m = Mapping(START)
        m.engage(a)
        m.update(b)
        self.assertAlmostEqual(m.yaw, 72*360/4096)
        m.toggle(b)
        m.update(a)
        self.assertAlmostEqual(m.yaw, 0.)

    def test_configurable_gears(self):
        baseline = Mapping(START)
        self.assertIs(baseline.fine, FINE)
        self.assertIs(baseline.coarse, COARSE)
        for stage, speeds in (("baseline", (5., 1.)), ("step1", (10., 2.)), ("step2", (15., 3.)), ("step3", (25., 5.))):
            m = Mapping(START, fine_scale=.2, coarse_scale=1., stage=stage)
            self.assertEqual(m.stage, stage)
            self.assertEqual((m.fine.speed, m.fine.yaw_speed), speeds)
            self.assertEqual((m.coarse.speed, m.coarse.yaw_speed), (25., 5.))
            m.engage(sample())
            m.update(sample(10, 10))
            self.assertEqual((m.xyz[0], m.yaw), (-412., 10.))
            m.toggle(sample(10, 10))
            self.assertIs(m.gear, m.coarse)
            self.assertEqual((m.xyz[0], m.yaw), (-412., 10.))
            m.update(sample(15, 15))
            self.assertEqual((m.xyz[0], m.yaw), (-417., 15.))
            m.toggle(sample(15, 15))
            self.assertIs(m.gear, m.fine)
            self.assertEqual((m.xyz[0], m.yaw), (-417., 15.))
            m.xyz = START[:3]
            m.yaw = 0.
            m.toggle(sample(15, 15), live=True)
            self.assertEqual((m.xyz, m.yaw), (START[:3], 0.))

    def test_invalid_gears(self):
        for params in ({"fine_scale": True}, {"coarse_scale": False}, {"fine_scale": 0.},
                       {"coarse_scale": -1.}, {"fine_scale": float("nan")},
                       {"coarse_scale": float("inf")}, {"fine_scale": "0.3"},
                       {"fine_scale": 2., "coarse_scale": 1.}, {"stage": "fast"}):
            with self.subTest(params=params), self.assertRaises(ValueError):
                Mapping(START, **params)

    def test_mapping_choice(self):
        for mode, expected in [("tcp",0.), ("wrist",10.)]:
            m = Mapping(START, mode=mode)
            m.engage(sample())
            m.update(replace(sample(10,10), tcp_yaw=0.))
            self.assertEqual(m.yaw,expected)
            self.assertEqual(m.xyz[0],START[0]-3)
            m.detach()
            m.engage(replace(sample(20,15),tcp_yaw=100.))
            self.assertEqual(m.yaw,expected)
        with self.assertRaises(ValueError):
            Mapping(START, mode="bad")

    def test_tilt_disengages_preview(self):
        ui = Preview(Mapping(START), CAL)
        self.addCleanup(ui.window.destroy)
        key = SimpleNamespace(keyval=ord("f"))
        invalid = replace(sample(), tcp_yaw=None, tilt=90.)
        ui.receive(sample(),None)
        ui.press(None,key)
        ui.receive(invalid,None)
        ui.refresh()
        self.assertIsNone(ui.mapping.anchor)
        ui.release(None,key)
        ui.press(None,key)
        self.assertIsNone(ui.mapping.anchor)
        ui.receive(sample(),None)
        self.assertIsNone(ui.mapping.anchor)
        legacy = Mapping(START, mode="wrist")
        legacy.engage(invalid)
        legacy.update(replace(invalid, degrees=(0.,0.,0.,0.,10.)))
        self.assertEqual(legacy.yaw,10.)

    def test_clutch_and_scale(self):
        m = Mapping(START)
        m.update(sample(100))
        self.assertEqual(m.xyz, START[:3])
        m.engage(sample(100))
        m.update(sample(150, 30))
        self.assertEqual((m.xyz[0],m.yaw),(-425,30))
        m.toggle(sample(150,30))
        self.assertEqual((m.xyz[0],m.yaw),(-425,30))
        m.update(sample(160,40))
        self.assertEqual((m.xyz[0],m.yaw),(-440,40))
        m.detach()
        m.update(sample(-100,-120))
        m.engage(sample(-100,-120))
        self.assertEqual((m.xyz[0],m.yaw),(-440,40))

    def test_default_horizontal_alignment(self):
        for mode in ("tcp", "wrist"):
            for kwargs, expected in [({}, (-3., 6., 9.)), ({"base_yaw": 0.}, (3., -6., 9.))]:
                m = Mapping(START, mode=mode, **kwargs)
                m.engage(sample())
                m.update(replace(sample(roll=15., opening=.5), xyz=(10., -20., 30.)))
                for x, x0, delta in zip(m.xyz, START, expected):
                    self.assertAlmostEqual(x - x0, delta)
                self.assertEqual((m.yaw, m.opening_mm), (15., 20.))

    def test_yaw_gain_across_gears(self):
        for mode in ("tcp", "wrist"):
            for reverse in (False, True):
                m = Mapping(START, reverse_wrist=reverse, mode=mode)
                m.engage(sample(roll=10.))
                for angle in (25., 5., 15.):
                    current = sample(roll=angle)
                    expected = (10.-angle) if reverse else (angle-10.)
                    m.update(current)
                    self.assertEqual(m.yaw, expected)
                    m.toggle(current)
                    self.assertEqual(m.yaw, expected)

    def test_yaw_and_alignment(self):
        m = Mapping(START, 90, True)
        m.toggle(None)
        m.engage(sample())
        m.update(sample(20,-100))
        self.assertAlmostEqual(m.xyz[0], START[0])
        self.assertAlmostEqual(m.xyz[1], START[1]+30)
        self.assertEqual((m.yaw,m.rz),(90,-128))
        m.update(sample(20,-99))
        self.assertEqual(m.yaw,89)

    def test_soft_takeover(self):
        m = Mapping(START)
        m.engage(sample(opening=.25))
        m.update(sample(opening=.5))
        self.assertFalse(m.grip_linked)
        self.assertEqual(m.opening_mm,40)
        m.update(sample(opening=1))
        m.update(sample(opening=.25))
        self.assertEqual(m.opening_mm,10)
        m.detach()
        m.engage(sample(opening=.8))
        m.update(sample(opening=.4))
        self.assertEqual(m.opening_mm,10)
        m.update(sample(opening=.2))
        self.assertTrue(m.grip_linked)
        self.assertEqual(m.opening_mm,8)

    def test_fault_latches_until_new_press(self):
        ui = Preview(Mapping(START), CAL)
        self.addCleanup(ui.window.destroy)
        key = SimpleNamespace(keyval=ord("f"))
        ui.receive(sample(),None)
        ui.press(None,key)
        ui.receive(sample(50),None)
        ui.refresh()
        self.assertEqual(ui.mapping.xyz[0], -425)
        ui.receive(None,"offline")
        ui.receive(sample(500),None)
        ui.press(None,key)
        self.assertIsNone(ui.mapping.anchor)
        ui.release(None,key)
        ui.press(None,key)
        self.assertEqual(ui.mapping.xyz[0],-425)
        ui.sample = so101.Sample(0., RAW, (0,)*5, (0,)*3, 0., 0., 0.)
        ui.refresh()
        self.assertIsNone(ui.mapping.anchor)
