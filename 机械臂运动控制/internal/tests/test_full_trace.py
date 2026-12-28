"""Full session logs use bounded background IO, and replay never accesses devices."""
from contextlib import redirect_stdout
import csv
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
from time import monotonic, sleep
import unittest
from unittest.mock import patch

from internal.teleop_trace import Trace, replay


class FullTraceTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)

    def test_full_normal_session_and_dynamic_fields(self):
        trace = Trace(full=True)
        now = monotonic()
        trace.origin = dict(kind="origin", t_s=now-10, base=(0., 0., 0.), base_rz=0.)
        for seq in range(1, 2201):
            trace.add("command", now-10+seq*.004, issued_s=now-10+seq*.004-.002,
                      seq=seq, cmd=(seq*.001, 0., 0.))
            if seq % 50 == 0:
                trace.add("feedback", now-10+seq*.004+.001, seq=seq,
                          actual=(seq*.001, 0., 0.), path_mm=0.)
                sleep(.001)
        trace.add("kinematics", now, ik_ms=1., fk_ms=2., check_ms=3., status="ok")
        path = trace.save("松键", self.folder, failed=False)
        self.assertFalse(trace._writer.is_alive())
        self.assertEqual(len(trace.events), 1536)
        self.assertIsNone(trace.write_error)
        with path.open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(sum(r["kind"] == "command" for r in rows), 2200)
        self.assertFalse(any(r["kind"] == "fault" for r in rows))
        self.assertEqual(rows[-1]["full"], "1")
        self.assertEqual(rows[-2]["check_ms"], "3.0")
        with redirect_stdout(StringIO()) as output:
            compared = replay(path)
        self.assertEqual(compared, [(0., 0.)]*44)
        self.assertIn("完整会话", output.getvalue())

    def test_full_fault_keeps_initial_failure(self):
        trace = Trace(full=True)
        now = monotonic()
        trace.add("command", now, issued_s=now-.001, seq=1, cmd=(0., 0., 0.))
        trace.fault("主臂 J2 越界")
        path = trace.save("退出时另一个错误", self.folder)
        with path.open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(next(r["reason"] for r in rows if r["kind"] == "fault"), "主臂 J2 越界")
        self.assertEqual(rows[-1]["full"], "1")

    def test_writer_error_falls_back_to_ring(self):
        with patch("internal.teleop_trace.TemporaryFile", side_effect=OSError("磁盘已满")):
            trace = Trace(full=True)
            trace._writer.join(1)
        now = monotonic()
        trace.add("feedback", now, seq=0, actual=(0., 0., 0.), path_mm=0.)
        with redirect_stdout(StringIO()) as output:
            path = trace.save("原始错误", self.folder)
            compared = replay(path)
        self.assertIn("磁盘已满", output.getvalue())
        self.assertIn("记录不完整", output.getvalue())
        self.assertEqual(compared, [(0., 0.)])
        with path.open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(rows[-1]["full"], "0")
        self.assertEqual(next(r["reason"] for r in rows if r["kind"] == "fault"), "原始错误")

    def test_queue_overflow_never_blocks_producer(self):
        entered = threading.Event()
        release = threading.Event()

        def paused_writer(trace):
            entered.set()
            release.wait(2)

        with patch.object(Trace, "_write", paused_writer):
            trace = Trace(full=True)
            self.assertTrue(entered.wait(1))
            began = monotonic()
            for i in range(2200):
                trace.add("leader", began, sample=i)
            self.assertEqual(trace._queue.qsize(), 2048)
            self.assertEqual(len(trace.events), 1536)
            self.assertIn("队列已满", trace.write_error)
            self.assertLess(monotonic()-began, .5)
            release.set()
            with redirect_stdout(StringIO()):
                path = trace.save("正常松键", self.folder, failed=False)
        with path.open() as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(sum(r["kind"] == "leader" for r in rows), 1536)
        self.assertEqual(rows[-1]["full"], "0")
