"""Local FR simulator only. No hardware, no shared dashboard connection."""
from contextlib import contextmanager
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import http.client
import math
import socket
import struct
import threading
import time
import unittest
from unittest.mock import patch
import xmlrpc.client

from internal import servo_control as sc
from internal.motion_stats import MotionStats
from internal.fr5_prediction import joints
from .test_control import packet


@contextmanager
def simulator(hold, failure=None, axis=0):
    calls = []
    teleop = failure in ("teleop", "force_trip", "no_ft")
    origin = (-410., -144., 360.) if teleop else (200., -50., 400.)
    joint = teleop or failure in ("joint", "jump")
    initial_yaw = 179.95 if joint or failure == "boundary" else -20.
    initial_q = joints(origin, initial_yaw) if teleop else (0.,)*6
    position = (*sc.ZERO, 0.)
    history = deque()
    stopped = threading.Event()
    done = threading.Event()
    cls = http.client.HTTPConnection

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        disable_nagle_algorithm = True

        def do_POST(self):
            nonlocal position
            args, method = xmlrpc.client.loads(self.rfile.read(int(self.headers["Content-Length"])))
            calls.append((method, args, self.client_address))
            result = 7 if failure == method else 0
            if method == "GetSoftwareVersion":
                result = [0, "FR5-V1-002(V6.0)", "v3.9.3"]
            elif method == "GetJointSoftLimitDeg":
                result = [0]+[-175.,175.]*6
            elif method == "GetInverseKinRef":
                yaw = (args[1][5]-initial_yaw+180)%360-180
                xyz = [(x-y)/10 for x,y in zip(args[1], origin)] if teleop else [0.]*3
                offsets = (*xyz, 0., 0., -yaw if failure != "jump" or not yaw else 90.)
                result = [0, *(a+b for a,b in zip(initial_q, offsets))]
            elif method == "GetForwardKin":
                xyz = [x+10*(q-q0) for x,q,q0 in zip(origin,args[0],initial_q)] if teleop else origin
                result = [0,*xyz,180.,0.,(initial_yaw-args[0][5]+initial_q[5]+180)%360-180]
            elif method == "ServoJ":
                position = (*(10*(q-q0) for q,q0 in zip(args[0][:3],initial_q)), initial_q[5]-args[0][5])
                if not teleop and position[3] >= .2:
                    hold.update(0,0,0,released=True)
            elif method == "ServoCart":
                # Nonzero start catches a displacement accidentally sent as a base pose.
                if failure != "skip" or len(calls) % 4:
                    position = (*[x-y for x,y in zip(args[1], origin)], args[1][5]-initial_yaw)
                history.append((time.monotonic(), position))
                if failure == "lost":
                    self.close_connection = True
                    return
                if failure == "cancel":
                    hold.cancel.set()
                if failure == "turn":
                    schedule = {45: (25,25,0), 95: (25,25,25), 135: (25,0,0),
                                180: (0,-25,0), 240: (0,0,0), 247: (-25,0,0)}
                    if len(calls) in schedule:
                        hold.update(*schedule[len(calls)], released=len(calls)==240)
                if failure == "mix" and len(calls) == 85:
                    hold.update(5., 0., 0., -5.)
                if failure == "mix" and len(calls) == 160:
                    hold.update(0., 0., 0., -5.)
                if len(calls) == {"mix": 200, "yaw": 95, "yaw_stuck": 90, "delay": 85, "long": 170, "blocked": 170, "turn": 290}.get(failure, 26):
                    hold.update(0,0,0,released=True)
            elif method == "ServoMoveEnd":
                stopped.set()
            body = xmlrpc.client.dumps((result,), methodresponse=True).encode()
            self.send_response(200)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
        client, writer = socket.socketpair()

        def feedback():
            count = 0
            delayed = (*sc.ZERO, 0.)
            while not done.wait(.01):
                if not teleop and not hold.cancel.is_set():
                    hold.renew()
                moving = len(calls) > 1 and not stopped.is_set()
                if moving and failure == "stale":
                    continue
                count = (count + 1) % 256
                fault = int(moving and failure == "fault")
                travel = position if failure != "lag" else (*sc.ZERO, 0.)
                if failure in ("delay", "early_idle", "long", "blocked", "turn", "yaw", "mix"):
                    # Motion flags may say idle before the measured position catches up.
                    lag = {"delay": .135, "early_idle": .10}.get(failure, .08)
                    while history and time.monotonic() - history[0][0] >= lag:
                        delayed = history.popleft()[1]
                    travel = (min(delayed[0],6.),0.,0.,0.) if failure == "blocked" else delayed
                xyz = [a+b for a,b in zip(origin, travel)]
                rz = initial_yaw if failure == "yaw_stuck" else initial_yaw + travel[3]
                if failure == "yaw_residual" and stopped.is_set():
                    rz += .1
                if failure == "lateral" and moving:
                    xyz[0] += .18
                    xyz[1] -= .18
                if failure == "overshoot" and moving:
                    xyz[axis] += 0.7
                if failure == "residual" and stopped.is_set():
                    xyz[axis] -= 0.2
                try:
                    frame = packet(count, xyz, fault, 2 if moving else 1,
                                   orientation=(180. if joint else 179., 0., (rz+180)%360-180), tool=int(failure == "tool"))
                    if teleop and failure != "no_ft":
                        struct.pack_into("<6d", frame, 16, *(q+v/10 for q,v in zip(initial_q, travel[:3])),
                                         *initial_q[3:5], initial_q[5]-travel[3])
                        frame[548] = 1
                        force = 20. if failure == "force_trip" and hold.stats.count > 3 else 1.
                        struct.pack_into("<d", frame, 452, force)
                        frame[-2:] = struct.pack("<H", sum(frame[:-2]) % 65536)
                    writer.sendall(frame)
                except OSError:
                    return

        http_thread = threading.Thread(target=server.serve_forever, args=(.01,))
        reader = threading.Thread(target=feedback)
        http_thread.start()
        reader.start()
        try:
            with patch.object(sc, "feedback_socket", return_value=client), patch.object(
                sc.http.client, "HTTPConnection", side_effect=lambda ip, port, timeout: cls(*server.server_address, timeout=timeout)
            ):
                yield calls
        finally:
            done.set()
            server.shutdown()
            http_thread.join()
            reader.join()
            writer.close()
            client.close()


def drive(hold, stats, xyz=(25,0,0)):
    hold.update(*xyz)
    return sc.servo_velocity("sim", hold, stats, joint=False)


class ServoTest(unittest.TestCase):
    def test_joint_crossing(self):
        hold = sc.VelocityInput()
        stats = MotionStats(time.monotonic())
        with simulator(hold,"joint") as calls:
            hold.update(0,0,0,5)
            sc.servo_velocity("sim",hold,stats)
        commands = [args for name,args,_ in calls if name == "ServoJ"]
        self.assertGreater(len(commands), 20)
        self.assertTrue(any(a[1][5]<-179 for name,a,_ in calls if name=="GetInverseKinRef"))
        self.assertTrue(all(abs(a[0][5]-b[0][5]) <= .04001 for a,b in zip(commands,commands[1:])))
        self.assertTrue(all(a[1:]==([0.]*4,0.,0.,.008,0.,0.,0) for a in commands))
        self.assertEqual(calls[-1][0],"ServoMoveEnd")
        self.assertAlmostEqual(stats.actual_yaw,stats.target_yaw,places=4)

    def test_experiment_angle_stops_and_reverses(self):
        for sign in (-1, 1):
            hold = sc.VelocityInput()
            stats = MotionStats(0)
            stats.start_angle = 89.9 * sign
            clock = [0.]
            angles = []
            def wait(delay):
                clock[0] += delay
                t = clock[0]
                hold.update(0,0,0,0 if t >= 1 else (5 if t < .5 else -5)*sign, released=t >= 1)
            def send(step):
                stats.sent(clock[0], step)
                angles.append(sign*(stats.start_angle+stats.target_yaw))
            with patch.object(sc, "monotonic", side_effect=lambda: clock[0]), patch.object(hold.cancel, "wait", wait):
                sc.stream_velocity(hold, send, angle_stats=stats)
            self.assertAlmostEqual(max(angles),90)
            self.assertLess(angles[-1],89)
            self.assertLessEqual(max(abs(a-b) for a,b in zip(angles,angles[1:])),.040001)

    def test_joint_jump(self):
        hold = sc.VelocityInput()
        with simulator(hold,"jump") as calls:
            hold.update(0,0,0,5)
            with self.assertRaisesRegex(RuntimeError,"逆解跳变"):
                sc.servo_velocity("sim",hold,MotionStats(time.monotonic()),joint=True)
        self.assertFalse(any(name=="ServoJ" for name,_,_ in calls))
        self.assertEqual(calls[-1][0],"ServoMoveEnd")

    def test_multiaxis_one_session(self):
        hold = sc.VelocityInput()
        stats = MotionStats(time.monotonic())
        with simulator(hold, "turn") as calls:
            result = drive(hold, stats)
        self.assertEqual([name for name, _, _ in calls if name != "ServoCart"],
                         ["ServoMoveStart", "ServoMoveEnd"])
        points = [args[1][:3] for name,args,_ in calls if name=="ServoCart"]
        self.assertGreater(len(points), 290)
        self.assertTrue(all(args[1][3:] == [179.,0.,-20.] for _,args,_ in calls[1:-1]))
        steps = [tuple(y-x for x,y in zip(a,b)) for a,b in zip(points,points[1:])]
        self.assertLessEqual(max(map(lambda v: math.hypot(*v),steps)), .200001)
        self.assertTrue(any(x>0 and y>0 and z>0 for x,y,z in steps))
        self.assertTrue(any(x>0 and y==z==0 for x,y,z in steps[150:175]))
        self.assertTrue(any(y<0 for _,y,_ in steps[200:235]))
        self.assertTrue(any(x<0 for x,_,_ in steps[255:]))
        self.assertLess(math.dist(stats.actual_xyz,stats.target_xyz), 1e-6)
        print(result, stats.summary())

    def test_yaw_only_and_combined(self):
        for scenario, xyz in (("yaw", (0,0,0,5)), ("mix", (0,5,0,5))):
            with self.subTest(scenario=scenario):
                hold = sc.VelocityInput()
                stats = MotionStats(time.monotonic())
                with simulator(hold, scenario) as calls:
                    drive(hold, stats, xyz)
                self.assertEqual([name for name, _, _ in calls if name != "ServoCart"],
                                 ["ServoMoveStart", "ServoMoveEnd"])
                poses = [a[1] for _,a,_ in calls[1:-1]]
                self.assertTrue(all(p[3:5] == [179., 0.] for p in poses))
                rates = [(b[5]-a[5])/sc.PERIOD for a,b in zip(poses,poses[1:])]
                self.assertAlmostEqual(max(rates), 5.)
                self.assertAlmostEqual(rates[-1], 0.)
                self.assertAlmostEqual(stats.actual_yaw, stats.target_yaw, places=4)
                if scenario == "yaw":
                    self.assertTrue(all(p[:3] == [200., -50., 400.] for p in poses))
                    self.assertEqual(stats.target, 0.)
                    self.assertGreater(stats.target_yaw, 2)
                else:
                    self.assertAlmostEqual(min(rates), -5.)
                    self.assertTrue(any(a[1] != b[1] and a[5] != b[5] for a,b in zip(poses,poses[1:])))
                    self.assertTrue(any(a[:3] == b[:3] and a[5] != b[5] for a,b in zip(poses,poses[1:])))

    def test_yaw_guard(self):
        for scenario, message in (("boundary","边界"), ("yaw_stuck","Rz 跟踪越界"),
                                  ("yaw_residual","未确认收敛")):
            with self.subTest(scenario=scenario):
                hold = sc.VelocityInput()
                with simulator(hold, scenario) as calls:
                    with self.assertRaisesRegex((ValueError,RuntimeError,TimeoutError), message):
                        drive(hold, MotionStats(time.monotonic()), (0,0,0,5))
                self.assertEqual(calls[-1][0], "ServoMoveEnd")
                self.assertTrue(all(-180 <= a[1][5] <= 180 for _,a,_ in calls[1:-1]))

    def test_yaw_input(self):
        hold = sc.VelocityInput()
        hold.update(30,0,0,wz=-50)
        self.assertEqual(hold.snapshot(), ((25.,0.,0.), -5., False))
        hold.update(1,2,3)
        self.assertEqual(hold.yaw_rate, 0.)
        for wz in (math.inf, math.nan, True, "5"):
            with self.assertRaises(ValueError):
                sc.VelocityInput().update(0,0,0,wz=wz)
        with self.assertRaises(ValueError):
            hold.update(0,0,0,wz=1,released=True)

    def test_diagonal_drift(self):
        hold = sc.VelocityInput()
        with simulator(hold, "lateral") as calls:
            with self.assertRaisesRegex(RuntimeError, "跟踪越界"):
                drive(hold, MotionStats(time.monotonic()), (25,25,0))
        self.assertEqual(calls[-1][0], "ServoMoveEnd")

    def test_invalid_velocity(self):
        for value in (math.nan, math.inf, "1", True):
            hold = sc.VelocityInput()
            with self.assertRaises(ValueError):
                hold.update(0., value, 0.)
            self.assertTrue(hold.cancel.is_set())

    def test_velocity_ramp(self):
        v = sc.ZERO
        for desired in [(25.,0.,0.), (0.,25.,0.), (0.,-25.,0.), sc.ZERO]:
            for _ in range(100):
                prior, v = v, sc.ramp(v, desired)
                self.assertLessEqual(math.hypot(*v), sc.SPEED + 1e-9)
                self.assertLessEqual(math.dist(prior,v), sc.RELEASE_DECEL * sc.PERIOD + 1e-9)
                self.assertTrue(all(x*y >= 0 for x,y in zip(prior,v)))
            self.assertLess(math.dist(v,desired), 1e-9)

    def test_session(self):
        hold = sc.VelocityInput()
        stats = MotionStats(time.monotonic())
        with simulator(hold) as calls:
            result = drive(hold, stats, (-25,0,0))
        print(result, stats.summary())
        self.assertEqual(calls[0][0], "ServoMoveStart")
        self.assertEqual(calls[-1][0], "ServoMoveEnd")
        self.assertEqual(len({peer for _, _, peer in calls[:-1]}), 1)
        self.assertGreater(stats.count, 25)
        self.assertLess(math.dist(stats.target_xyz,stats.actual_xyz), 1e-6)
        last = 200.
        for name, args, _ in calls[1:-1]:
            self.assertEqual(name, "ServoCart")
            self.assertEqual(args[0], 0)
            self.assertTrue(-.200001 <= args[1][0] - last <= 0.)
            last = args[1][0]
            self.assertEqual(args[1][1:], [-50., 400., 179., 0., -20.])
            self.assertEqual(args[2:], ([1.] * 6, [0.] * 4, 0., 0., .008, 0., 0.))

    def test_feedback_delay(self):
        for failure, direction in (("delay", -1), ("early_idle", 1), ("skip", 1)):
            with self.subTest(failure=failure):
                hold = sc.VelocityInput()
                stats = MotionStats(time.monotonic())
                with simulator(hold, failure) as calls:
                    drive(hold, stats, (direction*25,0,0))
                self.assertLess(math.dist(stats.actual_xyz, stats.target_xyz), 1e-6)
                self.assertLessEqual(stats.peak_error, 0.6 + sc.MAX_LAG_ALLOWANCE)
                self.assertEqual(calls[-1][0], "ServoMoveEnd")
                if failure == "delay":
                    self.assertGreater(stats.count, 84)
                    self.assertGreater(stats.limited, 0)

    def test_axes(self):
        for axis, delta in [(1, (0,-25,0)), (2, (0,0,25))]:
            hold = sc.VelocityInput()
            stats = MotionStats(time.monotonic())
            with simulator(hold, axis=axis) as calls:
                drive(hold, stats, delta)
            self.assertLess(math.dist(stats.actual_xyz, stats.target_xyz), 1e-6)
            for _, args, _ in calls[1:-1]:
                pose = args[1].copy()
                pose[axis] = [-50., 400.][axis-1]
                self.assertEqual(pose, [200., -50., 400., 179., 0., -20.])

    def test_wrong_frame(self):
        hold = sc.VelocityInput()
        with simulator(hold, "tool") as calls:
            with self.assertRaisesRegex(RuntimeError, "工具"):
                drive(hold, MotionStats(time.monotonic()))
            self.assertEqual(calls, [])

    def test_abort(self):
        hold = sc.VelocityInput()
        with simulator(hold, "cancel") as calls:
            result = drive(hold, MotionStats(time.monotonic()))
            self.assertIn("已取消并确认静止", result)
            self.assertEqual([c[0] for c in calls], ["ServoMoveStart", "ServoCart", "ServoMoveEnd"])
        for failure, detail in (("ServoMoveStart", "返回"), ("lost", "closed"),
                                ("stale", "超时|timed out"), ("fault", "故障"), ("lag", "跟踪越界"),
                                ("overshoot", "跟踪越界"), ("residual", "未确认收敛"),
                                ("ServoMoveEnd", "无法确认伺服结束")):
            with self.subTest(failure=failure):
                hold = sc.VelocityInput()
                with simulator(hold, failure) as calls:
                    with self.assertRaisesRegex(Exception, detail):
                        drive(hold, MotionStats(time.monotonic()))
                    self.assertEqual(calls[-1][0], "ServoMoveEnd")
                    if failure in ("lost", "ServoMoveStart"):
                        self.assertLessEqual(len(calls), 3)

    def test_continuous_feedback(self):
        hold = sc.VelocityInput()
        stats = MotionStats(time.monotonic())
        with simulator(hold, "long") as calls:
            drive(hold, stats, (-25,0,0))
        targets = [args[1][0] for _, args, _ in calls[1:-1]]
        self.assertLess(stats.actual_xyz[0], -20)
        self.assertLess(math.dist(stats.actual_xyz, stats.target_xyz), 1e-6)
        self.assertGreaterEqual(sum(abs(a-b-.2) < 1e-6 for a,b in zip(targets, targets[1:])), 20)
        self.assertEqual(calls[-1][0], "ServoMoveEnd")

    def test_blocked_after_acceleration(self):
        hold = sc.VelocityInput()
        stats = MotionStats(time.monotonic())
        with simulator(hold, "blocked") as calls:
            with self.assertRaisesRegex(RuntimeError, "跟踪越界"):
                drive(hold, stats)
        self.assertLess(stats.target, 9.2)
        self.assertEqual(calls[-1][0], "ServoMoveEnd")

    def test_lease_and_release(self):
        hold = sc.VelocityInput()
        hold.expires = 0
        with self.assertRaises(TimeoutError):
            sc.stream_velocity(hold, lambda _: self.fail("expired input sent a step"))
        hold.update(25,0,0)
        self.assertTrue(hold.cancel.is_set())
        hold = sc.VelocityInput()
        hold.update(25,0,0)
        steps = []
        clock = [0.]
        def wait(delay):
            clock[0] += delay
            hold.renew()
            hold.released = clock[0] >= 2
        with patch.object(sc, "monotonic", side_effect=lambda: clock[0]), patch.object(hold.cancel, "wait", wait):
            sc.stream_velocity(hold, lambda step: steps.append(step[0]))
        self.assertGreater(sum(steps), 40)
        self.assertAlmostEqual(max(steps), .2)
        self.assertLessEqual(clock[0], 2.11 + sc.SWITCH_GRACE)
        self.assertEqual(steps[-1], 0.)
        self.assertTrue(all(-.016001 <= b-a <= .003201 for a, b in zip([0.] + steps, steps + [0.])))


if __name__ == "__main__":
    unittest.main()
