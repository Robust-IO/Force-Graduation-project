import threading
import unittest
from unittest.mock import patch

from internal import gripper, teleop_grip as tg


class FollowTests(unittest.TestCase):
    def run_follow(self, states, targets, failure=None, clock=None):
        stop = threading.Event()
        seen = []
        remaining = iter(states)
        targets = iter(targets)
        state = states[-1]
        def read(_):
            nonlocal state
            state = next(remaining, state)
            return state
        def wait(_):
            if len(seen) == len(states):
                stop.set()
        def report(value):
            seen.append(value)
        with patch.object(gripper, "read", side_effect=read), \
                patch.object(gripper, "write", side_effect=failure) as write, \
                patch.object(stop, "wait", side_effect=wait), \
                patch.object(tg, "monotonic", side_effect=clock or (lambda: 0)):
            tg.follow(None, lambda: next(targets), lambda: None, stop, report)
            return [c.args[1:] for c in write.call_args_list]

    def test_latest_and_steps(self):
        ready = lambda p: gripper.State(0xf9, p, 0)
        commands = self.run_follow([ready(100), ready(103), ready(100)], [0., 40., 40.])
        self.assertEqual(commands, [(9,103<<8,0xFA10),(9,100<<8,0x1010),
                                    (9,97<<8,0x1010),(1,)])

    def test_contact_blocks_until_reverse(self):
        commands = self.run_follow([gripper.State(0xf9,100,0),
                                    gripper.State(0xb9,101,0),
                                    gripper.State(0xb9,101,0),
                                    gripper.State(0xb9,101,0)],
                                   [0.,0.,0.,40.])
        self.assertEqual(commands, [(9,103<<8,0xFA10),(9,98<<8,0x1010),(1,)])

    def test_preexisting_contact_on_reengagement(self):
        touching = gripper.State(0xb9, 100, 0)
        self.assertEqual(self.run_follow([touching, touching], [None, 0.]), [])

    def test_release_while_checking_command(self):
        stop = threading.Event()
        with patch.object(gripper, "read", return_value=gripper.State(0xf9,100,0)), \
                patch.object(gripper, "write") as write:
            count = 0
            def guard():
                nonlocal count
                count += 1
                if count == 2:
                    stop.set()
            tg.follow(None, lambda: 0., guard, stop, lambda _: None)
            write.assert_not_called()

    def test_no_takeover_no_write(self):
        self.assertEqual(self.run_follow([gripper.State(0xf9,100,0)], [None]), [])

    def test_release_stops_pending(self):
        commands = self.run_follow([gripper.State(0xf9,100,0),gripper.State(0x39,101,0)],
                                   [0.,None])
        self.assertEqual(commands, [(9,103<<8,0xFA10),(1,)])

    def test_invalid_and_unready(self):
        for v in (float('nan'), -1., 41., True):
            with self.subTest(v=v), self.assertRaises(ValueError):
                self.run_follow([gripper.State(0xf9,100,0)], [v])
        with self.assertRaises(RuntimeError):
            self.run_follow([gripper.State(0,100,0)], [0.])

    def test_guard_failure_stops_inflight(self):
        stop = threading.Event()
        with patch.object(gripper, "read", return_value=gripper.State(0x31,100,0)), \
                patch.object(gripper, "write") as write, \
                patch.object(stop, "wait"), \
                patch.object(tg, "monotonic", return_value=0):
            checks = iter([None, None, RuntimeError("FR5 stale")])
            def guard():
                error = next(checks)
                if error:
                    raise error
            with self.assertRaisesRegex(RuntimeError, "FR5 stale"):
                tg.follow(None, lambda: 0., guard, stop, lambda _: None)
            self.assertEqual([c.args[1:] for c in write.call_args_list],
                             [(9,103<<8,0xFA10),(1,)])

    def test_timeout_and_lost_reply(self):
        with self.assertRaises(TimeoutError):
            self.run_follow([gripper.State(0xf9,100,0),gripper.State(0x39,100,0)],
                            [0.,0.], clock=iter([0,3]).__next__)
        stop = threading.Event()
        with patch.object(gripper, "read", return_value=gripper.State(0xf9,100,0)), \
                patch.object(gripper, "write", side_effect=[OSError("lost"),None]) as write:
            with self.assertRaises(OSError):
                tg.follow(None, lambda: 0., lambda: None, stop, lambda _: None)
            self.assertEqual([c.args[1:] for c in write.call_args_list],
                             [(9,103<<8,0xFA10),(1,)])


if __name__ == "__main__":
    unittest.main()
