"""Deterministic GTK handoff tests. No control thread or hardware access."""
from types import SimpleNamespace
from unittest import TestCase, main
from math import hypot
from unittest.mock import Mock, patch

from keyboard_control import Keyboard, KEYS


def event(key):
    return SimpleNamespace(keyval=ord(key), hardware_keycode=ord(key), state=0)


class KeyboardTest(TestCase):
    def setUp(self):
        self.ui = Keyboard(False, "servo")
        patcher = patch("keyboard_control.threading.Thread")
        self.worker = patcher.start()
        self.addCleanup(patcher.stop)

    def tearDown(self):
        self.ui.stop()
        if self.ui.hold:
            self.ui.done("stopped")
        self.ui.window.destroy()

    def press(self, key):
        self.ui.press(None, event(key))

    def release(self, key):
        self.ui.release(None, event(key))

    def test_fixed_tool_rejects_gripper_but_accepts_arm(self):
        ui = Keyboard(False, grip_force=None)
        try:
            for key in "jk":
                ui.press(None, event(key))
                ui.release(None, event(key))
            self.worker.assert_not_called()
            with patch("keyboard_control.move_gripper") as move:
                with self.assertRaisesRegex(RuntimeError, "固定夹具"):
                    ui.steps(-1, None)
                move.assert_not_called()
            ui.press(None, event("w"))
            self.assertEqual(ui.hold.velocity, (-5., 0., 0.))
            self.worker.assert_called_once()
        finally:
            ui.stop()
            if ui.hold:
                ui.done("stopped")
            ui.window.destroy()

    def test_vector_changes(self):
        self.press("w")
        hold = self.ui.hold
        self.assertEqual(hold.velocity, (-25,0,0))
        self.press("d")
        self.assertAlmostEqual(hold.velocity[0], -25 / 2**.5)
        self.assertEqual(-hold.velocity[0], hold.velocity[1])
        self.press("e")
        for value, sign in zip(hold.velocity, (-1, 1, -1)):
            self.assertAlmostEqual(value, sign * 25 / 3**.5)
        self.release("d")
        self.release("e")
        self.assertEqual(hold.velocity, (-25,0,0))
        self.press("s")
        self.assertEqual(hold.velocity, (0,0,0))
        self.assertFalse(hold.released)
        self.release("w")
        self.assertEqual(hold.velocity, (25.,0,0))
        self.release("s")
        self.assertTrue(hold.released)
        self.press("a")
        self.assertFalse(hold.released)
        self.assertEqual(hold.velocity, (0,-25,0))
        self.assertIs(self.ui.hold, hold)
        self.assertEqual(self.worker.call_count, 1)

    def test_yaw_keys(self):
        self.press("z")
        hold = self.ui.hold
        self.assertEqual(hold.velocity, (0,0,0))
        self.assertEqual(hold.yaw_rate, 5)
        self.press("j")
        self.assertIs(self.ui.hold, hold)
        self.press("w")
        self.press("d")
        self.press("l")
        self.assertAlmostEqual(hypot(*hold.velocity), 5)
        self.assertEqual(hold.yaw_rate, 5)
        self.press("c")
        self.assertEqual(hold.yaw_rate, 0)
        self.assertFalse(hold.released)
        self.release("z")
        self.assertEqual(hold.yaw_rate, -5)
        self.release("w")
        self.release("d")
        self.assertEqual(hold.velocity, (0,0,0))
        self.assertEqual(hold.yaw_rate, -5)
        self.release("c")
        self.assertTrue(hold.released)
        self.assertEqual(hold.yaw_rate, 0)
        self.assertEqual(self.worker.call_count, 1)

    def test_speed_toggle(self):
        self.press("l")
        self.press("l")
        self.assertEqual(self.ui.speed, 5)
        self.assertIsNone(self.ui.hold)
        self.release("l")
        self.press("q")
        self.assertEqual(self.ui.hold.velocity, (0, 0, 5))
        self.press("d")
        self.assertAlmostEqual(hypot(*self.ui.hold.velocity), 5)
        self.press("w")
        hold = self.ui.hold
        self.assertAlmostEqual(hypot(*hold.velocity), 5)
        self.press("l")
        self.assertAlmostEqual(hypot(*hold.velocity), 25)
        self.assertIn("高速", self.ui.speed_label.get_text())
        self.release("l")
        self.press("l")
        self.assertAlmostEqual(hypot(*hold.velocity), 5)
        self.assertIn("低速", self.ui.speed_label.get_text())
        self.assertIs(self.ui.hold, hold)
        self.assertEqual(self.worker.call_count, 1)

    def test_vector_stop_and_gripper(self):
        self.press("w")
        self.press("d")
        self.press("j")
        self.assertEqual(set(self.ui.directions.values()), {"w", "d"})
        self.ui.stop()
        self.assertTrue(self.ui.hold.cancel.is_set())
        self.ui.done("stopped")
        self.assertIsNone(self.ui.hold)
        self.assertEqual(self.worker.call_count, 1)

    def test_vector_lost_release(self):
        self.ui.keys = Mock()
        self.ui.keys.pressed.side_effect = lambda code: code == ord("w")
        self.press("w")
        self.press("d")
        self.ui.heartbeat()
        self.assertEqual(self.ui.hold.velocity, (-25,0,0))
        self.ui.hold.cancel.set()
        self.ui.done("fault")
        self.assertIsNone(self.ui.hold)

    def test_joint_backend(self):
        ui = Keyboard(False)
        self.assertEqual(ui.backend, "servoj")
        self.assertEqual(ui.grip_force, 250)
        try:
            ui.press(None, event("z"))
            ui.press(None, event("w"))
            self.assertEqual(ui.hold.velocity, (-5.,0.,0.))
            self.assertEqual(ui.hold.yaw_rate, 5.)
            self.assertEqual(self.worker.call_count, 1)
        finally:
            ui.stop()
            ui.done("stopped")
            ui.window.destroy()

    def test_mapping(self):
        self.assertEqual(KEYS, {"a": (0,-1,0), "d": (0,1,0), "w": (-1,0,0),
                                "s": (1,0,0), "e": (0,0,-1), "q": (0,0,1)})

    def test_released_while_braking(self):
        self.press("d")
        self.release("d")
        self.press("w")
        self.release("w")
        self.ui.done("D ended")
        self.assertIsNone(self.ui.hold)

    def test_no_restart_after_stop(self):
        self.press("d")
        self.press("w")
        self.ui.stop()
        self.ui.done("stopped")
        self.assertIsNone(self.ui.hold)

    def test_no_restart_after_fault(self):
        self.press("d")
        self.press("w")
        self.ui.hold.cancel.set()
        self.ui.done("fault")
        self.assertIsNone(self.ui.hold)

    def test_same_key_repress(self):
        self.press("w")
        self.release("w")
        self.press("w")
        self.assertFalse(self.ui.hold.released)
        self.assertEqual(self.worker.call_count, 1)

    def test_timeout_cancels_switch(self):
        self.press("d")
        self.press("w")
        self.ui.last_tick -= 1
        self.ui.done("D ended")
        self.assertIsNone(self.ui.hold)

    def test_no_gripper_handoff(self):
        self.press("d")
        self.press("j")
        self.assertFalse(self.ui.hold.released)
        self.assertEqual(set(self.ui.directions.values()), {"d"})
        self.release("d")
        self.ui.done("D ended")
        self.assertIsNone(self.ui.hold)

    def test_lost_release(self):
        self.ui.keys = Mock()
        self.ui.keys.pressed.return_value = False
        self.press("d")
        self.press("w")
        self.ui.done("D ended")
        self.assertIsNone(self.ui.hold)


if __name__ == "__main__":
    main()
