"""Run with the system Python on the Ubuntu desktop, no hardware required."""
import os
import tempfile
import time
from unittest import TestCase
from unittest.mock import Mock, patch
from pathlib import Path

import dashboard
from internal import heartbeat

with patch.object(dashboard.time, "monotonic") as clock:
    clock.return_value = 0
    signal = dashboard.Signal()
    for i in range(301):
        clock.return_value = i / 100
        signal.update("OK", "same value")
    assert signal.read()[1] == 100 and len(signal.times) == 201
    clock.return_value = 5.1
    assert signal.read() == (("Error", "信号中断"), 0)
    signal.update("OK", "new")
    signal.update("Error", "inactive", False)
    assert signal.read() == (("Error", "inactive"), 0)

assert [dashboard.heartbeat_status(t)[0] for t in (0, 3, 6)] == ["OK", "Warning", "Error"]
with tempfile.TemporaryDirectory() as tmp, patch.dict(heartbeat.FILES, {
    key: Path(tmp) / key for key in heartbeat.SOURCES
}), patch.object(dashboard, "arm") as arm, patch.object(dashboard, "Camera") as camera:
    panel = dashboard.Panel("localhost", True)
    badge = panel.rows["ft"][0]
    assert badge.get_text() == "Warning"
    panel.started -= 7
    panel.tick()
    assert badge.get_text() == "Error"
    for key in heartbeat.SOURCES:
        assert heartbeat.mark(key)
    panel.tick()
    assert all(row[0].get_text() == "OK" for row in panel.rows.values())
    old = time.time() - 8
    os.utime(heartbeat.FILES["ft"], (old, old))
    assert heartbeat.mark("ft")
    panel.tick()
    assert badge.get_text() == "Error"  # repeated calls within one second are throttled
    heartbeat._last.clear()
    assert heartbeat.mark("ft")
    panel.tick()
    assert badge.get_text() == "OK"
    arm.assert_not_called()
    camera.assert_not_called()

from types import SimpleNamespace
from keyboard_control import Keyboard
from gi.repository import Gdk, Gtk

from gi.repository import GLib


def run_for(ms):
    loop = GLib.MainLoop()
    GLib.timeout_add(ms, lambda: loop.quit())
    loop.run()


key = SimpleNamespace(keyval=Gdk.KEY_w, hardware_keycode=25, state=0)
space = SimpleNamespace(keyval=Gdk.KEY_space, hardware_keycode=65, state=0)
with patch("keyboard_control.servo_velocity") as servo, patch("keyboard_control.move_gripper") as move:
    ui = Keyboard(False, "servo")
    ui.press(None, space)
    ui.press(None, key)
    assert ui.status.get_text() == "等待输入"
    ui.release(None, space)
    ui.release(None, key)
    ui.press(None, key)
    assert ui.hold.velocity == (-25,0,0)
    ui.release(None, key)
    run_for(200)
    assert ui.hold is None
    ui.window.destroy()

    ui = Keyboard(False)
    assert ui.backend == "servoj" and not ui.live
    run_for(100)
    ui.press(None, key)
    active = ui.hold
    ui.press(None, key)
    assert ui.hold is active
    run_for(350)
    assert ui.stats.count > 10
    ui.release(None, key)
    run_for(280)
    assert ui.hold is None and active.released and not active.cancel.is_set()
    assert ui.stats.target > 0
    ui.press(None, key)
    active = ui.hold
    ui.stop()
    run_for(100)
    assert active.cancel.is_set() and ui.hold is None
    ui.release(None, key)
    ui.keys = Mock()
    ui.keys.pressed.return_value = False
    ui.press(None, key)
    active = ui.hold
    ui.heartbeat()
    assert active.released and ui.held is None
    run_for(235)
    assert ui.hold is None
    ui.window.destroy()
    servo.assert_not_called()
    move.assert_not_called()

# Keep desktop focus changes out of the timed transitions. Exercise focus loss explicitly below.
d_key = SimpleNamespace(keyval=Gdk.KEY_d, hardware_keycode=40, state=0)
with patch("keyboard_control.Gtk.Window", Gtk.OffscreenWindow), \
        patch("keyboard_control.servo_velocity") as servo, patch("keyboard_control.move_gripper") as move:
    ui = Keyboard(False, "servo")
    run_for(100)
    z_key = SimpleNamespace(keyval=Gdk.KEY_z, hardware_keycode=52, state=0)
    ui.press(None, z_key)
    first = ui.hold
    run_for(125)
    assert ui.stats.target_yaw > 0 and ui.stats.target == 0
    ui.press(None, key)
    run_for(100)
    assert ui.hold is first and ui.stats.target_xyz[0] < 0
    ui.release(None, z_key)
    run_for(140)
    angle = ui.stats.target_yaw
    run_for(60)
    assert ui.hold is first and ui.stats.target_yaw == angle
    ui.release(None, key)
    run_for(260)
    assert ui.hold is None
    for overlap in (False, True):
        ui.press(None, d_key)
        first = ui.hold
        run_for(120)
        if overlap:
            ui.press(None, key)
            ui.release(None, d_key)
        else:
            ui.release(None, d_key)
            ui.press(None, key)
        assert not first.released and ui.hold is first
        run_for(235)
        assert ui.hold is first and ui.hold.velocity == (-25,0,0)
        assert ui.stats.target_xyz[0] < 0 < ui.stats.target_xyz[1]
        ui.release(None, key)
        run_for(235)
        assert ui.hold is None
    ui.press(None, d_key)
    first = ui.hold
    run_for(120)
    ui.release(None, d_key)
    ui.press(None, key)
    ui.window.emit("focus-out-event", Gdk.Event.new(Gdk.EventType.FOCUS_CHANGE))
    run_for(160)
    assert first.cancel.is_set() and ui.hold is None and not ui.directions
    ui.window.destroy()
    servo.assert_not_called()
    move.assert_not_called()


class PreviewTest(TestCase):
    def test_video_preview(self):
        dashboard.Gst.init(None)
        launch = dashboard.Gst.parse_launch
        camera = dashboard.Camera(dashboard.Gtk.Box(), dashboard.Signal())
        self.addCleanup(camera.close)

        def synthetic(spec):
            return launch(spec.replace("v4l2src name=src device=fake", "videotestsrc name=src is-live=true"))

        with patch.object(dashboard, "video_nodes", return_value={"test": "fake"}), \
                patch.object(dashboard.Gst, "parse_launch", side_effect=synthetic):
            for _ in range(30):
                camera.poll("test")
                if camera.box.get_children():
                    image = camera.box.get_children()[0].get_pixbuf()
                    if image:
                        self.assertEqual((image.get_width(), image.get_height()), (352, 264))
                        return
                run_for(33)
        self.fail(str(camera.signal.read()))
