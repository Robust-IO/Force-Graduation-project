"""GTK keyboard input. No hardware access without --live."""
import argparse
import ctypes
import signal
import threading
import time

import gi
gi.require_version("Gtk", "3.0")
gi.require_version("Gdk", "3.0")
from gi.repository import Gdk, GLib, Gtk

from internal.motion_stats import MotionStats, xyz_text
from internal.relative_control import Controller, Delta
from internal.servo_control import (
    Hold, INPUT_TIMEOUT, SPEED, YAW_SPEED, VelocityInput, clamp_length,
    servo_velocity, stream_velocity,
)

DEFAULT_BACKEND = "servo"
LOW_SPEED = 5.0
YAW_KEYS = {"z": YAW_SPEED, "c": -YAW_SPEED}
KEYS = {
    "a": Delta(dy=-1), "d": Delta(dy=1),
    "s": Delta(dx=1), "w": Delta(dx=-1),
    "q": Delta(dz=1), "e": Delta(dz=-1),
    "j": Delta(opening=-1), "k": Delta(opening=1),
}


class KeyState:
    """Recheck the active key on X11 even if GTK misses a release event."""
    def __init__(self):
        self.x11 = ctypes.CDLL("libX11.so.6")
        self.x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
        self.x11.XOpenDisplay.restype = ctypes.c_void_p
        self.x11.XQueryKeymap.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_ubyte)]
        self.x11.XCloseDisplay.argtypes = [ctypes.c_void_p]
        self.display = self.x11.XOpenDisplay(None)
        if not self.display:
            raise RuntimeError("无法读取 X11 按键状态")

    def pressed(self, code):
        keys = (ctypes.c_ubyte * 32)()
        return (8 <= code < 256 and self.x11.XQueryKeymap(self.display, keys)
                and bool(keys[code // 8] & (1 << (code % 8))))

    def close(self):
        self.x11.XCloseDisplay(self.display)


class Keyboard:
    def __init__(self, live, backend=DEFAULT_BACKEND):
        self.live, self.backend = live, backend
        self.control = Controller()
        self.keys = None
        if live and Gdk.Display.get_default().__gtype__.name == "GdkX11Display":
            self.keys = KeyState()
        self.closing = self.stop_held = False
        self.down = set()
        self.directions = {}
        self.held = self.hold = self.pending = None
        self.window = Gtk.Window(title=f"FR5  ·  键盘控制  ·  {backend.upper()}")
        box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=14, margin=24)
        self.window.add(box)
        self.status = Gtk.Label(label="等待输入")
        self.status.set_line_wrap(True)
        self.status.set_max_width_chars(55)
        mode = "实机模式" if live else "预演模式 · 不访问设备"
        box.add(Gtk.Label(label=f"{mode}   ·   {backend.upper()}"))
        self.speed = SPEED
        self.speed_label = Gtk.Label()
        if backend == "servo":
            self.show_speed()
            box.add(self.speed_label)
        hint = (f"多键合成 XYZ，松键减速    Z / C   +Rz / −Rz（{YAW_SPEED:g}°/s）"
                if backend == "servo" else "每步 1 mm，长按连续点动")
        box.add(Gtk.Label(label=hint + "\nA / D   −Y / +Y       W / S   −X / +X       Q / E   +Z / −Z\n"
                                "J / K   闭合 / 张开       空格停止       Esc 停止并退出"))
        box.add(self.status)
        self.window.connect("key-press-event", self.press)
        self.window.connect("key-release-event", self.release)
        self.window.connect("focus-out-event", self.stop)
        self.window.connect("delete-event", self.close)
        self.window.show_all()

    def show_speed(self):
        gear = "高速" if self.speed == SPEED else "低速"
        self.speed_label.set_markup(f"<b>{gear} · {self.speed:g} mm/s</b>    L 切换速度")

    def press(self, _, event):
        key = (Gdk.keyval_name(event.keyval) or "").lower()
        if key == "escape":
            return self.close()
        if key == "space":
            self.stop_held = True
            return self.stop()
        if event.hardware_keycode in self.down:
            return True
        self.down.add(event.hardware_keycode)
        mods = event.state & Gtk.accelerator_get_default_mod_mask()
        if mods & ~int(Gdk.ModifierType.SHIFT_MASK):
            return True
        if self.closing or self.stop_held:
            return True
        if key == "l" and self.backend == "servo":
            self.speed = LOW_SPEED if self.speed == SPEED else SPEED
            self.show_speed()
            if self.directions and not self.hold.cancel.is_set():
                self.update_vector()
            return True
        if key not in KEYS and not (self.backend == "servo" and key in YAW_KEYS):
            return True
        code, delta = event.hardware_keycode, KEYS.get(key)
        if self.backend == "servo" and (delta is None or not delta.opening):
            if self.hold and (self.hold.cancel.is_set() or not isinstance(self.hold, VelocityInput)):
                return True
            self.directions[code] = key
            if self.hold:
                self.update_vector()
            else:
                self.start(code, key, time.monotonic())
            return True
        if self.hold:
            # Only switch arm directions. Never defer a gripper action.
            if self.backend == "servo" or self.hold.cancel.is_set() or delta.opening or self.delta.opening:
                return True
            if self.held is not None:
                self.finish_hold()
            self.pending = (code, key, time.monotonic())
            self.status.set_text(f"正在停稳，保持按住 {key.upper()} 切换方向")
            return True
        self.start(code, key, time.monotonic())
        return True

    def update_vector(self):
        pressed = set(self.directions.values())
        axes = [KEYS[k] for k in pressed if k in KEYS]
        wz = sum(YAW_KEYS.get(k, 0.) for k in pressed)
        xyz = tuple(self.speed * sum(getattr(delta, axis) for delta in axes) for axis in ("dx", "dy", "dz"))
        self.hold.update(*clamp_length(xyz, self.speed), wz=wz, released=not pressed)
        self.stats.released = None if pressed else time.monotonic()
        label = "执行中" if self.live else "预演"
        keys = "+".join(k.upper() for k in self.directions.values())
        velocity = ", ".join(f"{x:+.1f}" for x in self.hold.velocity)
        self.status.set_text(f"{label} {keys} · 目标速度 ({velocity}) mm/s · Rz {wz:+.1f}°/s" if keys else "松键减速")

    def start(self, code, key, pressed):
        self.stats = MotionStats(pressed)
        self.delta = delta = KEYS.get(key)
        self.last_tick = time.monotonic()
        if self.backend == "servo" and (delta is None or not delta.opening):
            self.hold = VelocityInput()
            self.update_vector()
        else:
            self.held = code
            self.hold = Hold()
            self.status.set_text(f"{'执行中' if self.live else '预演'}  {delta}")
        self.timer = GLib.timeout_add(20, self.heartbeat)
        threading.Thread(target=self.run, args=(delta, self.hold, self.stats)).start()

    def check_directions(self):
        if not self.keys:
            return
        for code in list(self.directions):
            if not self.keys.pressed(code):
                self.down.discard(code)
                del self.directions[code]

    def heartbeat(self):
        now = time.monotonic()
        if now - self.last_tick >= INPUT_TIMEOUT:
            self.stop()
        self.last_tick = now
        if isinstance(self.hold, VelocityInput):
            if self.directions and not self.hold.cancel.is_set():
                count = len(self.directions)
                self.check_directions()
                if len(self.directions) != count:
                    self.update_vector()
                else:
                    self.hold.renew()
            return True
        if self.pending and self.keys and not self.keys.pressed(self.pending[0]):
            self.release_pending()
        if not self.hold.released and not self.hold.cancel.is_set():
            if time.monotonic() >= self.hold.expires:
                self.stop()
            elif self.keys and not self.keys.pressed(self.held):
                self.down.discard(self.held)
                self.finish_hold()
            else:
                self.hold.renew()
        return True

    def release(self, _, event):
        if event.keyval == ord(" "):
            self.stop_held = False
        if event.hardware_keycode in self.directions:
            del self.directions[event.hardware_keycode]
            self.update_vector()
        if self.pending and self.pending[0] == event.hardware_keycode:
            self.release_pending()
        if self.held == event.hardware_keycode:
            self.finish_hold()
        self.down.discard(event.hardware_keycode)
        return True

    def release_pending(self):
        self.down.discard(self.pending[0])
        self.pending = None
        self.status.set_text("已松键，等待停稳")

    def finish_hold(self):
        self.stats.released = time.monotonic()
        self.hold.released = True
        self.held = None

    def steps(self, delta, hold, stats):
        if not self.live:
            return f"预演  {delta}"
        repeat_at = time.monotonic() + 0.3
        while True:
            hold.check()
            result = self.control.move(delta, hold.cancel, stats)
            while not hold.released and not hold.cancel.is_set() and time.monotonic() < repeat_at:
                hold.cancel.wait(0.005)
            if hold.released or hold.cancel.is_set():
                return result

    def run(self, delta, hold, stats):
        try:
            if isinstance(hold, VelocityInput):
                if self.live:
                    message = servo_velocity(self.control.ip, hold, stats)
                else:
                    stream_velocity(hold, lambda step: stats.sent(time.monotonic(), step))
                    message = f"预演 {xyz_text(stats.target_xyz)} · ΔRz {stats.target_yaw:+.3f}°"
            else:
                message = self.steps(delta, hold, stats)
        except Exception as exc:
            hold.cancel.set()
            message = f"未确认完成 · {exc}"
        if stats.count:
            print(f"[{self.backend} {'实机' if self.live else '预演'}] {stats.summary(preview=not self.live)}", flush=True)
            if stats.intervals:
                message += f" · {(stats.count-1)/(stats.last-stats.first):.1f} Hz"
        print(time.strftime("%H:%M:%S"), "Servo XYZ+Rz" if isinstance(hold, VelocityInput) else delta, message, flush=True)
        GLib.idle_add(self.done, message)

    def done(self, message):
        GLib.source_remove(self.timer)
        pending = self.pending
        cancelled = self.hold.cancel.is_set()
        self.hold = self.held = self.pending = None
        self.status.set_text(message)
        if self.closing:
            Gtk.main_quit()
        elif self.directions:
            # A new key may arrive after the stream ended but before the final idle frames.
            self.check_directions()
            if cancelled or self.stop_held or time.monotonic() - self.last_tick >= INPUT_TIMEOUT:
                self.directions.clear()
            if self.directions:
                code, key = next(iter(self.directions.items()))
                self.start(code, key, time.monotonic())
        elif pending and not cancelled and not self.stop_held:
            code, key, pressed = pending
            if time.monotonic() - self.last_tick >= INPUT_TIMEOUT:
                self.status.set_text("输入心跳超时，已取消换向")
            elif code in self.down and (not self.keys or self.keys.pressed(code)):
                self.start(code, key, pressed)
            else:
                self.down.discard(code)

    def stop(self, *_):
        self.directions.clear()
        self.pending = None
        if self.hold:
            self.hold.cancel.set()
            self.status.set_text("正在请求停止")
        return True

    def close(self, *_):
        self.closing = True
        self.stop()
        if not self.hold:
            Gtk.main_quit()
        return True


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--live", action="store_true", help="允许按键控制真实设备，默认仅预演")
    parser.add_argument("--backend", choices=["jog", "servo"], default=DEFAULT_BACKEND, help="默认 %(default)s，支持连续平移和绕 Z 旋转")
    args = parser.parse_args()
    ui = Keyboard(args.live, args.backend)
    for sig in (signal.SIGINT, signal.SIGTERM):
        GLib.unix_signal_add(GLib.PRIORITY_HIGH, sig, ui.close)
    try:
        Gtk.main()
    finally:
        if ui.keys:
            ui.keys.close()
