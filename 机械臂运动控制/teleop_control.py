"""SO-101 teleoperation. Preview by default, actuate only with --live and held F."""
import argparse
from collections import deque
import json
import signal
import threading
import time

import gi
gi.require_version("Gtk", "3.0")
gi.require_version("Gdk", "3.0")
from gi.repository import GLib, Gdk, Gtk

from internal.so101 import CALIBRATION, NAMES, Decoder, leader, load_calibration, positions
from internal.servo_joint import START, numbers
from internal.teleop_mapping import Mapping
from internal.teleop_live import Session
from internal.servo_control import INPUT_TIMEOUT
from keyboard_control import KeyState

TIMEOUT = INPUT_TIMEOUT


def sample_loop(calibration, reverse_trigger, stop, receive):
    while not stop.is_set():
        try:
            decoder = Decoder(calibration, reverse_trigger)
            with leader(calibration) as (port, bus):
                due = time.monotonic()
                while not stop.is_set():
                    sample = decoder.decode(positions(port, bus))
                    GLib.idle_add(receive, sample, None)
                    due = max(due + .01, time.monotonic())
                    stop.wait(due - time.monotonic())
        except Exception as exc:
            GLib.idle_add(receive, None, str(exc))
            stop.wait(1)


def values(row):
    return "   ".join(f"{x:+8.2f}" for x in row)


class Preview:
    def __init__(self, mapping, calibration, *, live=False, arm_only=False):
        self.live = live
        self.arm_only = arm_only
        self.session = self.worker = self.keys = None
        self.fault = None
        self.f_code = None
        if live and Gdk.Display.get_default().__gtype__.name == "GdkX11Display":
            self.keys = KeyState()
        self.mapping = mapping
        self.calibration = calibration
        self.sample = None
        self.error = "等待六轴同步读取与标定核对"
        self.times = deque(maxlen=100)
        self.down = set()
        self.stop = threading.Event()
        mode = ("实机 · 仅 FR5" if arm_only else "实机 · FR5 + EPG40") if live else "只读遥操作预演"
        self.window = Gtk.Window(title=f"SO-101 → FR5  ·  {mode}")
        grid = Gtk.Grid(column_spacing=18, row_spacing=10, margin=20)
        self.window.add(grid)

        def label(text, row, col=0, width=1):
            widget = Gtk.Label(xalign=0)
            widget.set_markup(text)
            grid.attach(widget, col, row, width, 1)
            return widget

        title = (f'<span foreground="#c13131"><b>{mode}    ·    按住 F 会运动</b></span>' if live
                 else "<b>SO-101 主臂    →    FR5 目标预演</b>      只读主臂 · 不连接 FR5 或 EPG40")
        label(title, 0, 0, 4)
        self.link = label("", 1, 0, 4)
        self.link.set_max_width_chars(78)
        self.link.set_line_wrap(True)
        self.mode = label("", 2, 0, 4)
        for col, name in enumerate(("电机", "编码器", "标定范围", "估计角度 / 开度")):
            label(f"<b>{name}</b>", 3, col)
        self.rows = []
        for i, (name, (_, lo, hi)) in enumerate(zip(NAMES, calibration), 1):
            label(f"J{i}   {name}", i+3)
            label(f"{lo} – {hi}", i+3, 2)
            self.rows.append((label("—", i+3, 1), label("—", i+3, 3)))
        label("<b>位置与转角</b>      X / Y / Z  (mm)     ·     J5 或实验 Rz  (°)", 10, 0, 4)
        self.info = []
        names = ("主臂虚拟 TCP", "主臂相对变化", "目标相对变化",
                 "FR5 跟随目标" if live else "FR5 虚拟目标", "扳机 → 夹爪目标" if live else "扳机 → 虚拟夹爪")
        for i, name in enumerate(names):
            label(name, 11+i)
            self.info.append(label("", 11+i, 1, 3))
        self.feedback = label("", 16, 0, 4)
        self.notice = label("实机待命 · 按 F 后读取从臂起点" if live else "", 17, 0, 4)
        self.notice.set_max_width_chars(72)
        self.notice.set_line_wrap(True)
        label("按住 <b>F</b> 接合    ·    <b>L</b> 粗 / 精    ·    <b>空格</b> 停止 / 确认故障    ·    <b>Esc</b> 退出", 18, 0, 4)
        self.window.connect("key-press-event", self.press)
        self.window.connect("key-release-event", self.release)
        self.window.connect("focus-out-event", self.abort)
        self.window.connect("destroy", self.close)
        self.refresh()
        self.timer = GLib.timeout_add(33, self.refresh)
        self.window.show_all()

    def detach(self, abort=False):
        self.mapping.detach()
        if self.session:
            self.session.stop(abort=abort)
            self.notice.set_text("正在停止，等待从臂确认…")

    def abort(self, *_):
        self.detach(abort=True)
        return False

    def close(self, *_):
        self.stop.set()
        self.abort()
        GLib.source_remove(self.timer)
        if Gtk.main_level():
            Gtk.main_quit()

    def in_range(self, sample):
        # The calibrated resting pose can differ by a few encoder counts.
        return all(lo-8 <= code <= hi+8 for code, (_, lo, hi) in zip(sample.raw, self.calibration))

    def begin(self):
        if self.fault or self.session or (self.worker and self.worker.is_alive()):
            return
        if not self.in_range(self.sample):
            self.notice.set_text("主臂超出标定范围，请松 F 调整主臂后重试")
            return
        self.session = Session(self.sample, self.arm_only)
        self.notice.set_text("检查从臂并建立基准，请保持主臂静止")
        self.feedback.set_text("")
        self.worker = threading.Thread(target=self.run, args=(self.session,))
        self.worker.start()

    def run(self, session):
        try:
            message = session.run()
            error = None
        except Exception as exc:
            message = str(exc)
            error = message or type(exc).__name__
        finally:
            session.grip_stop.set()
        print(message, session.stats.summary(), flush=True)
        GLib.idle_add(self.done, message, error)

    def done(self, message, error):
        if self.stop.is_set():
            return
        self.mapping.detach()
        self.session = None
        self.feedback.set_text("")
        self.fault = self.fault or error
        self.notice.set_text(f"故障锁定 · {self.fault} · 确认设备停稳后松 F 按空格" if self.fault
                             else message + " · 松开再按 F 接合")

    def fail(self, message):
        self.fault = message
        self.abort()
        self.notice.set_text(f"停止跟随 · {message}")

    def receive(self, sample, error):
        if self.stop.is_set():
            return
        if sample is not None and time.monotonic() - sample.stamp >= TIMEOUT:
            sample, error = None, "主臂样本过期"
        if sample is None or (self.sample and sample.stamp - self.sample.stamp >= TIMEOUT):
            if self.session and not self.session.released:
                self.fail(error or "主臂断流")
            else:
                self.mapping.detach()
            self.times.clear()
        self.sample, self.error = sample, error
        if sample:
            self.times.append(sample.stamp)
            if not self.live:
                self.mapping.update(sample)
            elif self.session:
                try:
                    if not self.session.released and not self.in_range(sample):
                        raise ValueError("主臂超出标定范围")
                    self.session.feed(sample, self.mapping)
                except Exception as exc:
                    self.fail(str(exc))

    def fresh(self):
        if self.sample and time.monotonic() - self.sample.stamp >= TIMEOUT:
            self.receive(None, "主臂信号中断，已冻结目标")
        return self.sample is not None

    def press(self, _, event):
        key = (Gdk.keyval_name(event.keyval) or "").lower()
        if key == "escape":
            self.window.destroy()
            return True
        if key in self.down:
            return True
        self.down.add(key)
        if key == "space":
            if self.fault and not self.session and "f" not in self.down and self.fresh():
                self.fault = None
                self.mapping.scale = .2
                self.notice.set_text("已确认 · 精调待命，请重新按 F")
            else:
                self.abort()
        elif "space" not in self.down and self.fresh() and not self.fault:
            if key == "f":
                if self.live:
                    if event.state & Gtk.accelerator_get_default_mod_mask() or not self.window.is_active():
                        return True
                    self.f_code = event.hardware_keycode
                    if not self.keys or self.keys.pressed(self.f_code):
                        self.begin()
                else:
                    self.mapping.engage(self.sample)
            elif key == "l":
                if self.session:
                    self.session.toggle(self.mapping)
                else:
                    self.mapping.toggle(self.sample)
        return True

    def release(self, _, event):
        key = (Gdk.keyval_name(event.keyval) or "").lower()
        self.down.discard(key)
        if key == "f":
            self.f_code = None
            self.detach()
        return True

    def refresh(self):
        m = self.mapping
        session = self.session
        if session and not session.released:
            if not self.window.is_active() or (self.keys and not self.keys.pressed(self.f_code)):
                self.abort()
            elif m.anchor is not None:
                self.notice.set_text("实机跟随中 · 松 F 减速脱离，空格中止")
        if self.fresh():
            s = self.sample
            dt = self.times[-1] - self.times[0]
            hz = (len(self.times) - 1) / dt if dt > 0 else 0.
            self.link.set_text(f"标定寄存器匹配    ·    {hz:.1f} Hz    ·    样本年龄 {(time.monotonic()-s.stamp)*1000:.0f} ms")
            for i, (code, value) in enumerate(self.rows):
                _, lo, hi = self.calibration[i]
                code.set_text(str(s.raw[i]) + (" *" if not lo <= s.raw[i] <= hi else ""))
                value.set_text(f"{s.degrees[i]:+.2f}°" if i < 5 else f"{s.opening:.1%}")
            self.info[0].set_text(values((*s.xyz, s.degrees[4])))
        else:
            self.link.set_text(self.error)
            for code, value in self.rows:
                code.set_text("—")
                value.set_text("—")
            self.info[0].set_text("—")
        engaged = m.anchor is not None
        if session and session.started_at is not None:
            stats = session.stats
            xyz = tuple(x+d for x,d in zip(session.monitor.start[:3], stats.actual_xyz))
            actual = (*xyz, stats.start_angle+stats.actual_yaw)
            grip = session.grip_state
            detail = f"EPG 反馈约 {grip.opening:.1f} mm" if grip else "夹爪未接入"
            if grip and grip.status & 8 and grip.status >> 6 in (1, 2):
                detail += " · 接触"
            self.feedback.set_text(f"FR5 反馈  {values(actual)}    {detail}")
        clutch = "已接合" if engaged else "已脱离 · 目标冻结"
        gear = "精调 ×0.2" if m.scale == .2 else "粗调 ×1.0"
        self.mode.set_markup(f"<b>{clutch}     |     {gear}</b>       * 超出标定范围")
        self.info[1].set_text(values(m.delta) if engaged else "—")
        change = tuple(x-y for x,y in zip(m.xyz, m.origin)) if engaged else ()
        self.info[2].set_text(values((*change, m.yaw-m.origin_yaw)) if engaged else "—")
        self.info[3].set_text(f"{values((*m.xyz, m.yaw))}   (Rz {m.rz:+.2f}°)")
        grip = ("已接管" if m.grip_linked else "等待匹配") if engaged else "冻结"
        if engaged and session and m.grip_linked and not session.trigger_moved:
            grip = "已匹配，待拨动"
        opening = f"{self.sample.opening*40:.1f}" if self.sample else "—"
        self.info[4].set_text(f"{opening} mm   →   {m.opening_mm:.1f} mm     {grip}")
        if self.live and not engaged:
            self.info[3].set_text("—")
            self.info[4].set_text(f"{opening} mm   →   脱离")
        if self.live and self.arm_only:
            self.info[4].set_text(f"{opening} mm   →   仅主臂显示")
        return True


def main():
    parser = argparse.ArgumentParser(description="SO-101 遥操作，默认仅预演，实机需显式 --live 并按住 F")
    parser.add_argument("--live", action="store_true", help="允许 ServoJ 与已使能 EPG40 跟随")
    parser.add_argument("--arm-only", action="store_true", help="实机只控制 FR5，不打开 EPG 串口")
    parser.add_argument("--base-yaw", type=float, default=0., help="主臂到 FR5 的水平坐标旋转角，单位度")
    parser.add_argument("--reverse-wrist", action="store_true", help="反向映射 J5")
    parser.add_argument("--reverse-trigger", action="store_true", help="反向映射 J6")
    args = parser.parse_args()
    if args.arm_only and not args.live:
        parser.error("--arm-only 需要 --live")
    try:
        calibration = load_calibration()
        start = numbers(json.loads(START.read_text())["tcp"], 6)
        mapping = Mapping(start, args.base_yaw, args.reverse_wrist)
    except (OSError, KeyError, TypeError, ValueError) as exc:
        parser.error(f"请检查 {CALIBRATION} 和 {START}：{exc}")
    ui = Preview(mapping, calibration, live=args.live, arm_only=args.arm_only)
    worker = threading.Thread(target=sample_loop, args=(calibration, args.reverse_trigger, ui.stop, ui.receive), daemon=True)
    worker.start()
    for sig in (signal.SIGINT, signal.SIGTERM):
        GLib.unix_signal_add(GLib.PRIORITY_HIGH, sig, ui.window.destroy)
    try:
        Gtk.main()
    finally:
        ui.stop.set()
        if ui.session:
            ui.session.stop(abort=True)
        if ui.worker:
            ui.worker.join()
        worker.join(timeout=1)
        if ui.keys:
            ui.keys.close()


if __name__ == "__main__":
    main()
