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

from internal import gripper
from internal.so101 import CALIBRATION, NAMES, Decoder, leader, load_calibration, positions
from internal.servo_joint import START, numbers
from internal.so101_fk import MAX_TILT_DEG
from internal.teleop_mapping import DEFAULT_BASE_YAW, FINE, COARSE, STAGES, Mapping
from internal.teleop_limits import workspace_from_args
from internal.teleop_live import Session
from internal.servo_control import INPUT_TIMEOUT
from keyboard_control import KeyState

TIMEOUT = INPUT_TIMEOUT
CAL_TOLERANCE = 8
CAL_WARNING = 32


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
    def __init__(self, mapping, calibration, *, live=False, arm_only=False, full_trace=False,
                 workspace=None):
        self.live = live
        if workspace is None:
            workspace = workspace_from_args(None, mapping.stage)
        self.workspace = workspace
        self.full_trace = full_trace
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
        if live and not arm_only:
            mode += f" · 闭合力码 {gripper.CLOSE_FORCE}"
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
        source = "TCP 校正偏航" if mapping.mode == "tcp" else "J5 独立滚转"
        label(f"{title}   ·   {source}", 0, 0, 4)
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
        self.angles = label("", 10, 0, 4)
        self.comparison = label("", 11, 0, 4)
        label("<b>位置与转角</b>      X / Y / Z  (mm)     ·     映射输入或实验 Rz  (°)", 12, 0, 4)
        self.info = []
        names = ("主臂虚拟 TCP", "主臂相对变化", "目标相对变化",
                 "FR5 理想目标" if live else "FR5 虚拟目标", "扳机 → 夹爪目标" if live else "扳机 → 虚拟夹爪")
        for i, name in enumerate(names):
            label(name, 13+i)
            self.info.append(label("", 13+i, 1, 3))
        self.command = label("", 18, 0, 4) if live else None
        self.feedback = label("", 19, 0, 4)
        self.notice = label("实机待命 · 按 F 后读取从臂起点" if live else "", 20, 0, 4)
        self.notice.set_max_width_chars(72)
        self.notice.set_line_wrap(True)
        label("按住 <b>F</b> 接合    ·    <b>L</b> 粗 / 精    ·    <b>空格</b> 停止 / 确认故障    ·    <b>Esc</b> 退出", 21, 0, 4)
        ranges = "   ".join(f"{axis} {lo:g}～{hi:g}" for axis, lo, hi in zip("XYZ", workspace.low, workspace.high))
        label(f"工具 0 调试范围 (mm)   {ranges}   ·   请核对实际净空", 22, 0, 4)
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

    def calibration_error(self, sample):
        errors = []
        for i, (code, (_, lo, hi)) in enumerate(zip(sample.raw, self.calibration, strict=True), 1):
            excess = max(lo - code, code - hi)
            if excess > CAL_TOLERANCE:
                errors.append(f"J{i} {NAMES[i-1]} 读数 {code}，标定 {lo}–{hi}，"
                              f"超出{'下' if code < lo else '上'}界 {excess} 码（容差 {CAL_TOLERANCE} 码）")
                if self.session:
                    self.session.trace.add("calibration", sample.stamp, joint=i, motor=NAMES[i-1],
                                           code=code, low=lo, high=hi, excess=excess, tolerance=CAL_TOLERANCE,
                                           **{f"j{j}": v for j, v in enumerate(sample.raw, 1)})
        if errors:
            return "主臂超出标定范围 · " + " / ".join(errors)

    def begin(self):
        if self.fault or self.session or (self.worker and self.worker.is_alive()):
            return
        error = self.calibration_error(self.sample)
        if error:
            self.notice.set_text(error + " · 请松 F 调整主臂后重试")
            print(error, flush=True)
            return
        self.session = Session(self.sample, self.arm_only, full_trace=self.full_trace,
                               workspace=self.workspace, stage=self.mapping.stage)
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
        failed = bool(error or session.trace.failure)
        if session.trace.failure and session.trace.failure["reason"] != message:
            print(session.trace.failure["reason"], flush=True)
        print(message, session.stats.summary(), session.trace.summary(), sep=" | ", flush=True)
        if failed or session.trace.full or session.pause_reason:
            try:
                path = session.trace.save(error or message, failed=failed)
                print(f"遥操作{'故障' if failed else '会话'}轨迹 · {path}", flush=True)
            except Exception as exc:
                print(f"遥操作轨迹保存失败 · {exc}", flush=True)
        GLib.idle_add(self.done, message, error)

    def done(self, message, error):
        if self.stop.is_set():
            return
        self.mapping.detach()
        self.session = None
        self.command.set_text("")
        self.feedback.set_text("")
        self.fault = self.fault or error
        self.notice.set_text(f"故障锁定 · {self.fault} · 确认设备停稳后松 F 按空格" if self.fault
                             else message + " · 松开再按 F 接合")

    def fail(self, message):
        self.fault = message
        if self.session:
            self.session.trace.fault(message)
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
                try:
                    self.mapping.update(sample)
                except ValueError as exc:
                    self.detach()
                    self.notice.set_text(str(exc))
            elif self.session:
                try:
                    if not self.session.released:
                        problem = self.calibration_error(sample)
                        if problem:
                            raise ValueError(problem)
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
                self.mapping.gear = self.mapping.fine
                self.notice.set_text("已确认 · 精调待命，请重新按 F")
            else:
                self.abort()
        elif "space" not in self.down and self.fresh() and not self.fault:
            if key == "f":
                try:
                    self.mapping.angle(self.sample)
                except ValueError as exc:
                    self.notice.set_text(str(exc))
                    return True
                if self.live:
                    if event.state & Gtk.accelerator_get_default_mod_mask() or not self.window.is_active():
                        return True
                    self.f_code = event.hardware_keycode
                    if not self.keys or self.keys.pressed(self.f_code):
                        self.begin()
                else:
                    self.notice.set_text("")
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
            elif m.anchor is not None and session.follower:
                held = getattr(session.follower, "held", "")
                if session.limit_reason:
                    self.notice.set_text(f"{session.limit_reason} · 已限制本周期增量，松 F 脱离")
                else:
                    self.notice.set_text(f"{held} 已停止追赶 · 松 F 重新接合可重设基准" if held
                                         else "实机跟随中 · 松 F 减速脱离，空格中止")
        elif session and session.pause_reason:
            self.notice.set_text(session.pause_reason + " · 正在停止")
        if self.fresh():
            s = self.sample
            dt = self.times[-1] - self.times[0]
            hz = (len(self.times) - 1) / dt if dt > 0 else 0.
            self.link.set_text(f"标定寄存器匹配    ·    {hz:.1f} Hz    ·    样本年龄 {(time.monotonic()-s.stamp)*1000:.0f} ms")
            for i, (code, value) in enumerate(self.rows):
                _, lo, hi = self.calibration[i]
                margin = min(s.raw[i]-lo, hi-s.raw[i])
                if margin < 0:
                    code.set_markup(f'<span foreground="#c13131"><b>{s.raw[i]}  超出 {-margin} 码</b></span>')
                elif margin <= CAL_WARNING and (lo, hi) != (0, 4095):
                    code.set_markup(f'<span foreground="#b47200"><b>{s.raw[i]}  距边界 {margin} 码</b></span>')
                else:
                    code.set_text(str(s.raw[i]))
                value.set_text(f"{s.degrees[i]:+.2f}°" if i < 5 else f"{s.opening:.1%}")
            heading = "不可用" if s.tcp_yaw is None else f"{s.tcp_yaw:+.2f}°"
            warning = " · 建议调回竖直" if s.tilt > 30 else ""
            if m.mode == "tcp" and s.tilt > MAX_TILT_DEG:
                warning = " · 超限，松 F 调整后重接"
            self.angles.set_text(f"腕轴倾角 {s.tilt:.1f}°{warning}    ·    TCP 连续偏航 {heading}")
            angle = s.tcp_yaw if m.mode == "tcp" else s.degrees[4]
            self.info[0].set_text(values(s.xyz) + ("     —" if angle is None else f"   {angle:+8.2f}"))
            comparison = "按住 F 对照 J5 与 TCP 偏航变化"
            if m.anchor is not None:
                j5 = s.degrees[4] - m.anchor.degrees[4]
                delta = "—" if s.tcp_yaw is None or m.anchor.tcp_yaw is None else f"{s.tcp_yaw-m.anchor.tcp_yaw:+.2f}°"
                comparison = f"ΔJ5 {j5:+.2f}°     ·     ΔTCP 偏航 {delta}     ·     Δ目标 Rz {m.yaw-m.origin_yaw:+.2f}°"
            self.comparison.set_text(comparison)
        else:
            self.link.set_text(self.error)
            self.angles.set_text("—")
            self.comparison.set_text("—")
            for code, value in self.rows:
                code.set_text("—")
                value.set_text("—")
            self.info[0].set_text("—")
        engaged = m.anchor is not None
        if session and session.started_at is not None:
            stats = session.stats
            cmd, yaw = session.command()
            self.command.set_text(f"FR5 已确认指令  {values((*cmd, yaw))}")
            xyz = tuple(x+d for x,d in zip(session.monitor.start[:3], stats.actual_xyz))
            actual = (*xyz, stats.start_angle+stats.actual_yaw)
            grip = session.grip_state
            detail = f"EPG 反馈约 {grip.opening:.1f} mm" if grip else "夹爪未接入"
            if grip and grip.status & 8 and grip.status >> 6 in (1, 2):
                detail += " · 接触"
            self.feedback.set_text(f"FR5 反馈  {values(actual)}    {detail}")
        clutch = "已接合" if engaged else "已脱离 · 目标冻结"
        gear = (f"{m.stage} · {m.gear.name} · XYZ ×{m.gear.xyz_scale:g} · Rz ×{m.gear.yaw_scale:g}"
                f" · 请求上限 {m.gear.speed:g} mm/s、{m.gear.yaw_speed:g}°/s")
        if m.stage in ("tracking", "adaptive"):
            speed, rate = m.gear.limits.speed, m.gear.limits.yaw_speed
            if session and session.follower:
                speed, rate = session.follower.available
            gear += f"\n制动约束上限 {speed:.2f} mm/s、{rate:.2f}°/s · 仍受关节与反馈限制"
            if m.stage == "adaptive" and session and session.follower:
                f = session.follower
                speed = sum(v*v for v in f.velocity[:3])**.5
                measured, omega = session.monitor.feedback_rates
                status = "停止中" if session.released else ("LIMITED" if f.reason else "OK")
                gear += (f"\n{status} · 期望 {f.requested[0]:.1f} → 指令 {speed:.1f} → 反馈 {measured:.1f} mm/s"
                         f" · Rz 指令 {f.velocity[3]:+.1f} → 反馈 {omega:+.1f}°/s"
                         f"\n有效目标 {values(f.reference)} · 参考偏移 {f.drift[0]:.1f} mm / {f.drift[1]:.1f}°")
        if engaged and not self.workspace.contains(m.xyz):
            gear += " · 理想目标越过调试范围"
        self.mode.set_markup(f"<b>{clutch}     |     {gear}</b>" + ("    ·    全程诊断" if self.full_trace else ""))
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
    parser.add_argument("--full-trace", action="store_true", help="实机每次接合保存全程诊断 CSV，默认仅保存故障附近记录")
    parser.add_argument("--mapping", choices=("tcp", "wrist"), default="tcp",
                        help="旋转输入：tcp 为倾斜校正偏航（默认），wrist 为原始 J5 滚转")
    parser.add_argument("--fine-scale", type=float, default=FINE.xyz_scale, help="精调平移倍率（默认 %(default)g）")
    parser.add_argument("--coarse-scale", type=float, default=COARSE.xyz_scale, help="粗调平移倍率（默认 %(default)g）")
    parser.add_argument("--stage", choices=tuple(STAGES), default="baseline",
                        help="adaptive 启用独立轨迹生成与延迟监测，tracking 为旧版。两者请求上限为精调 70、粗调 150 mm/s 和 45°/s，实际受制动、关节和反馈约束")
    parser.add_argument("--workspace", nargs=6, type=float, metavar=("XMIN","XMAX","YMIN","YMAX","ZMIN","ZMAX"),
                        help="经现场核实的工具 0 法兰基坐标范围，单位 mm")
    parser.add_argument("--base-yaw", type=float, default=DEFAULT_BASE_YAW,
                        help="XY 平移映射角（默认 %(default)g°，0° 恢复原方向），不影响 Rz")
    parser.add_argument("--reverse-wrist", action="store_true", help="反转当前映射的旋转方向")
    parser.add_argument("--reverse-trigger", action="store_true", help="反向映射 J6")
    args = parser.parse_args()
    if args.arm_only and not args.live:
        parser.error("--arm-only 需要 --live")
    if args.full_trace and not args.live:
        parser.error("--full-trace 需要 --live")
    try:
        calibration = load_calibration()
        start = numbers(json.loads(START.read_text())["tcp"], 6)
    except (OSError, KeyError, TypeError, ValueError) as exc:
        parser.error(f"请检查 {CALIBRATION} 和 {START}：{exc}")
    try:
        mapping = Mapping(start, args.base_yaw, args.reverse_wrist, mode=args.mapping,
                          fine_scale=args.fine_scale, coarse_scale=args.coarse_scale, stage=args.stage)
        workspace = workspace_from_args(args.workspace, args.stage)
    except ValueError as exc:
        parser.error(str(exc))
    print(f"{mapping.stage} · 精调 ×{mapping.fine.xyz_scale:g} ({mapping.fine.speed:g} mm/s、{mapping.fine.yaw_speed:g}°/s)"
          f" · 粗调 ×{mapping.coarse.xyz_scale:g} ({mapping.coarse.speed:g} mm/s、{mapping.coarse.yaw_speed:g}°/s)"
          f" · 法兰调试范围 {workspace.low} 至 {workspace.high} mm，须核对现场净空", flush=True)
    if mapping.stage in ("tracking", "adaptive"):
        limits = mapping.fine.limits
        print(f"以上为请求上限。制动预算将两档发令限制在 {limits.speed:.2f} mm/s、"
              f"{limits.yaw_speed:.2f}°/s 以内，工作空间保护已开启。", flush=True)
    ui = Preview(mapping, calibration, live=args.live, arm_only=args.arm_only, full_trace=args.full_trace,
                 workspace=workspace)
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
