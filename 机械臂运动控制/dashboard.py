"""Live FR5 and RealSense status panel for Ubuntu."""
import argparse
import os
import socket
from collections import deque
import threading
import time

import gi
gi.require_version("Gtk", "3.0")
gi.require_version("Gst", "1.0")
gi.require_version("GdkPixbuf", "2.0")
from gi.repository import GLib, GdkPixbuf, Gst, Gtk

from internal.cameras import CAPS, SIZE, video_nodes
from internal import gripper
from internal.fr5 import decode, read_packet
from internal.feedback_stream import relay
from internal.heartbeat import CAMERAS, FILES, SOURCES

LABELS = {"gripper": "EPG40   夹爪开度", "joints": "FR5   关节角  °", "ft": "六维力   Fxyz / Txyz",
          **{s: f"{model}   {s}" for s, model in CAMERAS.items()}}
COLORS = {"OK": "#16845b", "Warning": "#b46a00", "Error": "#d43c42", "…": "#818895"}


class Signal:
    def __init__(self):
        self.lock = threading.Lock()
        self.times = deque()
        self.result = ("…", "等待数据")
        self.last = time.monotonic()

    def update(self, state, message, received=True):
        with self.lock:
            self.result = state, message
            if received:
                self.last = time.monotonic()
                self.times.append(self.last)
                self.trim(self.last)
            else:
                self.times.clear()

    def trim(self, now):
        while self.times and self.times[0] < now - 2:
            self.times.popleft()

    def read(self):
        with self.lock:
            now = time.monotonic()
            if self.times and now - self.last > 1:
                self.times.clear()
                self.result = "Error", "信号中断"
            self.trim(now)
            n = len(self.times)
            span = self.times[-1] - self.times[0] if n > 1 else 0
            rate = (n - 1) / span if span else 0
            return self.result, rate


def arm(ip, signals, stop):
    joints, ft = signals["joints"], signals["ft"]
    while not stop.is_set():
        try:
            with socket.create_connection((ip, 20004), timeout=1) as sock, sock.makefile("rb") as stream, relay(ip) as send:
                previous = None
                while not stop.is_set():
                    packet = read_packet(stream)
                    count, (q, _, raw, _), active = decode(packet)
                    send(packet + (sum(packet) % 65536).to_bytes(2, "little"))
                    if count == previous:
                        raise ValueError("控制器帧计数未更新")
                    previous = count
                    joints.update("OK", "  ".join(f"{x:.2f}" for x in q))
                    if not active:
                        ft.update("Error", "ft_sensor_active=0，传感器未激活", False)
                    elif not any(raw):
                        ft.update("Warning", "原始六维力全部为零")
                    else:
                        ft.update("OK", "原始值  " + "  ".join(f"{x:.2f}" for x in raw))
        except (OSError, ValueError) as exc:
            for signal in (joints, ft):
                signal.update("Error", str(exc), False)
            stop.wait(1)


def monitor_gripper(signal, stop):
    while not stop.is_set():
        try:
            with gripper.connect() as port:
                state = gripper.read(port)
            signal.update(*state.display())
        except OSError as exc:
            signal.update("Warning" if exc.errno == 11 else "Error", str(exc), False)
        stop.wait(0.08)


class Camera:
    def __init__(self, box, signal):
        self.box = box
        self.signal = signal
        self.pipeline = None
        self.retry = 0

    def on_frame(self, pad, info):
        buf = info.get_buffer()
        if buf.get_size() != SIZE or buf.has_flags(Gst.BufferFlags.CORRUPTED):
            self.signal.update("Error", "彩色帧不完整", False)
        else:
            data = buf.extract_dup(0, SIZE)
            if data == self.previous:
                self.signal.update("Warning", f"{self.node} 连续两帧完全相同")
            else:
                self.signal.update("OK", f"{self.node}    640 × 480    YUY2")
            self.previous = data
        return Gst.PadProbeReturn.OK

    def close(self):
        if self.pipeline is not None:
            self.pipeline.set_state(Gst.State.NULL)
            self.pipeline = self.sink = self.view = None
            for widget in self.box.get_children():
                widget.destroy()
            self.previous = None

    def poll(self, serial):
        now = time.monotonic()
        if now < self.retry:
            return
        try:
            if self.pipeline is None:
                self.node = video_nodes().get(serial)
                if not self.node:
                    raise RuntimeError("未找到对应序列号的彩色节点")
                self.previous = None
                self.pipeline = Gst.parse_launch(
                    f"v4l2src name=src device={self.node} ! "
                    f"{CAPS} ! "
                    "queue leaky=downstream max-size-buffers=1 ! videoscale ! "
                    "video/x-raw,width=352,height=264 ! videoconvert ! video/x-raw,format=RGB ! "
                    "appsink name=view sync=false max-buffers=1 drop=true")
                src = self.pipeline.get_by_name("src")
                src.get_static_pad("src").add_probe(Gst.PadProbeType.BUFFER, self.on_frame)
                self.sink = self.pipeline.get_by_name("view")
                self.view = Gtk.Image()
                self.box.add(self.view)
                self.view.show()
                self.opened = now
                self.pipeline.set_state(Gst.State.PLAYING)
            bus = self.pipeline.get_bus()
            msg = bus.pop_filtered(Gst.MessageType.ERROR | Gst.MessageType.EOS)
            if msg:
                if msg.type == Gst.MessageType.EOS:
                    raise RuntimeError("视频流结束")
                raise RuntimeError(msg.parse_error()[0].message)
            sample = self.sink.emit("try-pull-sample", 0)
            if sample is not None:
                buf = sample.get_buffer()
                pixels = GLib.Bytes.new(buf.extract_dup(0, buf.get_size()))
                self.view.set_from_pixbuf(GdkPixbuf.Pixbuf.new_from_bytes(
                    pixels, GdkPixbuf.Colorspace.RGB, False, 8, 352, 264, 352 * 3))
            if now - max(self.opened, self.signal.last) > 3:
                raise RuntimeError("视频流超时")
        except (GLib.Error, RuntimeError) as exc:
            self.close()
            text = str(exc)
            busy = "busy" in text.lower() or "忙" in text
            self.signal.update("Warning" if busy else "Error", text, False)
            self.retry = now + 3


def heartbeat_status(age):
    if age < 0:
        return "Warning", "系统时间异常"
    state = "OK" if age < 3 else "Warning" if age < 6 else "Error"
    return state, f"距上次有效样本 {age:.1f} 秒"


class Panel:
    def __init__(self, ip, passive):
        self.ip = ip
        self.passive = passive
        self.rates = {}
        self.boxes = {}
        self.timer = None
        self.workers = []
        self.cameras = {}
        self.rows = {}
        self.window = Gtk.Window(title="插接实验  ·  传感器看板")
        self.window.connect("destroy", self.close)
        self.stop = threading.Event()
        grid = Gtk.Grid(column_spacing=24, row_spacing=20, margin=24)
        self.window.add(grid)
        self.mode = Gtk.Label(xalign=0)
        grid.attach(self.mode, 0, 0, 2, 1)
        self.button = Gtk.Button()
        self.button.connect("clicked", self.switch)
        grid.attach(self.button, 2, 0, 2, 1)
        for i, key in enumerate(SOURCES, 1):
            state, detail = Gtk.Label(xalign=0), Gtk.Label(xalign=0, selectable=True)
            detail.set_size_request(395, -1)
            detail.set_ellipsize(3)
            self.rows[key] = state, detail
            grid.attach(Gtk.Label(label=LABELS[key], xalign=0), 0, i, 1, 1)
            grid.attach(state, 1, i, 1, 1)
            self.rates[key] = Gtk.Label(xalign=1, width_chars=11)
            grid.attach(self.rates[key], 2, i, 1, 1)
            grid.attach(detail, 3, i, 1, 1)
        self.note = Gtk.Label(xalign=0)
        self.video = Gtk.Grid(column_spacing=12, row_spacing=8, column_homogeneous=True)
        for i, serial in enumerate(CAMERAS):
            self.video.attach(Gtk.Label(label=LABELS[serial]), i, 0, 1, 1)
            self.boxes[serial] = Gtk.Box()
            self.boxes[serial].set_size_request(352, 264)
            self.video.attach(self.boxes[serial], i, 1, 1, 1)
        grid.attach(self.video, 0, len(SOURCES) + 1, 4, 1)
        grid.attach(self.note, 0, len(SOURCES) + 2, 4, 1)
        self.window.show_all()
        self.reset()

    def release(self):
        GLib.source_remove(self.timer)
        self.stop.set()
        for camera in self.cameras.values():
            camera.close()
        self.cameras.clear()

    def close(self, *_):
        if self.timer:
            self.release()
        if Gtk.main_level():
            Gtk.main_quit()

    def reset(self):
        self.started = time.monotonic()
        self.button.set_sensitive(True)
        self.button.set_label("切换到直读检查" if self.passive else "切换到采集旁路")
        self.mode.set_markup("<b>采集旁路  ·  每秒检查</b>" if self.passive else "<b>直读检查  ·  实时预览</b>")
        self.note.set_text("不访问设备，等待采集程序上报。3 秒预警，6 秒超时。" if self.passive
                           else f"{self.ip}:20004    近 2 秒接收频率    ·    启动采集前请切换到旁路并等待设备释放。")
        self.video.set_visible(not self.passive)
        for key in SOURCES:
            self.rates[key].set_visible(not self.passive)
            self.show(key, ("…", "等待检查"))
        if self.passive:
            self.timer = GLib.timeout_add_seconds(1, self.tick)
        else:
            Gst.init(None)
            self.stop.clear()
            self.signals = {key: Signal() for key in SOURCES}
            self.workers = [
                threading.Thread(target=arm, args=(self.ip, self.signals, self.stop), daemon=True),
                threading.Thread(target=monitor_gripper, args=(self.signals["gripper"], self.stop), daemon=True),
            ]
            for worker in self.workers:
                worker.start()
            self.cameras = {k: Camera(self.boxes[k], self.signals[k]) for k in CAMERAS}
            self.timer = GLib.timeout_add(33, self.tick)
        self.window.resize(1, 1)
        self.tick()

    def switch(self, *_):
        self.button.set_sensitive(False)
        self.note.set_text("正在释放设备，请稍候…")
        self.release()
        self.timer = None
        self.passive = not self.passive
        GLib.timeout_add(50, self.finish_switch)

    def finish_switch(self):
        if any(worker.is_alive() for worker in self.workers):
            return True
        self.reset()
        return False

    def show(self, key, result):
        state, message = result
        badge, detail = self.rows[key]
        text = message if self.passive else time.strftime("%H:%M:%S   ") + message
        if badge.get_text() == state and detail.get_text() == text:
            return
        badge.set_markup(f'<b><span foreground="{COLORS[state]}">{state}</span></b>')
        detail.set_text(text)
        detail.set_tooltip_text(text)

    def tick(self):
        if self.passive:
            for key, path in FILES.items():
                try:
                    result = heartbeat_status(time.time() - path.stat().st_mtime)
                except FileNotFoundError:
                    result = ("Error" if time.monotonic() - self.started >= 6 else "Warning"), "未收到采集上报"
                except OSError as exc:
                    result = "Error", str(exc)
                self.show(key, result)
        else:
            for key, camera in self.cameras.items():
                camera.poll(key)
            for key, signal in self.signals.items():
                result, hz = signal.read()
                self.show(key, result)
                self.rates[key].set_text(f"{hz:.1f} Hz")
        return True


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--ip", default="192.168.58.2")
    parser.add_argument("--passive", action="store_true")
    args = parser.parse_args()
    os.nice(10)
    panel = Panel(args.ip, args.passive)
    Gtk.main()
