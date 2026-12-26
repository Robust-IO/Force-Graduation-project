"""Identify the color streams by camera serial number and UVC interface."""
from pathlib import Path

from .heartbeat import CAMERAS

SIZE = 640 * 480 * 2
CAPS = "video/x-raw,format=YUY2,width=640,height=480,framerate=30/1"


def video_nodes():
    nodes = {}
    for entry in Path("/sys/class/video4linux").glob("video*"):
        try:
            interface = (entry / "device").resolve()
            serial = (interface.parent / "serial").read_text().strip()
            # D405 color is on the third stream of the depth interface.
            target = ("1.0", "4") if CAMERAS.get(serial) == "D405" else ("1.3", "0")
            if serial in CAMERAS and (interface.name.split(":")[-1], (entry / "index").read_text().strip()) == target:
                nodes[serial] = "/dev/" + entry.name
        except OSError:
            continue
    return nodes
