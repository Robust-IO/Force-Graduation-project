"""Call mark(source) only after receiving a fresh, valid sample."""
import os
from pathlib import Path
import time

CAMERAS = {"261443062945": "D435i", "261143060065": "D435i", "255323074186": "D405"}
SOURCES = ("joints", "ft", "gripper", *CAMERAS)
_runtime = Path(os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}")
FILES = {key: _runtime / f"fr5-{key}.ok" for key in SOURCES}
_last = {}


def mark(source):
    now = time.monotonic()
    if now - _last.get(source, -10) >= 1:
        _last[source] = now
        try:
            FILES[source].touch(mode=0o600)
        except OSError:
            return False
    return True
