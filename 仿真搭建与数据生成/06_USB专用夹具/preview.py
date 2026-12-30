"""Embed the fixture STL parts and the project's local Three.js for offline review."""

from __future__ import annotations

import json
import struct
from base64 import b64encode
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
REQUIRED = {
    "bracket",
    "upper",
    "lower",
    "mount_hardware",
    "bolts",
    "nuts",
    "body",
    "shell",
    "boot",
    "liner",
}


def build_preview(out: Path, meshes: dict[str, bytes]) -> Path:
    """Write a self-contained preview from binary STL in assembly coordinates, mm."""
    if set(meshes) != REQUIRED:
        raise ValueError(
            f"Expected fixture parts {sorted(REQUIRED)}, got {sorted(meshes)}"
        )
    for name, data in meshes.items():
        if len(data) < 84:
            raise ValueError(f"{name}: binary STL header is missing")
        triangles = struct.unpack_from("<I", data, 80)[0]
        if not triangles or len(data) != 84 + triangles * 50:
            raise ValueError(f"{name}: binary STL is empty or truncated")
    assets = ROOT / "相机支架设计/assets"
    template = Path(__file__).with_name("viewer.html.in").read_text()
    data = {name: b64encode(blob).decode("ascii") for name, blob in meshes.items()}
    html = template.replace("/*THREE*/", (assets / "three.min.js").read_text())
    html = html.replace("/*LICENSE*/", (assets / "three.LICENSE.txt").read_text())
    html = html.replace("/*DATA*/", json.dumps(data).replace("<", r"\u003c"))
    out.mkdir(parents=True, exist_ok=True)
    target = out / "preview.html"
    target.write_text(html)
    return target
