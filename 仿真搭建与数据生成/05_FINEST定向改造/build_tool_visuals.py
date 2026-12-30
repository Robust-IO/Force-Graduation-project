"""Build optional local-only EPG40 and printed wrist-mount visual meshes."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUTPUT = ROOT / "FINEST/assets/generated/fr5_tool_local"
EPG = ROOT / "相机支架设计/reference/EPG40/EPG40-050-0L#-C0024-P40-A##.STEP"
MOUNT = ROOT / "相机支架设计/打印件/FR5-wrist-v2/assembly.step"
DIMENSIONS = ROOT / "FINEST/assets/mujoco/fr5_usb/dimensions.json"


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def export_visuals(output: Path, epg: Path = EPG, mount: Path = MOUNT) -> dict:
    """Read the matched local STEP files and preserve original mm assembly coordinates."""
    epg_solids = cq.importers.importStep(str(epg)).val().Solids()
    mounts = cq.importers.importStep(str(mount)).val().Solids()
    if len(epg_solids) != 11 or len(mounts) != 3:
        raise ValueError(
            "Expected the verified 11-part EPG40 and 3-part assembled wrist mount"
        )
    spec = json.loads(DIMENSIONS.read_text())
    measurements = spec["measurements"]
    plate = measurements["wrist"]["plate_to_grip"]
    adapter = measurements["wrist"]["adapter"]
    pad_center = (
        measurements["plug"]["body_width"] + measurements["estimated"]["finger_width"]
    ) / 2
    # Source EPG case spans x ±25, y -72..0, z ±17.5 mm, with sliders at y 4.5..15.
    body = epg_solids[3].BoundingBox()
    if not np.allclose([body.xlen, body.ylen, body.zlen], [50, 65, 35], atol=0.01):
        raise ValueError("EPG40 source does not match the verified 50x35 mm case")
    output.mkdir(parents=True, exist_ok=False)
    records = []
    source_to_grip = np.array(
        [[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, plate - adapter - 72], [0, 0, 0, 1.0]]
    )

    def save(solid, name, transform, parent, rgba, source):
        vertices, faces = solid.tessellate(0.12, 0.18)
        xyz = np.array([point.toTuple() for point in vertices])
        xyz = (xyz @ transform[:3, :3].T + transform[:3, 3]) / 1000
        mesh = trimesh.Trimesh(vertices=xyz, faces=np.array(faces), process=False)
        filename = name + ".stl"
        mesh.export(output / filename)
        records.append(
            {
                "name": name,
                "file": filename,
                "parent": parent,
                "rgba": rgba,
                "source": source,
                "sha256": digest(output / filename),
                "vertices": len(xyz),
                "triangles": len(faces),
                "bounds_m": mesh.bounds.tolist(),
                "source_to_parent_mm": transform.tolist(),
            }
        )

    for i, solid in enumerate(epg_solids):
        transform = source_to_grip.copy()
        parent = "downstream"
        if i in (1, 2):
            parent = "left" if i == 1 else "right"
            transform[0, 3] -= -pad_center if i == 1 else pad_center
        color = (
            [0.055, 0.061, 0.068, 1.0] if i in (0, 1, 2, 5) else [0.19, 0.21, 0.23, 1.0]
        )
        if i == 4:
            color = [0.11, 0.64, 0.87, 1.0]
        elif i in (6, 7, 8, 9, 10):
            color = [0.46, 0.49, 0.51, 1.0]
        save(solid, f"epg_part_{i}", transform, parent, color, "epg")
    transform = np.eye(4)
    transform[2, 3] = plate
    for i, solid in enumerate(mounts):
        save(
            solid,
            f"printed_mount_{i}",
            transform,
            "downstream",
            [0.80, 0.84, 0.85, 0.76],
            "mount",
        )
    manifest = {
        "schema": "fr5_tool_local_visuals.v1",
        "length_unit": "m",
        "sources": {
            "epg": {
                "path": str(epg.resolve()),
                "sha256": digest(epg),
                "designation": "EPG40-050-0L#-C0024-P40-A##, matched drawing Rev B",
            },
            "mount": {
                "path": str(mount.resolve()),
                "sha256": digest(mount),
                "designation": "FR5-wrist-v2 assembled parts",
            },
        },
        "dimensions_sha256": digest(DIMENSIONS),
        "meshes": records,
        "limitations": [
            "local vendor mesh, distribution permission not established",
            "source slider placement preserves supplied CAD nominal opening",
            "custom finger extensions use existing measured proxies",
            "camera hand-eye transforms remain independent simulation estimates",
        ],
    }
    (output / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n"
    )
    return manifest


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--epg", type=Path, default=EPG)
    parser.add_argument("--mount", type=Path, default=MOUNT)
    args = parser.parse_args()
    result = export_visuals(args.output, args.epg, args.mount)
    print(args.output, len(result["meshes"]), "visual-only meshes")
