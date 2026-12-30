"""Generate local-only FR5 display meshes from the user's manufacturer STEP file.

Run with the project Pixi cad environment. The physical model remains in arm.py.
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import shutil
import tempfile
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder

ROOT = Path(__file__).resolve().parents[2]
FINEST = ROOT / "FINEST"
SOURCE = ROOT / "相机支架设计/reference/FR5/FR5-V6.0_Model.STEP"
OUTPUT = FINEST / "assets/generated/fr5_arm_local"
CAD_TO_BASE = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
GROUPS = [
    ("fr5_base", "metal", [0]),
    ("fr5_link1", "white", [1]),
    ("fr5_link1", "orange", [2]),
    ("fr5_link1", "steel", [3, 4, 5, 6]),
    ("fr5_link2", "white", [10]),
    ("fr5_link2", "steel", [7, 8, 9, 11, 12, 13, 14, 15]),
    ("fr5_link3", "white", [17, 22]),
    ("fr5_link3", "dark", [18]),
    ("fr5_link3", "orange", [23]),
    ("fr5_link3", "steel", [16, 19, 20, 21]),
    ("fr5_link4", "white", [26]),
    ("fr5_link4", "orange", [24]),
    ("fr5_link4", "steel", [25, 27, 28, 29]),
    ("fr5_link5", "white", [32]),
    ("fr5_link5", "orange", [31]),
    ("fr5_link5", "steel", [30, 33, 34, 35]),
    ("fr5_link6", "metal", [36]),
]
COLORS = {
    "white": [0.88, 0.89, 0.87, 1.0],
    "orange": [0.92, 0.20, 0.055, 1.0],
    "steel": [0.40, 0.43, 0.46, 1.0],
    "metal": [0.58, 0.60, 0.61, 1.0],
    "dark": [0.12, 0.13, 0.14, 1.0],
}


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def arm_module():
    # Load this pure-math module without importing FINEST's MuJoCo package in the CAD environment.
    spec = importlib.util.spec_from_file_location(
        "fr5_math", FINEST / "envs/tasks/fr5/arm.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def zero_frames(arm) -> dict[str, np.ndarray]:
    frames, matrix = {"fr5_base": np.eye(4)}, np.eye(4)
    for i, (a, d, alpha) in enumerate(zip(arm.A, arm.D, arm.ALPHA, strict=True)):
        c, s = np.cos(alpha), np.sin(alpha)
        matrix = matrix @ np.array(
            [[1, 0, 0, a], [0, c, -s, 0], [0, s, c, d], [0, 0, 0, 1.0]]
        )
        frames[f"fr5_link{i + 1}"] = matrix.copy()
    return frames


def axis_checks(solids) -> list[dict]:
    """Verify six zero-pose hinge lines against large analytic cylinders in the STEP."""
    cylinders = []
    for part_id, part in enumerate(solids):
        for face in part.Faces():
            surface = BRepAdaptor_Surface(face.wrapped)
            if surface.GetType() != GeomAbs_Cylinder:
                continue
            cylinder = surface.Cylinder()
            if cylinder.Radius() < 28:
                continue
            axis = cylinder.Axis()
            point, direction = axis.Location(), axis.Direction()
            cylinders.append(
                (
                    part_id,
                    cylinder.Radius(),
                    np.array([point.X(), point.Y(), point.Z()]),
                    np.array([direction.X(), direction.Y(), direction.Z()]),
                )
            )
    expected = [
        ([0, 0, 0], [0, 1, 0]),
        ([0, 152, 0], [0, 0, 1]),
        ([-425, 152, 0], [0, 0, 1]),
        ([-820, 152, 0], [0, 0, 1]),
        ([-820, 152, 102], [0, 1, 0]),
        ([-820, 50, 102], [0, 0, 1]),
    ]
    checks = []
    for joint, (origin, direction) in enumerate(expected, start=1):
        candidates = [
            (float(np.linalg.norm(np.cross(p - origin, direction))), i, r)
            for i, r, p, d in cylinders
            if abs(np.dot(d, direction)) > 0.999999
        ]
        distance, part, radius = min(candidates)
        if distance > 0.05:
            raise ValueError(
                f"STEP joint {joint} axis differs from the nominal DH chain"
            )
        checks.append(
            {
                "joint": joint,
                "origin_cad_mm": origin,
                "axis_cad": direction,
                "nearest_axis_distance_mm": distance,
                "solid": part,
                "cylinder_radius_mm": radius,
            }
        )
    return checks


def build(source: Path, output: Path) -> dict:
    if output.exists():
        raise FileExistsError(f"Local mesh directory already exists: {output}")
    if not source.is_file():
        raise FileNotFoundError(source)
    arm = arm_module()
    frames = zero_frames(arm)
    if not np.allclose(
        frames["fr5_link6"][:3, 3], CAD_TO_BASE @ [-0.820, 0.050, 0.202], atol=1e-12
    ):
        raise ValueError(
            "FR5 DH convention changed; recheck STEP-to-joint registration"
        )
    solids = cq.importers.importStep(str(source)).val().Solids()
    if len(solids) != 37:
        raise ValueError(
            f"Expected the measured V6.0 STEP assembly with 37 solids, got {len(solids)}"
        )
    boxes = np.array(
        [
            [
                getattr(s.BoundingBox(), axis)
                for axis in ("xmin", "xmax", "ymin", "ymax", "zmin", "zmax")
            ]
            for s in solids
        ]
    )
    if (
        not np.allclose(boxes[0], [-74.5, 74.5, 0, 79, -74.5, 74.5], atol=0.02)
        or not np.allclose(boxes[10], [-483, 58, 94, 210, 60, 203.393], atol=0.03)
        or not np.allclose(
            boxes[36], [-860, -779.837, 10, 90.363, 155.2, 202], atol=0.03
        )
    ):
        raise ValueError(
            "Assembly shape differs from inspected STEP; automatic part registration refused"
        )
    if sorted(index for _, _, ids in GROUPS for index in ids) != list(range(37)):
        raise ValueError("Part assignment must use each STEP solid exactly once")
    manifest = {
        "schema": "fr5.local_visuals.v1",
        "local_only": True,
        "source": str(source.resolve()),
        "source_sha256": sha256(source),
        "source_size": source.stat().st_size,
        "cadquery": cq.__version__,
        "trimesh": trimesh.__version__,
        "unit": "m",
        "cad_units": "mm",
        "cad_to_base_rotation": CAD_TO_BASE.tolist(),
        "q_reference_rad": [0.0] * 6,
        "T_base_link_reference": {k: v.tolist() for k, v in frames.items()},
        "tessellation_tolerance_mm": 0.30,
        "angular_tolerance_rad": 0.12,
        "solid_bounds_cad_mm": boxes.tolist(),
        "kinematic_axis_checks": axis_checks(solids),
        "meshes": [],
        "notes": [
            "Manufacturer mesh redistribution permission is unconfirmed; keep local and ignored",
            "Display only; physics masses, inertias, joints and collision envelopes are unchanged",
            "STEP reference flange (-820,50,202) mm maps to nominal DH q=0 tool0 (-.820,-.202,.050) m",
        ],
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = Path(tempfile.mkdtemp(prefix=".fr5_visuals_", dir=output.parent))
    try:
        maximum_error = 0.0
        for body, color, ids in GROUPS:
            transform = frames[body]
            chunks = []
            for i in ids:
                points, triangles = solids[i].tessellate(0.30, 0.12)
                vertices = (
                    np.array([p.toTuple() for p in points]) @ CAD_TO_BASE.T * 0.001
                )
                local = (vertices - transform[:3, 3]) @ transform[:3, :3]
                back = local @ transform[:3, :3].T + transform[:3, 3]
                maximum_error = max(maximum_error, float(np.abs(back - vertices).max()))
                chunks.append(
                    trimesh.Trimesh(local, np.asarray(triangles), process=False)
                )
            mesh = trimesh.util.concatenate(chunks)
            file = f"{body}_{color}.stl"
            mesh.export(temporary / file)
            roundtrip = trimesh.load_mesh(temporary / file, process=False)
            if not np.allclose(roundtrip.bounds, mesh.bounds, atol=1e-7):
                raise ValueError("STL export changed the registered mesh extent")
            manifest["meshes"].append(
                {
                    "body": body,
                    "file": file,
                    "sha256": sha256(temporary / file),
                    "solids": ids,
                    "rgba": COLORS[color],
                    "triangles": len(mesh.faces),
                    "local_bounds_m": mesh.bounds.tolist(),
                }
            )
            print(file, len(mesh.faces), "triangles", flush=True)
        manifest["max_registration_roundtrip_m"] = maximum_error
        (temporary / "manifest.json").write_text(
            json.dumps(manifest, indent=2, ensure_ascii=False) + "\n"
        )
        temporary.rename(output)
    except BaseException:
        shutil.rmtree(temporary)
        raise
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=SOURCE)
    args = parser.parse_args()
    result = build(args.source, OUTPUT)
    print(
        json.dumps(
            {
                "output": str(OUTPUT),
                "meshes": len(result["meshes"]),
                "triangles": sum(m["triangles"] for m in result["meshes"]),
                "source_sha256": result["source_sha256"],
            },
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
