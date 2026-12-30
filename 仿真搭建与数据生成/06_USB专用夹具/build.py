"""EPG40 bolt-on USB-A trial fixture. All CAD lengths in mm, in the FR5 grip frame."""

from __future__ import annotations

import hashlib
import json
import math
from itertools import product
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

import cadquery as cq
import numpy as np
import trimesh
from fit_sheet import print_sheet

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
ASSETS = ROOT / "FINEST/assets/mujoco"
TOOL = ROOT / "相机支架设计"
EPG = TOOL / "reference/EPG40/EPG40-050-0L#-C0024-P40-A##.STEP"
WRIST = TOOL / "打印件/FR5-wrist-v2/assembly.step"
OUT = HERE / "outputs"
O, X, Y, Z = (0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)
MOUNT = list(product((-12, 12), (57, 92)))
BOLTS = list(product((-12, 12), (-8.2, 0.6)))
# Bottom of the two mounting rails clears the slider region even at the stroke extremes.
BACK, INNER, CASE = -56.4, -46.0, -25.0
FRONT, REAR, NOSE = 4.8, -12.2, 7.7
HALF, TOP = 6.4, 18.4
TIP_Z = -8.0
SPINE, SHELF = -15.4, -6.4
STEEL = [0.58, 0.62, 0.67, 1]
COLORS = {
    "bracket": [0.19, 0.34, 0.46, 1],
    "upper": [0.07, 0.57, 0.53, 1],
    "lower": [0.96, 0.51, 0.18, 1],
    "bolts": STEEL,
    "nuts": STEEL,
    "mount_hardware": STEEL,
    "liner": [0.2, 0.22, 0.24, 1],
    "body": [0.88, 0.05, 0.08, 1],
    "shell": [0.74, 0.77, 0.8, 1],
    "boot": [0.94, 0.93, 0.85, 1],
}
# Effective whole-part densities (g/cm³), estimates only. No USB mass in this manifest.
DENSITY = {
    "bracket": 0.85,
    "upper": 0.85,
    "lower": 0.85,
    "liner": 1.1,
    "mount_hardware": 7.85,
    "bolts": 7.85,
    "nuts": 7.85,
}


def require(ok: bool, message: str) -> None:
    if not ok:
        raise ValueError(message)


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, (x0, y0, z0))


def cyl(x, y, z, diameter, length, axis=Z):
    return cq.Solid.makeCylinder(diameter / 2, length, (x, y, z), axis)


def compound(parts):
    return cq.Compound.makeCompound(list(parts))


def tray():
    # Both halves print cavity up. Rotate the second one about Y, never end-for-end.
    outer = [
        (-16, REAR + 1.2),
        (-14.8, REAR),
        (14.8, REAR),
        (16, REAR + 1.2),
        (16, FRONT - 1),
        (15, FRONT),
        (9, FRONT),
        (9, NOSE),
        (-9, NOSE),
        (-9, FRONT),
        (-15, FRONT),
        (-16, FRONT - 1),
    ]
    blank = cq.Workplane("XY", origin=(0, 0, -HALF)).polyline(outer).close().extrude(HALF).val()
    return blank.cut(
        box(-7.05, 7.05, -6.9, 6.9, -3.4, 1),
        box(-3.5, 3.5, REAR - 1, -6.8, -3.4, 1),
        box(-6.35, 6.35, 6.8, NOSE + 1, -2.55, 1),
        *(cyl(x, y, -HALF - 1, 3.5, HALF + 2) for x, y in BOLTS),
    ).clean()


def rails(x0, x1):
    return [
        box(x0, x1, -17.4, -7.2, 49, 98.4),
        box(x0, x1, 7.2, 17.4, 49, 98.4),
        box(x0, x1, -7.2, 7.2, 70.5, 78.5),
    ]


def mount_holes():
    return [cyl(BACK - 1, y, z, 3.5, CASE - BACK + 2, X) for y, z in MOUNT]


def bracket():
    outline = [
        (SPINE, HALF + TIP_Z),
        (FRONT, HALF + TIP_Z),
        (FRONT, 20.4 + TIP_Z),
        (17.4, 44),
        (17.4, 98.4),
        (-17.4, 98.4),
        (-17.4, 43),
        (SPINE, 21.4 + TIP_Z),
    ]
    post = cq.Workplane("YZ", origin=(BACK, 0, 0)).polyline(outline).close().extrude(INNER - BACK).val()
    # Stop on the near side of the plug. A full fork blocked the rear camera at approach.
    beam = box(INNER, SHELF, SPINE, FRONT, HALF, TOP)
    gusset = (
        cq.Workplane("XZ", origin=(0, FRONT, 0))
        .polyline([(INNER, TOP), (INNER + 10, TOP), (INNER, TOP + 10)])
        .close()
        .extrude(FRONT - SPINE)
        .val()
    )
    # A 45° ramp backs the left ear of BOTH trays. The cable runs clear through the centre.
    heel = (
        cq.Workplane("XZ", origin=(0, -12.4, 0))
        .polyline([(-27.2, HALF), (-15.4, -5.4), (-7.6, -5.4), (-7.6, HALF)])
        .close()
        .extrude(3)
        .val()
    )
    shelf = beam.fuse(gusset, heel).translate((0, 0, TIP_Z))
    whole = post.fuse(shelf, *rails(INNER, CASE)).clean()
    return whole.cut(
        *mount_holes(), *(cyl(x, y, HALF + TIP_Z - 1, 3.5, TOP - HALF + 2) for x, y in BOLTS if x < 0)
    ).clean()


def hardware():
    def washer(x, y, z, axis=Z):
        return cyl(x, y, z, 7, 0.5, axis).cut(cyl(x, y, z, 3.2, 0.5, axis))

    mount, bolts, nuts = [], [], []
    for y, z in MOUNT:
        # Simplified external envelopes, no simulated threads or hex sockets.
        mount += [
            cyl(BACK - 3.5, y, z, 5.5, 3, X).fuse(cyl(BACK - 0.5, y, z, 3, 35, X)),
            washer(BACK - 0.5, y, z, X),
        ]
    for x, y in BOLTS:
        top = TOP if x < 0 else HALF
        bolts += [
            cyl(x, y, -HALF - 3.5, 5.5, 3).fuse(cyl(x, y, -HALF - 0.5, 3, 30 if x < 0 else 18)),
            washer(x, y, -HALF - 0.5),
        ]
        nut = (
            cq.Workplane("XY", origin=(x, y, top + 0.5))
            .polygon(6, 11 / math.sqrt(3))
            .extrude(2.4)
            .val()
            .cut(cyl(x, y, top, 3.1, 4))
        )
        nuts += [washer(x, y, top), nut]
    liner = [box(-6.3, 6.3, y - 1.2, y + 1.2, z, z + 0.3) for y, z in product((-4.5, 4.5), (-3.4, 3.1))]
    return {
        "mount_hardware": compound(mount),
        "bolts": compound(bolts),
        "nuts": compound(nuts),
        "liner": compound(liner),
    }


def plug_reference(plug):
    half = plug["body_length"] / 2
    w, h = plug["body_width"] / 2, plug["body_height"] / 2
    sw, sh, length, wall = (
        plug["shell_width"] / 2,
        plug["shell_height"] / 2,
        plug["shell_length"],
        plug["wall"],
    )
    body = box(-w, w, -half, half, -h, h)
    shell = box(-sw, sw, half, half + length, -sh, sh).cut(
        box(-sw + wall, sw - wall, half - 1, half + length + 1, -sh + wall, sh - wall)
    )
    boot = cyl(0, -half - 4, 0, 4.2, 4, Y).fuse(cyl(0, -half - 20, 0, 3.1, 16, Y))
    white = box(
        -sw + wall + 0.075,
        sw - wall - 0.075,
        half + length - plug["insulator_length"],
        half + length,
        sh - wall - plug["insulator_height"],
        sh - wall,
    )
    return {"body": body, "shell": shell, "boot": compound([boot, white])}


def collision_boxes() -> list[dict]:
    """Outer envelopes, omitting internal holes. Preserve the slit, rear exit and metal window."""
    boxes = []

    def add(key, color, x0, x1, y0, y1, z0, z1):
        z = 0 if key in ("rail_l", "rail_r", "bridge", "post") or key.startswith("mount_") else TIP_Z
        a, b = np.array([x0, y0, z0 + z]), np.array([x1, y1, z1 + z])
        require((b > a).all(), key)
        boxes.append(
            {
                "name": "fixture_" + key,
                "pos_m": ((a + b) / 2000).round(9).tolist(),
                "half_m": ((b - a) / 2000).round(9).tolist(),
                "rgba": COLORS[color],
            }
        )

    for name, x0, x1, y0, y1, z0, z1 in [
        ("shelf", BACK, SHELF, SPINE, FRONT, HALF, TOP),
        ("heel", -27.2, -7.6, SPINE, -12.4, -5.4, HALF),
        ("rib", INNER, INNER + 10, SPINE, FRONT, TOP, TOP + 10),
        ("web", BACK, INNER, -17.4, 17.4, TOP, 44 - TIP_Z),
        ("post", BACK, INNER, -17.4, 17.4, 44, 98.4),
        ("rail_l", INNER, CASE, -17.4, -7.2, 49, 98.4),
        ("rail_r", INNER, CASE, 7.2, 17.4, 49, 98.4),
        ("bridge", INNER, CASE, -7.2, 7.2, 70.5, 78.5),
    ]:
        add(name, "bracket", x0, x1, y0, y1, z0, z1)
    for side, sign in [("l", -1), ("r", 1)]:
        for key, inner, outer, y0, y1, h in (
            ("ear", 7.05, 16, REAR, FRONT, HALF),
            ("shoulder", 7.05, 9, FRONT, 6.9, HALF),
            ("rear", 3.5, 7.05, REAR, -6.9, 3.4),
            ("nose", 6.35, 9, 6.9, NOSE, HALF),
        ):
            x0, x1 = sorted((sign * inner, sign * outer))
            add(key + side, "upper", x0, x1, y0, y1, -h, h)
    for key, z0, z1, a, b in [("upper", 3.4, HALF, 2.55, HALF), ("lower", -HALF, -3.4, -HALF, -2.55)]:
        add(key, key, -7.05, 7.05, REAR, 6.9, z0, z1)
        add("lip_" + key, key, -6.35, 6.35, 6.9, NOSE, a, b)
    for i, ((x, y), (my, mz)) in enumerate(zip(BOLTS, MOUNT)):
        top = TOP if x < 0 else HALF
        add(f"nut_{i}", "nuts", x - 3.5, x + 3.5, y - 3.5, y + 3.5, top, top + 4.7)
        add(f"bolt_{i}", "bolts", x - 3.5, x + 3.5, y - 3.5, y + 3.5, -9.9, -HALF)
        add(f"mount_{i}", "mount_hardware", BACK - 3.5, BACK, my - 3.5, my + 3.5, mz - 3.5, mz + 3.5)
    return boxes


def inertia(parts: dict) -> dict:
    # Apply the parallel-axis theorem in mm, then convert kg mm² to kg m².
    mass = {k: parts[k].Volume() * rho / 1e6 for k, rho in DENSITY.items()}
    centers = {k: np.array(parts[k].Center().toTuple()) for k in mass}
    total = sum(mass.values())
    center = sum(m * centers[k] for k, m in mass.items()) / total
    tensor = np.zeros((3, 3))
    for k, m in mass.items():
        r = centers[k] - center
        local = np.array(cq.Shape.matrixOfInertia(parts[k])) * DENSITY[k] / 1e6
        tensor += local + m * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    eigen = np.linalg.eigvalsh(tensor)
    require(0 < eigen[0] and eigen[0] + eigen[1] > eigen[2], "invalid inertia")
    return {
        "mass_kg": round(total, 9),
        "com_m": (center / 1000).round(10).tolist(),
        "fullinertia_kg_m2": (tensor[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]] / 1e6).round(13).tolist(),
        "part_mass_g": {k: round(m * 1000, 4) for k, m in mass.items()},
        "estimated_density_g_cm3": DENSITY,
    }


def mesh_bytes(shape, scale=1.0) -> bytes:
    vertices, faces = shape.tessellate(0.02, 0.12)
    xyz = np.array([p.toTuple() for p in vertices]) * scale
    return trimesh.Trimesh(xyz, faces, process=False).export(file_type="stl")


def export_physics(parts: dict, tip: float) -> dict:
    path = ASSETS / "fr5_fixture"
    path.mkdir(exist_ok=True)
    meshes = []
    for key in DENSITY:
        data = mesh_bytes(parts[key], 0.001)
        (path / (key + ".stl")).write_bytes(data)
        meshes.append(
            {
                "name": "fixture_vis_" + key,
                "file": key + ".stl",
                "rgba": COLORS[key],
                "sha256": hashlib.sha256(data).hexdigest(),
            }
        )
    spec = dict(
        schema="fr5_fixture.v1",
        revision="FDM-01",
        tip_offset_mm=tip,
        tip_z_mm=TIP_Z,
        **inertia(parts),
        boxes=collision_boxes(),
        meshes=meshes,
        frame="grip_frame",
        length_unit="m",
        limitations="Trial geometry. Rigid joint. Effective density estimates. USB, EPG and cable excluded.",
    )
    (path / "fixture.json").write_text(json.dumps(spec, indent=2) + "\n")
    return spec


def solids(dimensions: dict) -> dict:
    lower = tray()
    parts = dict(
        bracket=bracket(),
        lower=lower,
        upper=lower.rotate(O, Y, 180),
        **hardware(),
        **plug_reference(dimensions["measurements"]["plug"]),
    )
    return {
        k: v if k in ("bracket", "mount_hardware") else v.translate((0, 0, TIP_Z)) for k, v in parts.items()
    }


def mount_check(parts) -> dict:
    result = {"epg_reference": "skipped_missing_reference", "wrist_reference": "skipped_missing_reference"}
    assembly = compound([parts[k] for k in DENSITY])
    # The supplied STEP's slide position is unknown. Sweep an extra 20 mm on both sides.
    for key, keepout in (
        ("left", box(-44.5, 24.5, -14, -4, 27, 37.5)),
        ("right", box(-24.5, 44.5, 4, 14, 27, 37.5)),
    ):
        gap = assembly.distance(keepout)
        require(gap > 1, key + " conservative slider sweep")
        result[key + "_slider_gap_mm"] = round(gap, 5)
    if EPG.exists():
        epg = cq.importers.importStep(str(EPG)).val().rotate(O, X, -90).translate((0, 0, 42))
        case = epg.Solids()[3]
        found = set()
        for face in case.Faces():
            if face.geomType() != "CYLINDER":
                continue
            surf = face._geomAdaptor().Cylinder()
            pos = surf.Location()
            if (
                abs(surf.Axis().Direction().X()) > 0.999
                and abs(surf.Radius() - 1.25) < 1e-4
                and face.BoundingBox().xmin < -24.7
                and face.BoundingBox().xlen > 4
            ):
                found.add((round(pos.Y(), 5), round(pos.Z(), 5)))
        require(found == set(MOUNT), f"EPG40 hole pattern changed: {found}")
        # A threaded pair overlaps the untapped Ø2.5 CAD core. Check the plastic contact instead.
        require(parts["bracket"].distance(case) < 1e-5, "side seat does not touch EPG")
        require(parts["bracket"].intersect(epg).Volume() < 1e-6, "EPG overlap")
        result["epg_reference"] = "passed"
        result["epg_cad_holes_yz_mm"] = sorted(found)
    if WRIST.exists():
        wrist = cq.importers.importStep(str(WRIST)).val().translate((0, 0, 130))
        gap = assembly.distance(wrist)
        require(gap > 0, "wrist plate interference")
        result["wrist_reference"] = "passed"
        result["wrist_mount_gap_mm"] = round(gap, 5)
    return result


def swept_gap(boxes, dims, tip, angle_deg=0.0, play=0.0):
    """Conservative bound over the axial approach. All three panel openings are filled."""
    data = dims["measurements"]
    hub, est, socket = data["hub"], data["estimated"], data["socket"]
    top = hub["top_gap"] + socket["height"] / 2
    left = -hub["pitch"] - est["first_a_from_left"]
    bottom = top - hub["height"]
    c, s = math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))
    gaps = {}
    for port in (-hub["pitch"], 0, hub["pitch"]):
        gaps[port] = math.inf
        for item in boxes:
            pos = 1000 * np.array(item["pos_m"]) - [0, tip, TIP_Z]
            half = 1000 * np.array(item["half_m"])
            x, y, z = np.abs(pos) + half
            # Interval bound for Rz(yaw) Rx(pitch) about the tip, not a discrete pose sample.
            inflation = [
                x * (1 - c) + s * (y + s * z),
                x * s + y * (1 - c * c) + z * s,
                z * (1 - c) + y * s,
            ]
            half += inflation
            start = pos - half + [port, 0, 0]
            end = pos + half + [port, dims["seated_mm"] + play, 0]
            separation = np.maximum(
                [left - end[0], -end[1], bottom - end[2]],
                [start[0] - left - hub["width"], 0, start[2] - top],
            )
            gaps[port] = min(gaps[port], float(np.linalg.norm(np.maximum(0, separation))))
    require(min(gaps.values()) > 0, "fixture may hit the hub during insertion")
    return [round(g, 5) for g in gaps.values()]


def verify(parts, dims, tip):
    for i, (key, shape) in enumerate(parts.items()):
        require(shape.isValid() and shape.Volume() > 0, key + " invalid")
        for other in list(parts)[:i]:
            require(shape.intersect(parts[other]).Volume() < 1e-6, key + "/" + other + " overlap")
    # Check that rear and front shoulders actually arrest a displaced body.
    for off in (-0.2, 0.2):
        require(
            parts["lower"].intersect(parts["body"].translate((0, off, 0))).Volume() > 0,
            "USB body bypasses axial stop",
        )
    for x, y in BOLTS:
        stud = cyl(x, y, -HALF + TIP_Z - 1, 3.4, TOP + HALF + 2)
        for item in ("upper", "lower", "bracket"):
            require(stud.intersect(parts[item]).Volume() < 1e-6, "through-bolt bore")
    report = mount_check(parts)
    envelope = collision_boxes()
    bounds = []
    for item in envelope:
        p, r = np.asarray(item["pos_m"]) * 1000, np.asarray(item["half_m"]) * 1000
        bounds.append(box(*np.column_stack((p - r, p + r)).ravel()))
    # Internal shims and the threaded part inside the EPG are not exterior collisions.
    for key in ("upper", "lower", "bracket", "bolts", "nuts", "mount_hardware"):
        part = parts[key]
        if key == "mount_hardware":
            part = part.intersect(box(-100, CASE, -50, 50, 0, 120))
        require(part.cut(*bounds).Volume() < 1e-5, key + " escapes collision proxy")
    report["external_collision_coverage"] = "passed"
    report["swept_hub_gap_per_port_mm"] = swept_gap(envelope, dims, tip)
    report["yaw_pitch_1deg_axial_0.15mm_gap_lower_bound_mm"] = swept_gap(envelope, dims, tip, 1, 0.15)
    cams = json.loads((ASSETS / "fr5_usb/cameras.json").read_text())["cameras"]
    assembly = compound([parts[k] for k in DENSITY])
    for key in ("camera_0", "camera_1"):
        origin = np.array(cams[key]["T_stage_camera"])[:3, 3] * 1000
        vector = origin - [0, tip, TIP_Z]
        path = cyl(0, tip, TIP_Z, 0.1, np.linalg.norm(vector), vector.tolist())
        gap = assembly.distance(path)
        require(gap > 0, key + " optical line blocked")
        report[key + "_tip_ray_gap_mm"] = round(gap, 5)
    return report


def print_part(directory, name, obj):
    bottom = obj.BoundingBox()
    obj = obj.translate((-(bottom.xmin + bottom.xmax) / 2, -(bottom.ymin + bottom.ymax) / 2, -bottom.zmin))
    stl = directory / (name + ".stl")
    step = directory / (name + ".step")
    stl.write_bytes(mesh_bytes(obj))
    obj.exportStep(str(step))
    imported = cq.importers.importStep(str(step)).val()
    require(
        imported.isValid()
        and len(imported.Solids()) == 1
        and abs(imported.Volume() / obj.Volume() - 1) < 1e-5,
        name + " STEP readback",
    )
    mesh = trimesh.load_mesh(stl)
    require(
        mesh.is_volume
        and mesh.body_count == 1
        and mesh.is_watertight
        and abs(mesh.bounds[0, 2]) < 1e-5
        and abs(mesh.volume / obj.Volume() - 1) < 0.002,
        name + " invalid STL topology, bed plane or volume",
    )
    return {
        "size_mm": mesh.extents.round(4).tolist(),
        "volume_cm3": round(obj.Volume() / 1000, 4),
        "triangles": len(mesh.faces),
        "watertight": True,
    }


def build() -> None:
    dims = json.loads((ASSETS / "fr5_usb/dimensions.json").read_text())
    plug = dims["measurements"]["plug"]
    tip = plug["body_length"] / 2 + plug["shell_length"]
    parts = solids(dims)
    report = verify(parts, dims, tip)
    directory = OUT / "FDM-01"
    directory.mkdir(exist_ok=True, parents=True)
    coupon = rails(CASE - 2.4, CASE)
    gauge = coupon[0].fuse(*coupon[1:]).cut(*mount_holes()).clean()
    report["prints"] = {
        "00_hole_gauge_x1": print_part(directory, "00_hole_gauge_x1", gauge.rotate(O, Y, -90)),
        "01_pocket_x2": print_part(directory, "01_pocket_x2", parts["lower"]),
        "02_bracket_x1": print_part(directory, "02_bracket_x1", parts["bracket"].rotate(O, Y, -90)),
    }
    assy = cq.Assembly(name="FDM_01")
    for name, obj in parts.items():
        assy.add(obj, name=name, color=cq.Color(*COLORS[name]))
    export = directory / "assembly_reference_only.step"
    assy.export(str(export))
    check = cq.importers.importStep(str(export)).val()
    require(
        check.isValid() and len(check.Solids()) == sum(len(v.Solids()) for v in parts.values()),
        "STEP assembly readback",
    )
    spec = export_physics(parts, tip)
    report["nominal_tip_grip_mm"] = [0, tip, TIP_Z]
    report["estimated_fixture_mass_g"] = round(1000 * spec["mass_kg"], 3)
    report["estimated_com_grip_mm"] = (np.array(spec["com_m"]) * 1000).round(5).tolist()
    report["box_count"] = len(spec["boxes"])
    text = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
    (directory / "checks.json").write_text(text + "\n")
    print(text)
    print_sheet()
    files = [OUT / "FDM-01_试装核对单.pdf", HERE / "试装说明.md", directory / "checks.json", export]
    files.extend(directory / (name + ext) for name in report["prints"] for ext in (".stl", ".step"))
    if (TOOL / "assets/three.min.js").exists() and (TOOL / "assets/three.LICENSE.txt").exists():
        from preview import build_preview

        files.append(build_preview(OUT, {key: mesh_bytes(v) for key, v in parts.items()}))
    else:
        print("未找到本机 Three.js 和许可，跳过网页预览生成。")
    archive = OUT / "USB-A_FDM-01_试装包.zip"
    with ZipFile(archive, "w", ZIP_DEFLATED) as bundle:
        for path in files:
            bundle.write(path, path.name)
    with ZipFile(archive) as bundle:
        require(bundle.testzip() is None, "trial archive verification failed")
    print(archive)


if __name__ == "__main__":
    build()
