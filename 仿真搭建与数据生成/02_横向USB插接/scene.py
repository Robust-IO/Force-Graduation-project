"""Horizontal, pre-grasped USB-A test rig. Dimensions in mm, MJCF in SI."""

import itertools
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

HERE = Path(__file__).resolve().parent
D = json.loads((HERE / "dimensions.json").read_text())
P, S, H, R, T, W, E = (D[key] for key in ("plug", "socket", "hub", "rack", "table", "wrist", "estimated"))
PORT_Z = R["barrier_z"][1] + H["above_barrier"] - H["top_gap"] - S["height"] / 2
SEATED = P["shell_length"] - S["exposed_at_seated"]
FIRST = P["shell_length"] - S["exposed_at_first_resistance"]
PLATE = W["plate_to_grip"]
FLANGE = PLATE + W["plate"] + sum(W["sensor_slices"])
JAW_HALF = E["finger_depth"] / 2
APPROACH = 8.0
FREQ = 1000
KP = 9500.0
BLACK, SILVER, STEEL = ".09 .10 .13 1", ".73 .75 .77 1", ".51 .55 .59 1"
RED, BLUE, WHITE = ".78 .075 .09 1", ".06 .28 .59 1", ".93 .91 .84 1"
VIS = {"contype": "0", "conaffinity": "0", "group": "2"}
FIX = {"contype": "1", "conaffinity": "0"}
HAND = {"contype": "2", "conaffinity": "1"}
PLUG = {"contype": "4", "conaffinity": "3"}


def vec(xs, scale=1):
    return " ".join(f"{x * scale:.12g}" for x in xs)


def mm(*xs):
    return vec(xs, 0.001)


def box(parent, name, xyz, size, color, mask=VIS, **kwargs):
    return ET.SubElement(
        parent,
        "geom",
        type="box",
        name=name,
        pos=mm(*xyz),
        size=vec(size, 0.0005),
        rgba=color,
        **mask,
        **kwargs,
    )


def cylinder(parent, name, a, b, radius, color, mask=VIS, kind="cylinder"):
    ET.SubElement(parent, "geom", type=kind, name=name, fromto=mm(*a, *b), size=mm(radius), rgba=color, **mask)


def fixture(world):
    """+X to the right facing the ports, +Y into the hub, +Z up, table at Z=0."""
    cx = H["width"] / 2 - E["first_a_from_left"] - H["pitch"]
    rack_x = cx - E["hub_center_on_rack"]
    front = E["hub_overhang"]
    back = front + R["depth"]
    floor = front - T["front_clear"] + T["depth"] / 2
    box(
        world,
        "table",
        (rack_x, floor, -T["height"] / 2),
        (T["width"], T["depth"], T["height"]),
        ".82 .69 .54 1",
        FIX,
    )
    for name, y, z, depth in [
        ("shelf", (front + back) / 2, R["shelf_z"], R["depth"] - 16),
        ("rail", front + 9, R["barrier_z"], 6),
        ("rear", back - 9, R["barrier_z"], 6),
    ]:
        box(world, name, (rack_x, y, sum(z) / 2), (R["width"] - 16, depth, z[1] - z[0]), RED, FIX)
    r = R["tube_diameter"] / 2
    rad = R["depth"] / 2 - r
    h = R["height"] - r - rad
    for i, sign in enumerate((-1, 1)):
        x = rack_x + sign * (R["width"] / 2 - r)
        for j, y in enumerate((front + r, back - r)):
            cylinder(world, f"post_{i}_{j}", (x, y, 0), (x, y, h), r, RED, FIX)
        arc = [
            (x, (front + back) / 2 + rad * math.cos(a), h + rad * math.sin(a))
            for a in np.linspace(0, math.pi, 15)
        ]
        for j, (a, b) in enumerate(itertools.pairwise(arc)):
            cylinder(world, f"arc_{i}_{j}", a, b, r, RED, FIX, "capsule")
    box(world, "curtain", (0, back + 120, 60), (3200, 5, 2700), ".07 .41 .20 1")
    box(world, "side_drape", (510, -260, 60), (6, 2600, 2700), ".07 .42 .20 1")
    box(world, "floor", (0, 0, -T["height"] - 5), (2200, 2200, 10), ".59 .59 .56 1")
    # Upper bridge and clamps are approximate; only the measured beams define clearance.
    for j, sign in enumerate((-1, 1)):
        x = rack_x + sign * (R["width"] / 2 - 35)
        cylinder(world, f"clamp_{j}", (x, back - 21, 65), (x, back - 21, 215), 4, BLACK, FIX)
        cylinder(world, f"foot_{j}", (x, back - 21, 65), (x, back - 21, 70), 11, BLACK, FIX)
    # A real through opening for each USB-A. No solid visual mesh across a port.
    hub = ET.SubElement(world, "body", name="hub", pos=mm(0, 0, PORT_Z))
    width, top, bottom = H["width"], H["top_gap"] + S["height"] / 2, H["bottom_gap"] + S["height"] / 2
    left, right = cx - width / 2, cx + width / 2
    pitch = H["pitch"]
    for prefix, y0, y1, extra, color in [
        ("bezel", 0, S["recess"], E["bezel_extra_each_side"], SILVER),
        ("socket", S["recess"], SEATED, 0, STEEL),
    ]:
        y, depth = (y0 + y1) / 2, y1 - y0
        w, h = S["width"] / 2 + extra, S["height"] / 2 + extra
        for key, lo, hi in (("top", h, top), ("bottom", -bottom, -h)):
            box(hub, f"{prefix}_{key}", (cx, y, (lo + hi) / 2), (width, depth, hi - lo), color, FIX)
        for j, (a, b) in enumerate([(left, -pitch - w), (-pitch + w, -w), (w, pitch - w), (pitch + w, right)]):
            box(hub, f"{prefix}_web_{j}", ((a + b) / 2, y, 0), (b - a, depth, 2 * h), color, FIX)
    box(
        hub,
        "stop",
        (cx, (H["depth"] + SEATED) / 2, (top - bottom) / 2),
        (width, H["depth"] - SEATED, H["height"]),
        ".44 .46 .49 1",
        FIX,
    )
    for i, x in enumerate((-pitch, 0, pitch)):
        ET.SubElement(hub, "site", name=f"entry_{i}", pos=mm(x, 0, 0), size=".0001", rgba="0 0 0 0")
        t = E["tongue_start_from_face"]
        z = S["height"] / 2 - S["tongue_top_gap"]
        box(
            hub,
            f"tongue_{i}",
            (x, (SEATED + t) / 2, z - S["tongue_thickness"] / 2),
            (S["width"] - 2 * S["tongue_side_gap"], SEATED - t, S["tongue_thickness"]),
            BLUE,
            FIX,
        )
        # shortcut: symmetric retention springs model the measured onset only, pending force curves.
        radius, intrusion = E["spring_radius"], E["spring_intrusion"]
        y = FIRST + math.sqrt(2 * radius * intrusion - intrusion**2)
        for sign in (-1, 1):
            label = f"spring_{i}_{sign}"
            spring = ET.SubElement(
                hub,
                "body",
                name=label,
                gravcomp="1",
                pos=mm(x, y, sign * (P["shell_height"] / 2 + radius - intrusion)),
            )
            ET.SubElement(spring, "inertial", pos="0 0 0", mass=".0015", diaginertia="1e-8 1e-8 1e-8")
            ET.SubElement(
                spring,
                "joint",
                name=label,
                type="slide",
                axis=vec((0, 0, sign)),
                stiffness=str(E["spring_stiffness_N_m"]),
                damping="2.5",
            )
            for side in (-1, 1):
                cylinder(
                    spring,
                    f"{label}_{side}",
                    (3 * side - 0.65, 0, 0),
                    (3 * side + 0.65, 0, 0),
                    radius,
                    SILVER,
                    FIX,
                    "capsule",
                )
        for j in range(5):
            box(
                hub,
                f"trace_{i}_{j}",
                (x + 2.05 * (j - 2), t + 2, z + 0.008),
                (0.86, 3.6, 0.016),
                ".78 .62 .28 1",
            )
        box(hub, f"back_{i}", (x, SEATED - 0.01, 0), (S["width"], 0.02, S["height"]), BLACK)
    cylinder(
        hub, "type_c", (-pitch * 2 - 2.8, -0.02, 0), (-pitch * 2 + 2.8, -0.02, 0), 1.5, BLACK, kind="capsule"
    )
    cylinder(hub, "screw", (cx, H["depth"], -7), (cx, H["depth"] + 9, -7), 2.0, STEEL)
    cylinder(hub, "knob", (cx, H["depth"] + 9, -7), (cx, H["depth"] + 13, -7), 3.6, BLACK)


def plug(world, pose, clearance, flipped=False):
    """Free plug, grasped by two actuated pads. Arc strips leave the narrow bore open."""
    x, y, z, yaw = pose
    body = ET.SubElement(
        world, "body", name="plug", pos=mm(x, y, z), euler=vec((0, math.pi if flipped else 0, yaw))
    )
    ET.SubElement(body, "freejoint", name="plug_free")
    ET.SubElement(
        body,
        "inertial",
        pos=mm(0, -15, 0),
        mass=str(E["plug_mass_kg"]),
        diaginertia="0.0000008 0.00000012 0.0000008",
    )
    ET.SubElement(body, "site", name="tip", size=".0001", rgba="0 0 0 0")
    w, h, t, r, l = P["shell_width"], P["shell_height"], P["wall"], E["shell_radius"], P["shell_length"]
    for s in (-1, 1):
        box(body, f"shell_z{s}", (0, -l / 2, s * (h - t) / 2), (w - 2 * r, l, t), SILVER, PLUG)
        box(body, f"shell_x{s}", (s * (w - t) / 2, -l / 2, 0), (t, l, h - 2 * r), SILVER, PLUG)
        for q in (-1, 1):
            for j in range(3):
                a = (j + 0.5) * math.pi / 6
                dx, dz = s * math.cos(a), q * math.sin(a)
                mid = r * math.cos(math.pi / 12) - t / 2
                center = (s * (w / 2 - r) + dx * mid, -l / 2, q * (h / 2 - r) + dz * mid)
                box(
                    body,
                    f"corner_{s}_{q}_{j}",
                    center,
                    (t, l, 2 * r * math.sin(math.pi / 12)),
                    SILVER,
                    PLUG,
                    euler=vec((0, -math.atan2(dz, dx), 0)),
                )
        box(body, f"detent_{s}", (s * 3, -5.3, h / 2 + 0.006), (2.1, 1.8, 0.012), ".22 .24 .23 1")
    # Visible white insert and a separate rigid effective contact envelope.
    iz = h / 2 - t
    il = P["insulator_length"]
    ih = P["insulator_height"]
    box(body, "white", (0, -il / 2, iz - ih / 2), (w - 2 * t - 0.15, il, ih), WHITE)
    box(
        body,
        "insulator",
        (0, -il / 2, iz - (ih - clearance) / 2),
        (w - 2 * t - 0.15, il, ih - clearance),
        "1 1 1 0",
        PLUG,
    )
    for j in range(4):
        box(body, f"pin_{j}", ((j - 1.5) * 2.5, -5.5, iz - ih - 0.012), (1.1, 9, 0.024), ".72 .57 .25 1")
    length = P["body_length"]
    box(
        body,
        "red_tape",
        (0, -l - length / 2, 0),
        (P["body_width"], length, P["body_height"]),
        ".87 .025 .065 1",
        PLUG,
        friction="1.15 .001 .0001",
        condim="6",
    )
    end = -l - length
    cylinder(body, "boot", (0, end, 0), (0, end - 4, 0), 2.1, WHITE)
    cylinder(body, "tail", (0, end - 4, 0), (0, end - E["wire_tail"], -0.65), 1.55, WHITE)


def hand(world, actuators, origin):
    """Position-controlled XYZ/Rz stage. Both fingers slide and the plug has a free joint."""
    root = ET.SubElement(world, "body", name="stage", pos=mm(*origin))
    ET.SubElement(root, "inertial", pos=mm(0, 0, FLANGE + 25), mass=".25", diaginertia=".001 .001 .001")
    for name, axis in (("x", "1 0 0"), ("y", "0 1 0"), ("z", "0 0 1"), ("yaw", "0 0 1")):
        rot = name == "yaw"
        ET.SubElement(root, "joint", name=name, type="hinge" if rot else "slide", axis=axis)
        ET.SubElement(
            actuators,
            "position",
            name=name,
            joint=name,
            kp="18" if rot else str(KP),
            kv=".45" if rot else "183",
        )
    # The load cell is above the gripper, both cameras, plate and adapter.
    body = ET.SubElement(root, "body", name="downstream")
    ET.SubElement(
        body, "inertial", pos=mm(0, 0, 92), mass=str(E["downstream_mass_kg"]), diaginertia=".005 .004 .0027"
    )
    for name, z in [("ft", PLATE + E["sensor_above_plate_bottom"]), ("grip", 0), ("flange", FLANGE)]:
        ET.SubElement(body, "site", name=name, pos=mm(0, 0, z), size=".0001", rgba="0 0 0 0")
    level = PLATE + W["plate"]
    for i, h in enumerate(reversed(W["sensor_slices"])):
        cylinder(
            body,
            f"cell_{i}",
            (0, 0, level),
            (0, 0, level + h),
            31.5 if i == 0 else 40,
            BLACK if i == 2 else SILVER,
        )
        level += h
    for i, h in enumerate(reversed(W["j6_slices"])):
        cylinder(
            root,
            f"joint6_{i}",
            (0, 0, level),
            (0, 0, level + h),
            32 if i == 0 else 41,
            STEEL if i == 0 else ".09 .85 .53 1" if i == 2 else SILVER,
        )
        level += h
    cylinder(root, "joint6_cap", (0, 0, level), (0, 0, level + 62), 41, WHITE)
    cylinder(root, "wrist_elbow", (0, 27, level + 54), (0, -94, level + 54), 40, WHITE)
    cylinder(root, "elbow_trim", (0, -94, level + 54), (0, -101, level + 54), 40, RED)
    cylinder(root, "wrist_face", (0, -101, level + 54), (0, -104, level + 54), 35, SILVER)
    cylinder(body, "adapter", (0, 0, PLATE - W["adapter"]), (0, 0, PLATE), 40, STEEL, HAND)
    # Collision envelopes stay fixed when only the optical calibration changes.
    plate_color = ".79 .84 .87 .83"
    box(body, "bridge", (0, 0, PLATE + W["plate"] / 2), (63, 100, W["plate"]), plate_color, HAND)
    for i, (x, y, z, tilt, az) in enumerate(((33.3, 68, 83, 49.065, 0), (55.56, -72.49, 80, 43.504, 16))):
        angle = math.radians(az)
        pitch = math.radians(tilt)
        right = np.array([math.cos(angle), math.sin(angle), 0.0])
        forward = np.array([-right[1], right[0], 0.0]) * math.cos(pitch) * (1 if i else -1)
        forward[2] = -math.sin(pitch)
        down = np.cross(forward, right)
        basis = vec([*right, *down])
        lens = np.array([x, y, z])
        box(body, f"camera_body_{i}", lens - 12.5 * forward, (90, 25, 25), SILVER, HAND, xyaxes=basis)
        box(body, f"glass_{i}", lens - 0.25 * forward, (87, 22, 0.4), BLACK, xyaxes=basis)
        for j, dx in enumerate((-32.5, -16, 11, 32.5)):
            a = lens + right * dx
            cylinder(body, f"lens_{i}_{j}", a, a + 0.2 * forward, 4.5, ".10 .15 .19 1")
        bracket = lens - 25 * forward
        box(
            body,
            f"mount_{i}",
            (bracket[0], bracket[1], (PLATE + bracket[2]) / 2),
            (57, 14, PLATE - bracket[2]),
            plate_color,
            HAND,
            euler=vec((0, 0, angle)),
        )
        box(
            body,
            f"wing_{i}",
            (bracket[0] * 0.72, bracket[1] * 0.75, PLATE + 2),
            (65, 70, 4),
            plate_color,
            HAND,
            euler=vec((0, 0, angle)),
        )
    bottom = PLATE - W["adapter"] - W["gripper_body"]
    box(body, "epg40", (0, 0, bottom + W["gripper_body"] / 2), (54, 36, W["gripper_body"]), BLACK, HAND)
    box(body, "epg40_face", (0, -18.1, bottom + 45), (45, 0.3, 60), ".20 .21 .22 1")
    for face in (-1, 1):
        for j in range(3):
            cylinder(
                body,
                f"bolt_{face}_{j}",
                (face * 27, 0, bottom + 18 + j * 20),
                (face * 27.4, 0, bottom + 18 + j * 20),
                2.0,
                STEEL,
            )
        box(body, f"epg_cap_{face}", (0, face * 18.2, bottom + 10), (52, 0.4, 16), ".13 .14 .15 1")
    for s in (-1, 1):
        name = "left" if s == -1 else "right"
        x = s * (P["body_width"] + E["finger_width"]) / 2
        finger = ET.SubElement(body, "body", name=name, pos=mm(x, 0, 0))
        ET.SubElement(finger, "joint", name=name, type="slide", axis=vec((s, 0, 0)), range="-.006 .013")
        ET.SubElement(finger, "inertial", pos=mm(0, 0, 12), mass=".023", diaginertia=".000002 .000002 .0000006")
        ET.SubElement(actuators, "position", name=name, joint=name, kp="2000", kv="12")
        h = bottom + E["finger_below"]
        box(
            finger,
            name + "_pad",
            (0, 0, bottom - h / 2),
            (E["finger_width"], E["finger_depth"], h),
            BLACK,
            HAND,
            friction="1.15 .001 .0001",
            condim="6",
        )
        box(finger, name + "_carrier", (s * 2, 0, bottom - 3), (9, 17, 6), ".18 .19 .20 1", HAND)
    return body


def scene_xml(protrusion=12.0, port=1, clearance=0.10, flipped=False):
    if not P["protrusion_range"][0] <= protrusion <= P["protrusion_range"][1]:
        raise ValueError("凸出量应在 12–20 mm")
    if port not in (0, 1, 2) or not 0 <= clearance <= 0.25:
        raise ValueError("目标口编号应为 0–2，等效内间隙应在 0–0.25 mm")
    root = ET.Element("mujoco", model="horizontal_usb_a")
    ET.SubElement(root, "compiler", angle="radian", inertiafromgeom="false", autolimits="true")
    ET.SubElement(
        root,
        "option",
        timestep=str(1 / FREQ),
        gravity="0 0 -9.81",
        integrator="implicitfast",
        cone="elliptic",
        impratio="50",
        iterations="70",
        tolerance="1e-11",
    )
    ET.SubElement(root, "statistic", center="0 0 .2", extent=".72")
    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "global", offwidth="640", offheight="480")
    ET.SubElement(vis, "map", znear=".0015", zfar="6")
    ET.SubElement(vis, "quality", shadowsize="2048", offsamples="4")
    ET.SubElement(vis, "headlight", ambient=".44 .44 .45", diffuse=".36 .36 .36", specular=".14 .14 .14")
    default = ET.SubElement(root, "default")
    ET.SubElement(default, "geom", friction=".26 .0005 .0001", solref=".0025 1", solimp=".97 .995 .0001")
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(
        world,
        "light",
        pos="-.2 -.3 .85",
        dir=".3 .4 -1",
        directional="true",
        diffuse=".42 .41 .38",
        specular=".22 .21 .19",
    )
    ET.SubElement(
        world,
        "light",
        pos=".4 -.35 .65",
        dir="-.45 .4 -1",
        directional="true",
        diffuse=".26 .25 .24",
        specular=".18 .18 .15",
        castshadow="false",
    )
    actuators = ET.SubElement(root, "actuator")
    x = (port - 1) * H["pitch"]
    hand(world, actuators, (x, -APPROACH - protrusion - JAW_HALF, PORT_Z))
    plug(world, (x, -APPROACH, PORT_Z, 0), clearance, flipped)
    fixture(world)
    sensors = ET.SubElement(root, "sensor")
    for name in ("force", "torque"):
        ET.SubElement(sensors, name, name=f"wrist_{name}", site="ft")
    return ET.tostring(root, encoding="unicode")


def initialize(model):
    d = mj.MjData(model)
    d.ctrl[2] = (model.body("stage").subtreemass[0] + model.body("plug").mass[0]) * 9.81 / KP
    d.ctrl[4:] = -E["jaw_preload_N"] / 2000
    mj.mj_forward(model, d)
    return d
