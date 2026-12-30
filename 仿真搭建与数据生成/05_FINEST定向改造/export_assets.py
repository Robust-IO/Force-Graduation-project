"""Turn the measured Phase 1 workcell into standalone FINEST MJCF and optical inputs."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PROTOTYPE = HERE.parent / "02_横向USB插接"
sys.path.insert(0, str(PROTOTYPE))
from render import camera_config  # noqa: E402
from scene import D, FLANGE, JAW_HALF, P, SEATED, mm, scene_xml  # noqa: E402


def make_workcell() -> ET.Element:
    root = ET.fromstring(scene_xml())
    root.set("model", "fr5_horizontal_usb_a")
    world = root.find("worldbody")
    hand = world.find("body[@name='stage']")
    # Keep only the instrumented payload. The FR5 flange replaces the old XYZ/yaw stage.
    payload = hand.find("body[@name='downstream']")
    world.remove(hand)
    frame = ET.Element("body", name="grip_frame", pos=mm(0, 0, FLANGE))
    frame.append(payload)
    world.insert(0, frame)
    actuators = root.find("actuator")
    for actuator in list(actuators):
        if actuator.get("joint") not in ("left", "right"):
            actuators.remove(actuator)
    payload.find("geom[@name='epg40']").set("size", mm(25, 17.5, 43.5))
    payload.find("geom[@name='epg40_face']").set("pos", mm(0, -17.6, 72))
    for sign in (-1, 1):
        end = payload.find(f"geom[@name='epg_cap_{sign}']")
        end.set("pos", mm(0, 17.7 * sign, 37))
        end.set("size", mm(24, 0.2, 8))
        for j in range(3):
            bolt = payload.find(f"geom[@name='bolt_{sign}_{j}']")
            bolt.set(
                "fromto", mm(25 * sign, 0, 45 + 20 * j, 25.4 * sign, 0, 45 + 20 * j)
            )
    # Physical finger travel 0–40 mm. The two symmetric slide coordinates start at shell contact.
    for name in ("left", "right"):
        finger = payload.find(f"body[@name='{name}']")
        finger.find("joint").set(
            "range", mm(-P["body_width"] / 2, 20 - P["body_width"] / 2)
        )
    # Table and rack together define the horizontal task frame.
    unit = ET.Element("body", name="workcell")
    for obj in list(world):
        if (
            obj.tag == "geom"
            and obj.get("name") not in ("floor", "curtain", "side_drape")
            or obj.get("name") == "hub"
        ):
            world.remove(obj)
            unit.append(obj)
    world.append(unit)
    root.find("statistic").attrib.update(center="0 -.26 .21", extent="1.40")
    root.find("visual/map").attrib.update(znear=".00075", zfar="5")
    ET.indent(root, space="  ")
    return root


def export(target: Path) -> None:
    target.mkdir(exist_ok=True, parents=True)
    home = json.loads((ROOT / "机械臂运动控制/internal/start_pose.json").read_text())
    spec = {
        "measurements": D,
        "flange_to_grip_m": FLANGE / 1000,
        "jaw_half_depth_mm": JAW_HALF,
        "seated_mm": SEATED,
        "base_world_m": [-0.0331, -0.68875, -0.0821],
        "base_world_yaw_deg": -91.5,
        "gripper_mount_yaw_deg": 45.0,
        "registration": "simulation_estimate_only_not_robot_calibration",
    }
    cameras = camera_config(
        calibration=HERE.parent / "03_相机标定" / "双腕重估_20261229.json"
    )
    cameras["calibration"] = (
        "D435i charuco stereo 2026-12-29, reference optical-to-mount CAD and estimated global pose"
    )
    cameras["registration_status"] = "simulation_only"
    for name, obj in (
        ("dimensions.json", spec),
        ("cameras.json", cameras),
        ("home.json", {"tool0_mm_deg": home["tcp"], "joints_deg": home["joints"]}),
    ):
        (target / name).write_text(
            json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False) + "\n"
        )
    (target / "workcell.xml").write_text(
        ET.tostring(make_workcell(), encoding="unicode") + "\n"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output",
        type=Path,
        required=True,
        help="new asset folder, or the tracked template when updating dimensions",
    )
    export(parser.parse_args().output)
