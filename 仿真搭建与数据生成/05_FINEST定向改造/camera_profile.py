"""Create a new optical profile without changing any recorded physical state."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

from export_assets import PROTOTYPE, ROOT, camera_config


def registration(episode: Path) -> dict:
    """Read two fixed mounts from an archived scene, never from a live arm."""
    model = mj.MjModel.from_xml_path(str(episode / "scene.xml"))
    data = mj.MjData(model)
    mj.mj_fwdPosition(model, data)

    def pose(item) -> np.ndarray:
        result = np.eye(4)
        result[:3, :3] = item.xmat.reshape(3, 3)
        result[:3, 3] = item.xpos
        return result

    return {
        "status": "estimated_simulation_registration_only",
        "T_stage_tool": (
            np.linalg.inv(pose(data.body("grip_frame"))) @ pose(data.site("fr5_tool0"))
        ).tolist(),
        "T_base_world": np.linalg.inv(pose(data.body("fr5_base"))).tolist(),
    }


def convert(
    calibration: Path,
    output: Path,
    *,
    episode: Path | None = None,
    measured_registration: Path | None = None,
) -> None:
    if episode and measured_registration:
        raise ValueError(
            "Choose the frozen simulation mount or a measured registration"
        )
    result = json.loads(calibration.read_text())
    relative = "T_camera_0_camera_1" in result
    if not relative and not result.get("cameras"):
        raise ValueError("Expected a stereo or validated hand-eye calibration")
    base = (
        PROTOTYPE / "cameras.json"
        if relative
        else ROOT / "FINEST/assets/mujoco/fr5_usb/cameras.json"
    )
    with TemporaryDirectory() as temp:
        reg = measured_registration
        if episode:
            reg = Path(temp) / "registration.json"
            reg.write_text(json.dumps(registration(episode), allow_nan=False))
        profile = camera_config(base, calibration, reg)
    profile["calibration"] = calibration.name
    profile["status"] = "optical_profile_for_simulation_only"
    with output.open("x") as file:
        json.dump(profile, file, ensure_ascii=False, indent=2, allow_nan=False)
        file.write("\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("calibration", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    source = parser.add_mutually_exclusive_group()
    source.add_argument(
        "--episode",
        type=Path,
        help="use estimated transforms from a recorded scene.xml",
    )
    source.add_argument(
        "--registration", type=Path, help="T_stage_tool and T_base_world in metres"
    )
    args = parser.parse_args()
    convert(
        args.calibration,
        args.output,
        episode=args.episode,
        measured_registration=args.registration,
    )
    print(args.output.resolve())
