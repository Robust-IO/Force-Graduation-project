"""Compare saved A/B returns using robot feedback and independently detected board corners."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from calibration_core import (
    BOARD,
    CAMERAS,
    board,
    checked_transform,
    detect,
    estimate_board,
    image_points,
    pose_error,
    tcp_transform,
    write_json,
)

REFINED = Path(__file__).with_name("双腕重估_20261229.json")
# Regions on the EPG40 housing in the two mounted 640x480 cameras, recorded on Dec 29.
TOOL_ROI = {"camera_0": (276, 379, 355, 445), "camera_1": (279, 13, 340, 65)}


def patch_displacement(first, current):
    """Track the rigid housing separately from the fixed board. Reject flat or clipped matches."""
    if first is None or current is None:
        return None
    padding = 12
    template = first[padding:-padding, padding:-padding]
    if template.std() < 3 or current.std() < 3:
        return None
    scores = cv2.matchTemplate(current, template, cv2.TM_CCOEFF_NORMED)
    _, score, _, (x, y) = cv2.minMaxLoc(scores)
    if score < 0.85 or min(x, y) <= 0 or max(x, y) >= padding * 2:
        return None

    def peak(left, center, right):
        denom = float(left) - 2 * float(center) + float(right)
        return 0.5 * (float(left) - float(right)) / denom if denom < -1e-6 else 0.0

    dx = x - padding + peak(*scores[y, x - 1 : x + 2])
    dy = y - padding + peak(*scores[y - 1 : y + 2, x])
    return {"ncc": score, "dx_px": dx, "dy_px": dy, "distance_px": float(np.hypot(dx, dy))}


def _intrinsics(name, camera, refined):
    """Use the established wrist calibration only for matching devices and resolution."""
    replacement = refined.get("cameras", {}).get(name, {}) if name != "camera_2" else {}
    if (
        replacement.get("intrinsics_source") == "charuco"
        and bool(camera.get("serial"))
        and camera.get("serial") == replacement.get("serial")
        and camera.get("image_size") == replacement.get("image_size")
    ):
        return {
            **camera,
            **{k: replacement[k] for k in ("K", "D", "distortion_model")},
        }, REFINED.name
    return camera, "session_manifest"


def _photo(session, row, name, camera, quad=None):
    item = row["cameras"][name]
    relative = Path(item["image"])
    expected = Path(row["sample_id"]) / f"{name}.png"
    image_path = (session / relative).resolve()
    if relative != expected or not image_path.is_relative_to(session):
        raise ValueError(f"Invalid image path {relative}")
    image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
    if image is None or list(image.shape[1::-1]) != camera["image_size"]:
        raise ValueError(f"Missing, unreadable or wrong-size image {relative}")
    observation = detect(image)
    result = {
        "image": str(relative),
        "observation": observation,
        "captured_board_stable": item.get("board_stable"),
        "pose": None,
        "reprojection_rms_px": None,
        "pnp_error": None,
        "corner_source": "decoded_charuco" if observation else None,
        "tool_patch": None,
    }
    if (
        name in TOOL_ROI
        and camera.get("serial") == CAMERAS[name]["serial"]
        and camera["image_size"] == [640, 480]
    ):
        x, y, x2, y2 = TOOL_ROI[name]
        result["tool_patch"] = cv2.cvtColor(image[y - 12 : y2 + 12, x - 12 : x2 + 12], cv2.COLOR_BGR2GRAY)
    if name == "camera_2" and observation is None and quad is not None:
        from d405_board import template_points
        from static_probe import fit_pose

        try:
            objects, pixels, detail = template_points(image, quad)
            pose, _, fit = fit_pose(objects, pixels, camera)
            rms = fit["reprojection_rms_px"]
            if not np.isfinite(rms) or rms > 1.5:
                raise ValueError(f"D405 template reprojection error {rms} px")
            # Index by the matched chessboard intersections, never present these as decoded tags.
            indices = {tuple(p): i for i, p in enumerate(board().getChessboardCorners())}
            result.update(
                observation={"ids": [indices[tuple(p)] for p in objects], "corners": pixels.tolist()},
                pose=pose,
                reprojection_rms_px=rms,
                corner_source=detail["method"],
            )
        except (ValueError, cv2.error) as error:
            result["pnp_error"] = str(error)
    if observation is not None:
        try:
            image_points(observation)
            result["pose"], result["reprojection_rms_px"] = estimate_board(observation, camera)
        except (ValueError, cv2.error) as error:
            result["pnp_error"] = str(error)
    return result


def _camera_comparison(rows, name, photos, *, global_view=False):
    reference = photos[rows[0]["sample_id"]][name]
    old = reference["observation"]
    observations = []
    for row in rows:
        item = photos[row["sample_id"]][name]
        current = item["observation"]
        record = {
            "sample_id": row["sample_id"],
            "endpoint": row["endpoint"],
            "visit": row["visit"],
            "corner_count": len(current["ids"]) if current else 0,
            "captured_board_stable": item["captured_board_stable"],
            "common_corners": 0,
            "corner_rms_px": None,
            "corner_max_px": None,
            "board_translation_mm": None,
            "board_rotation_deg": None,
            "reprojection_rms_px": item["reprojection_rms_px"],
            "pnp_error": item["pnp_error"],
            "corner_source": item["corner_source"],
            "tool_patch_shift": patch_displacement(reference["tool_patch"], item["tool_patch"]),
        }
        if old is not None and current is not None:
            first = dict(zip(old["ids"], old["corners"]))
            delta = np.array(
                [
                    np.array(point) - first[key]
                    for key, point in zip(current["ids"], current["corners"])
                    if key in first
                ]
            )
            record["common_corners"] = len(delta)
            if len(delta) >= 12:
                lengths = np.linalg.norm(delta, axis=1)
                record.update(
                    corner_rms_px=float(np.sqrt(np.mean(lengths**2))),
                    corner_max_px=float(lengths.max()),
                )
        if reference["pose"] is not None and item["pose"] is not None:
            distance, rotation = pose_error(reference["pose"], item["pose"])
            record.update(board_translation_mm=distance * 1000, board_rotation_deg=rotation)
        observations.append(record)
    other_visits = [
        r
        for r in observations
        if r["visit"] != rows[0]["visit"] or (global_view and r["endpoint"] != rows[0]["endpoint"])
    ]
    usable = [r for r in other_visits if r["corner_rms_px"] is not None]
    metric_names = (
        "corner_rms_px",
        "corner_max_px",
        "board_translation_mm",
        "board_rotation_deg",
    )
    return {
        "reference_sample": rows[0]["sample_id"],
        "tool_roi_xyxy": TOOL_ROI.get(name) if reference["tool_patch"] is not None else None,
        "max_return_tool_shift_px": max(
            (r["tool_patch_shift"]["distance_px"] for r in other_visits if r["tool_patch_shift"] is not None),
            default=None,
        ),
        "status": "measured" if usable else "insufficient_evidence",
        "reason": None
        if usable
        else "No later visit has at least 12 board corners shared with the first image",
        "compared_visits": len({(r["endpoint"], r["visit"]) for r in usable}),
        "missing_or_unmatched_samples": [r["sample_id"] for r in observations if r["corner_rms_px"] is None],
        "maxima": {
            key: max((r[key] for r in other_visits if r[key] is not None), default=None) for key in metric_names
        },
        "samples": observations,
    }


def summarize(session: Path, *, quad=None) -> dict:
    """Return JSON-ready repeatability diagnostics. This never estimates a new hand-eye transform."""
    session = Path(session).resolve()
    manifest = json.loads((session / "manifest.json").read_text())
    if manifest.get("mode") != "repeatability" or manifest.get("board") != BOARD:
        raise ValueError("Expected a repeatability session with the established ChArUco board")
    if set(manifest.get("cameras", {})) != set(CAMERAS):
        raise ValueError("Expected the three configured cameras")
    paths = sorted(session.glob("sample_*/sample.json"))
    if not paths:
        raise ValueError("No complete samples")
    refined = json.loads(REFINED.read_text()) if REFINED.exists() else {}
    cameras = {name: _intrinsics(name, camera, refined) for name, camera in manifest["cameras"].items()}
    rows, photos = [], {}
    for path in paths:
        row = json.loads(path.read_text())
        if (
            row.get("sample_id") != path.parent.name
            or row.get("endpoint") not in ("A", "B")
            or type(row.get("visit")) is not int
            or row["visit"] < 0
            or set(row.get("cameras", {})) != set(CAMERAS)
        ):
            raise ValueError(f"Invalid sample identity or endpoint {path}")
        robot = row["robot"]
        pose = checked_transform(robot["T_base_tool"])
        distance, angle = pose_error(pose, tcp_transform(robot["tcp_mm_deg"]))
        joints = np.asarray(robot["joint_positions_deg"], dtype=float)
        if joints.shape != (6,) or not np.isfinite(joints).all() or distance > 1e-7 or angle > 1e-4:
            raise ValueError(f"Inconsistent or invalid robot pose {path}")
        row["pose"], row["joints"] = pose, joints
        rows.append(row)
        photos[row["sample_id"]] = {
            name: _photo(session, row, name, camera, quad) for name, (camera, _) in cameras.items()
        }
    result = {
        "schema": "fr5.repeatability_report.v1",
        "source_session": str(session),
        "status": "diagnostic_only",
        "d405_manual_boundary_px": quad,
        "sample_count": len(rows),
        "endpoints": {},
        "intrinsics_sources": {name: source for name, (_, source) in cameras.items()},
        "observations": "Board corners are redetected from saved PNGs; all comparisons use the first saved image",
        "limitations": [
            "The board and camera mounts must remain fixed throughout the session",
            "Reported robot positions are controller feedback, not an external accuracy measurement",
            "Board PnP differences include robot, camera mount, target and image-estimation effects",
            "No reliable board correspondence means insufficient evidence, never a passing result",
            "Template intersections use an explicit boundary for this session, not decoded marker IDs",
            "Housing patch motion is an image measurement; confirm the region still covers the gripper",
            "Different endpoint poses are evaluated separately; this does not establish hand-eye calibration",
        ],
    }
    for endpoint in ("A", "B"):
        selected = [r for r in rows if r["endpoint"] == endpoint]
        if not selected:
            result["endpoints"][endpoint] = {
                "status": "missing_endpoint",
                "sample_count": 0,
            }
            continue
        first = selected[0]
        deviations = []
        for row in selected:
            distance, angle = pose_error(first["pose"], row["pose"])
            deviations.append(
                {
                    "sample_id": row["sample_id"],
                    "visit": row["visit"],
                    "translation_mm": distance * 1000,
                    "rotation_deg": angle,
                    "joint_max_deg": float(abs(row["joints"] - first["joints"]).max()),
                }
            )
        later = [r for r in deviations if r["visit"] != first["visit"]]
        result["endpoints"][endpoint] = {
            "status": "measured" if later else "reference_only",
            "sample_count": len(selected),
            "visits": len({r["visit"] for r in selected}),
            "reference_sample": first["sample_id"],
            "robot": {
                "maxima": {
                    key: max((r[key] for r in later), default=None)
                    for key in ("translation_mm", "rotation_deg", "joint_max_deg")
                },
                "samples": deviations,
            },
            "cameras": {name: _camera_comparison(selected, name, photos) for name in CAMERAS},
        }
    result["global_fixed_board"] = _camera_comparison(rows, "camera_2", photos, global_view=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument(
        "--quad", nargs=8, type=float, help="本次 D405 黑白图案的四个外角，按周界顺序给 8 个像素坐标"
    )
    args = parser.parse_args()
    report = summarize(args.session, quad=args.quad)
    if args.output:
        write_json(args.output, report)
        print(args.output.resolve())
    else:
        print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
