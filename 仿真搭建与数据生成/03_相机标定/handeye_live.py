"""Read-only hand-eye capture guidance. No robot communication or target generation."""

import cv2
import numpy as np
from calibration_core import (
    check_distinct_poses,
    check_excitation,
    estimate_board,
    pose_error,
)

WINDOW = "FR5  |  Hand-eye calibration"
GREEN = (128, 222, 137)
ORANGE = (58, 188, 249)
WHITE = (239, 243, 245)
MUTED = (179, 167, 152)


def coverage(poses):
    """Match the solver's every-fifth holdout split for each wrist independently."""
    training = [p for i, p in enumerate(poses) if i % 5]
    if len(training) < 3:
        return "MORE POSES"
    try:
        check_excitation(training)
    except ValueError:
        return "ROTATE ON TWO AXES"
    if len(poses) < 15:
        return "MORE POSES"
    try:
        check_distinct_poses(training)
    except ValueError:
        return "POSES TOO SIMILAR"
    return "READY" if len(poses) >= 25 else "MIN OK"


def annotate_sample(sample, camera):
    """Quality at capture time, with the same PnP gate as the offline solver."""
    if not sample["observation"] or not sample["board_stable"]:
        return False
    try:
        _, rms = estimate_board(sample["observation"], camera)
    except (ValueError, cv2.error) as exc:
        sample["rejection"] = str(exc)
        return False
    sample["reprojection_rms_px"] = rms
    return True


def check_new_pose(poses, current):
    for previous in poses:
        distance, angle = pose_error(previous, current)
        if distance < 0.001 and angle < 1.0:
            raise ValueError("与已保存法兰位姿重复（差异小于 1 mm 且 1°），未重复计数")


def preview(samples, accepted, badges, saved, robot_status, notice="", large_global=False):
    """One scaled dashboard. PNG recording always uses the unannotated input."""
    canvas = np.zeros((914, 1280, 3), np.uint8)
    canvas[:] = (32, 25, 17)

    def text(x, y, value, color=WHITE, scale=0.61, thickness=1):
        cv2.putText(canvas, value, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness, cv2.LINE_AA)

    text(18, 31, "HAND-EYE   /   BOARD FIXED", WHITE, 0.75, 2)
    text(490, 30, robot_status, GREEN if robot_status == "FR5 STILL" else ORANGE)
    text(940, 30, f"GROUPS   {saved:02d}", WHITE)
    if large_global and "camera_2" in samples:
        image = samples["camera_2"]["pixels"]
        h, w = image.shape[:2]
        s = min(1280 / w, 750 / h)
        frame = cv2.resize(image, (round(w * s), round(h * s)))
        y, x = 68, (1280 - frame.shape[1]) // 2
        canvas[y : y + frame.shape[0], x : x + frame.shape[1]] = frame
        text(18, 846, "D405    Keep ALL FOUR corners of the printed pattern in view, including the near edge.")
    else:
        for i in range(3):
            name = f"camera_{i}"
            if name not in samples:
                continue
            sample = samples[name]
            obs = sample["observation"]
            count = len(obs["ids"]) if obs else 0
            status = "READY" if sample["board_stable"] else "HOLD"
            if sample.get("rejection"):
                status = "CHECK"
            if not obs:
                status = "IMAGE ONLY" if i == 2 else "NO BOARD"
            color = GREEN if status == "READY" else ORANGE
            x, y = (i * 640 + 8, 89) if i < 2 else (8, 557)
            w, h = (624, 468) if i < 2 else (514, 289)
            frame = sample["pixels"].copy()
            if obs:
                cv2.aruco.drawDetectedCornersCharuco(
                    frame, np.float32(obs["corners"]).reshape(-1, 1, 2), np.int32(obs["ids"]).reshape(-1, 1)
                )
            canvas[y : y + h, x : x + w] = cv2.resize(frame, (w, h), interpolation=cv2.INTER_AREA)
            cv2.rectangle(canvas, (x, y), (x + w - 1, y + h - 1), color, 2)
            if i < 2:
                text(
                    x + 7,
                    74,
                    f"WRIST {i}    {status}    corners {count:02d}     saved {len(accepted[name]):02d} / 25",
                    color,
                    0.63,
                )
            else:
                text(542, 596, f"D405    {status}    corners {count:02d}", color)
        if "camera_2" not in samples:
            text(32, 700, "Wrist-only session", MUTED)
        for i in (0, 1):
            key = f"camera_{i}"
            if key in badges:
                badge = badges[key]
                text(
                    542,
                    649 + 40 * i,
                    f"Wrist {i}    {badge}",
                    GREEN if badge in ("READY", "MIN OK") else ORANGE,
                    0.69,
                    2,
                )
        text(542, 745, "Save when FR5 is still and at least one wrist is ready.", MUTED, 0.60)
        text(542, 778, "D405 images are saved even without detected markers.", MUTED, 0.60)
        if notice:
            text(542, 827, notice[:63], GREEN if notice.startswith("Saved") else ORANGE, 0.58, 2)
    cv2.rectangle(canvas, (0, 864), (1279, 913), (57, 46, 32), -1)
    text(
        19,
        896,
        "S   Save sample       G   Toggle D405 view       Q / Esc   Finish      |      No robot commands",
        WHITE,
        0.64,
    )
    return canvas
