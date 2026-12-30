"""Offline red USB-A seam measurements for the installed front/rear wrist pair."""

from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

CALIBRATION = Path(__file__).resolve().parents[1] / "仿真搭建与数据生成/03_相机标定/双腕重估_20261229.json"
# The seam, housing and cable are specific to the red-tape assembly and the current camera mounts.
SEAM_ROI = ((302, 350, 158, 276), (311, 361, 168, 258))
TOOL_ROI = ((276, 379, 355, 445), (279, 13, 340, 65))
THRESHOLDS = (18, 26, 36, 48)


def red_edge(image: np.ndarray, camera: int, level: float) -> np.ndarray:
    left, right, top, bottom = SEAM_ROI[camera]
    a = image[top:bottom, left:right].astype(np.float32)
    red = cv2.GaussianBlur(a[:, :, 2] - a[:, :, :2].max(2), (5, 5), 1)
    mask = red >= level
    # Five consecutive rows suppress isolated red highlights on the metal.
    hits = mask[:-4] & mask[1:-3] & mask[2:-2] & mask[3:-1] & mask[4:]
    idx = hits.argmax(0)
    j = np.flatnonzero((idx >= 4) & (idx < len(red) - 5))
    i = idx[j]
    y = i - (red[i, j] - level) / (red[i, j] - red[i - 1, j]).clip(0.1)
    return np.column_stack([j + left, y + top])


class Stereo:
    def __init__(self, serials: dict):
        p = json.loads(CALIBRATION.read_text())
        self.cameras = [p["cameras"][f"camera_{i}"] for i in range(2)]
        if p["length_unit"] != "m" or any(
            c["serial"] != serials[f"camera_{i}"] or c["image_size"] != [640, 480]
            for i, c in enumerate(self.cameras)
        ):
            raise ValueError("视频设备或分辨率与已有双腕标定不符")
        transform = np.asarray(p["T_camera_0_camera_1"])
        self.r, self.b = transform[:3, :3], 1000 * transform[:3, 3]
        self.k, self.d = zip(*[(np.float64(c["K"]), np.float64(c["D"])) for c in self.cameras])

    def rays(self, i, xy):
        r = cv2.undistortPoints(np.asarray(xy, float).reshape(-1, 1, 2), self.k[i], self.d[i]).reshape(-1, 2)
        return np.c_[r, np.ones(len(r))]

    def measure(self, images, level):
        """Intersect front rays with the rear seam's viewing plane, never triangulate unrelated midpoints."""
        front, rear = [red_edge(image, i, level) for i, image in enumerate(images)]
        front = front[(front[:, 0] >= 315) & (front[:, 0] <= 333)]
        rear = rear[(rear[:, 0] >= 318) & (rear[:, 0] <= 355)]
        if len(front) < 16 or len(rear) < 20:
            return None
        x, y = rear.T
        good = np.ones(len(x), bool)
        for _ in range(3):
            if good.sum() < 18:
                return None
            line = np.polyfit(x[good], y[good], 1)
            good = abs(y - np.polyval(line, x)) < 1.6
        if good.sum() < 18 or not 0.02 < line[0] < 0.45:
            return None
        normal = np.linalg.svd(self.rays(1, rear[good]) @ self.r.T, full_matrices=False)[2][-1]
        rays = self.rays(0, front)
        denom = rays @ normal
        if np.min(abs(denom)) < 1e-6:
            return None
        xyz = rays * ((self.b @ normal) / denom)[:, None]
        second = (xyz - self.b) @ self.r
        if min(xyz[:, 2].min(), second[:, 2].min()) <= 0:
            return None
        uv = cv2.projectPoints(second, np.zeros(3), np.zeros(3), self.k[1], self.d[1])[0].reshape(-1, 2)
        valid = (uv[:, 0] >= x[good].min() - 1) & (uv[:, 0] <= x[good].max() + 1)
        if valid.sum() < 5:
            return None
        return np.r_[np.median(xyz[valid], axis=0), np.median(front[:, 1]), np.polyval(line, 336)]


def read_pair(frames, targets):
    return [cv2.cvtColor(f[idx], cv2.COLOR_YUV2BGR_YUY2) for f, idx in zip(frames, targets, strict=True)]


def patch_shift(image, template, roi):
    x, y, u, v = roi
    gray = cv2.cvtColor(image[y - 12 : v + 12, x - 12 : u + 12], cv2.COLOR_BGR2GRAY)
    score = cv2.matchTemplate(gray, template, cv2.TM_CCOEFF_NORMED)
    _, peak, _, (i, j) = cv2.minMaxLoc(score)
    if peak < 0.85 or min(i, j) <= 0 or max(i, j) >= 24 or template.std() < 2:
        return np.nan

    def sub(q):
        a, c, b = q
        return (a - b) * 0.5 / (a - 2 * c + b) if a - 2 * c + b < -1e-6 else 0.0

    return np.hypot(i - 12 + sub(score[j, i - 1 : i + 2]), j - 12 + sub(score[j - 1 : j + 2, i]))


def track(folder: Path, serials: dict, cam_times: list, baseline: tuple, window: tuple):
    stereo = Stereo(serials)
    mats = [
        np.memmap(folder / f"camera_{i}.yuy2", mode="r", dtype=np.uint8, shape=(len(t), 480, 640, 2))
        for i, t in enumerate(cam_times[:2])
    ]
    t0, t1 = cam_times[:2]
    items = np.flatnonzero((t0 >= window[0]) & (t0 <= window[1]))
    if not len(items) or not window[0] <= baseline[0] < baseline[1] <= window[1]:
        raise ValueError("视觉窗口需要包含接触前的静止基线")
    ref = read_pair(mats, [np.argmin(abs(t - np.mean(baseline))) for t in cam_times[:2]])
    templates = [
        cv2.cvtColor(img[y:v, x:u], cv2.COLOR_BGR2GRAY) for img, (x, y, u, v) in zip(ref, TOOL_ROI, strict=True)
    ]
    estimates = np.full((len(THRESHOLDS), len(items), 5), np.nan)
    tools = np.full((len(items), 2), np.nan)
    pairs = np.full(len(items), -1, int)
    for j, i in enumerate(items):
        other = int(np.argmin(abs(t1 - t0[i])))
        if abs(t1[other] - t0[i]) > 0.020:
            continue
        pairs[j] = other
        images = read_pair(mats, [i, other])
        tools[j] = [
            patch_shift(img, tpl, roi) for img, tpl, roi in zip(images, templates, TOOL_ROI, strict=True)
        ]
        for k, threshold in enumerate(THRESHOLDS):
            value = stereo.measure(images, threshold)
            if value is not None:
                estimates[k, j] = value
    t = t0[items]
    steady = (t >= baseline[0]) & (t < baseline[1])
    if np.any(np.isfinite(estimates[:, :, 0][:, steady]).sum(axis=1) < 5):
        raise ValueError("基线缺少足够的双腕红胶带边缘，需要复查图像区域")
    centered = estimates - np.nanmedian(estimates[:, steady, :], axis=1)[:, None, :]
    # The longitudinal seam shift is measured in the vertical plane of camera_0.
    # Its absolute hand-eye transform is deliberately not used.
    lengths = np.linalg.norm(centered[:, :, 1:3], axis=2)
    shifts = lengths[THRESHOLDS.index(26)]
    primary = centered[THRESHOLDS.index(26)]
    table = np.column_stack(
        [t, items, pairs, np.where(pairs < 0, np.nan, t1[pairs] - t), shifts, primary[:, 3:], tools, lengths.T]
    )
    return table
