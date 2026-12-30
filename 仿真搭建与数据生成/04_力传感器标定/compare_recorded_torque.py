"""Compare stored raw/reference channels and the previously configured gravity model, entirely offline."""

import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE.parent / "03_相机标定"))
from calibration_core import tcp_transform

MASS = 0.857
COG = np.array([0.0101, -0.0019, 0.0603])


def audit(rows, pose_key):
    if not rows:
        raise ValueError("empty recording")
    raw = np.array([r["wrench_raw"] for r in rows], dtype=np.float64)
    ref = np.array([r["wrench_reference"] for r in rows], dtype=np.float64)
    if any(a.shape != (len(rows), 6) or not np.isfinite(a).all() for a in (raw, ref)):
        raise ValueError("invalid six-axis values")
    g = np.array([tcp_transform(r[pose_key])[2, :3] for r in rows]) * MASS * 9.8
    prediction = np.column_stack([g, np.cross(COG, g)])
    error = ref - raw - prediction
    result = {"samples": len(rows), "channels": {}}
    for name, a in (("raw", raw), ("reference", ref)):
        result["channels"][name] = {
            "ty_tz_same_double_count": int(
                np.count_nonzero(a[:, 4].view("uint64") == a[:, 5].view("uint64"))
            ),
            "ty_min_max_Nm": [float(a[:, 4].min()), float(a[:, 4].max())],
            "tz_min_max_Nm": [float(a[:, 5].min()), float(a[:, 5].max())],
            "ty_distinct_values": len(np.unique(a[:, 4])),
            "tz_distinct_values": len(np.unique(a[:, 5])),
            "ty_tz_correlation": float(np.corrcoef(a[:, 4], a[:, 5])[0, 1])
            if min(np.std(a[:, 4]), np.std(a[:, 5])) > 1e-12
            else None,
        }
    result.update(
        gravity_model_residual_max_abs=abs(error).max(0).tolist(),
        gravity_model_residual_rms=np.sqrt(np.mean(error**2, 0)).tolist(),
        tz_residual_mean=float(error[:, 5].mean()),
        interpretation="first-five residual only; no replacement or reconstruction of raw Tz",
    )
    return result


def main():
    # Unit signs and torque origin at the preserved downward pose.
    downward = tcp_transform([0, 0, 0, 180, 0, 136.5])
    g = MASS * 9.8 * downward[2, :3]
    np.testing.assert_allclose(g, [0, 0, -8.3986], atol=1e-12)
    np.testing.assert_allclose(np.cross(COG, g), [0.01595734, 0.08482586, 0], atol=1e-12)
    out = {
        "assumed_prior_controller_mass_kg": MASS,
        "assumed_prior_cog_m": COG.tolist(),
        "g_m_s2": 9.8,
        "sources": {},
    }
    for name in ("20261230_121942_197282", "20261230_122448_967053"):
        p = ROOT / "真实数据采集/recordings" / name
        meta = json.loads((p / "manifest.json").read_text())
        rows = [json.loads(line) for line in (p / "robot.jsonl").open()]
        if len(rows) != meta["streams"]["robot"]["count"]:
            raise ValueError("count mismatch")
        out["sources"][name] = audit(rows, "tcp_pose")
    rows = [json.loads(line) for line in (HERE / "recordings/static_20261229_01/samples.jsonl").open()]
    out["sources"]["static_20261229_01"] = audit(rows, "tcp_pose_mm_deg")
    repeat = HERE.parent / "03_相机标定/recordings/repeatability_20261230_112856_214081"
    rows = [r for p in sorted(repeat.glob("sample_*/feedback.json")) for r in json.loads(p.read_text())]
    out["sources"]["repeatability_20261230_112856_214081"] = audit(rows, "tcp_mm_deg")
    print(json.dumps(out, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
