"""Read-back checks, sensor convention test and summary figures for Phase 0."""

import csv
import json

import av
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from verify_wrench import (
    CASES,
    DEFAULT_ASSET_ID,
    LABELS,
    OUT,
    _make_environment,
    save_csv,
)


def sign_test():
    # Hold q, qdot, qddot fixed; probe six unit loads in a separate inverse-dynamics state.
    gym = _make_environment(DEFAULT_ASSET_ID, 0, 0)
    try:
        gym.reset(seed=0)
        env = gym.unwrapped
        m, d = env.model, env.data
        hand = m.body("panda_hand").id
        d.qvel[:] = 0
        d.qacc[:] = 0
        mujoco.mj_inverse(m, d)
        site = d.site("attachment_site")
        rot = site.xmat.reshape(3, 3)
        arm = d.xipos[hand] - site.xpos

        def read(load):
            d.xfrc_applied[hand] = load
            mujoco.mj_rnePostConstraint(m, d)
            mujoco.mj_sensorAcc(m, d)
            return env._raw_wrist_wrench()

        baseline = read(np.zeros(6))
        rows = []
        for name, load in zip(LABELS, np.eye(6), strict=True):
            delta = read(load) - baseline
            expected = np.r_[
                -rot.T @ load[:3], -rot.T @ (load[3:] + np.cross(arm, load[:3]))
            ]
            np.testing.assert_allclose(delta, expected, atol=1e-9)
            rows.append(
                dict(
                    world_unit=name,
                    **dict(zip(LABELS, delta, strict=True)),
                    max_error=np.max(np.abs(delta - expected)),
                )
            )
        save_csv(OUT / "axis_check.csv", rows)
        print("Max unit-load residual", max(r["max_error"] for r in rows))
    finally:
        gym.close()


def load(name):
    with (OUT / f"{name}.csv").open() as f:
        rows = list(csv.DictReader(f))
    result = {
        key: np.array([float(r[key]) for r in rows])
        for key in rows[0]
        if key != "phase"
    }
    assert all(np.isfinite(value).all() for value in result.values())
    substeps = list(csv.DictReader((OUT / f"{name}_physics.csv").open()))
    assert len(substeps) == len(rows) * 10
    np.testing.assert_allclose(
        np.diff([float(r["time_s"]) for r in substeps]), 0.002, atol=1e-10
    )
    for field in LABELS:
        raw = np.array([float(r["raw_" + field]) for r in substeps])
        assert np.isfinite(raw).all()
        np.testing.assert_allclose(raw[9::10], result["raw_" + field])
    return result


def report():
    series = {case: load(case) for case in CASES}
    summary = [json.loads((OUT / f"{case}.json").read_text()) for case in CASES]
    save_csv(OUT / "summary.csv", summary)
    for name in ("static", "free"):
        assert not series[name]["contacts"].any()
    for name in ("direct", "adjust", "retry"):
        assert series[name]["strict"][-30:].all()
    r = series["retry"]
    t = r["time_s"]
    assert not r["invalid"].any()
    assert (r["contacts"][112:160] > 0).all() and r["depth_mm"][112:160].max() < 0
    assert not r["contacts"][200:300].any() and r["depth_mm"][200:270].min() < -4
    assert r["contacts"][320:].max() > 0 and r["depth_mm"][-1] > 17
    assert not series["blocked"]["success"].any()
    with av.open(str(OUT / "retry.mp4")) as stream:
        assert sum(1 for _ in stream.decode(video=0)) == (len(t) + 1) // 2
    print(
        "Readback passed. Total control frames",
        sum(len(s["step"]) for s in series.values()),
    )
    plt.rcParams.update(
        {
            "axes.spines.top": False,
            "axes.spines.right": False,
            "font.size": 10,
            "axes.titleweight": "bold",
            "axes.titlelocation": "left",
        }
    )
    colors = ["#1464aa", "#cd532b", "#11947f"]
    fig, axes = plt.subplots(4, 1, figsize=(11, 8.6), sharex=True, layout="constrained")
    fig.suptitle(
        "USB-A   /   Blocked approach, retreat and successful re-entry", fontsize=16
    )
    for ax in axes:
        ax.grid(axis="y", alpha=0.22)
        ax.fill_between(
            t,
            0,
            1,
            where=r["contacts"] > 0,
            transform=ax.get_xaxis_transform(),
            color="#ffcd7d",
            alpha=0.38,
            step="mid",
            lw=0,
        )
        ax.axvline(8.04, color="#176656", ls="--", lw=1)
        ax.margins(x=0)
    axes[0].set_title("Amber = plug/socket contact   •   Dashed line = first success")
    axes[0].plot(t, r["depth_mm"], color="#18304a", lw=2)
    axes[0].axhline(0, color="#777", lw=1)
    axes[0].set_ylabel("Tip depth (mm)")
    for x, label in [(2.25, "Blocked"), (3.9, "Retract"), (5.92, "Re-enter")]:
        axes[0].text(x, 12, label, color="#18304a", weight="bold")
    axes[1].plot(t, r["dx_mm"], color=colors[0], label="X")
    axes[1].plot(t, r["dy_mm"], color=colors[1], label="Y")
    axes[1].set_ylabel("Tip offset (mm)")
    for ax, prefix, unit in zip(
        axes[2:], "FT", ["Force (N)", "Torque (Nm)"], strict=True
    ):
        for a, c in zip("xyz", colors, strict=True):
            ax.plot(t, r["ema_" + prefix + a], lw=1.2, label=prefix + a, color=c)
        ax.set_ylabel(unit)
    for ax in axes[1:]:
        ax.legend(ncol=3, loc="upper left", fontsize=9)
    axes[-1].set_xlabel(
        "Simulation time (s)   •   Tared and EMA-filtered components in wrist site frame"
    )
    fig.savefig(OUT / "recovery.png", dpi=145)
    plt.close(fig)
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), layout="constrained")
    for name, color in zip(
        ["direct", "adjust", "retry", "angle", "blocked"],
        colors + ["#904db0", "#766858"],
        strict=True,
    ):
        x = series[name]
        axes[0].plot(x["time_s"], x["depth_mm"], color=color, label=name, lw=1.7)
        axes[1].scatter(x["depth_mm"], x["force_N"], color=color, s=4, alpha=0.6)
    axes[0].set(
        xlabel="Simulation time (s)",
        ylabel="Tip depth (mm)",
        title="Insertion progress",
    )
    axes[0].legend(loc="lower right", fontsize=9)
    axes[1].set(
        xlabel="Tip depth (mm)",
        ylabel="Wrist force norm (N)",
        title="Tare + EMA, control samples",
    )
    fig.savefig(OUT / "force_vs_depth.png", dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    sign_test()
    report()
