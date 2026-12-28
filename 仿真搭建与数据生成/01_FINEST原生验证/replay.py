"""Annotate the saved USB-A trial with time-aligned post-step measurements."""

import av
import imageio.v2 as iio
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from summarize import load
from verify_wrench import OUT


def main():
    r = load("retry")
    t = r["time_s"]
    navy, green, orange = "#132f45", "#007d79", "#c34616"
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor="#f6f7f9")
    fig.text(
        0.04,
        0.905,
        "USB-A   /   Recovery after contact",
        size=23,
        weight="bold",
        color=navy,
    )
    fig.text(
        0.04,
        0.855,
        "FINEST     •     Native MuJoCo     /     Panda     /     Scripted tip feedback     /     Seed 0",
        size=12,
        color="#405769",
    )
    image = fig.add_axes([0.04, 0.172, 0.5, 0.666])
    image.set_axis_off()
    axes = [fig.add_axes([0.62, y, 0.345, 0.16]) for y in (0.65, 0.421, 0.192)]
    times = []
    for ax, title, data, color in zip(
        axes,
        ["Insertion depth (mm)", "Lateral error (mm)", "Wrist Fz, tare + EMA (N)"],
        [r["depth_mm"], np.hypot(r["dx_mm"], r["dy_mm"]), r["ema_Fz"]],
        [navy, orange, green],
        strict=True,
    ):
        ax.set_title(title, loc="left", color=navy, size=12)
        ax.fill_between(
            t,
            0,
            1,
            where=r["contacts"] > 0,
            step="mid",
            transform=ax.get_xaxis_transform(),
            color="#ffdfa3",
            alpha=0.55,
            lw=0,
        )
        ax.plot(t, data, color=color, lw=2)
        ax.set_xlim(0, t[-1])
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(colors="#536778")
        ax.grid(axis="y", alpha=0.2)
        times.append(ax.axvline(0, color="black", lw=1.4))
    axes[-1].set_xlabel("Simulation time (s)")
    text = fig.text(0.04, 0.105, "", size=16, weight="bold", color=navy)
    fig.text(
        0.04,
        0.05,
        "Amber shading shows plug/socket contact.   |   Positive depth is inside the socket.",
        size=12,
        color="#405769",
    )
    img = image.imshow(np.zeros((480, 640, 3), np.uint8))
    with (
        av.open(str(OUT / "retry.mp4")) as src,
        iio.get_writer(
            OUT / "recovery_annotated.mp4", fps=25, codec="libx264", quality=8
        ) as writer,
    ):
        for n, frame in enumerate(src.decode(video=0)):
            k = 2 * n
            phase = next(
                name
                for end, name in [
                    (107, "Approach"),
                    (161, "Blocked at rim"),
                    (197, "Retract"),
                    (255, "Clear and realign"),
                    (401, "Re-enter"),
                    (430, "Success check"),
                    (431, "30 strict successes"),
                ]
                if k < end
            )
            img.set_data(frame.to_ndarray(format="rgb24"))
            for line in times:
                line.set_xdata([t[k]] * 2)
            text.set_text(
                f"{t[k]:.2f} s     {phase}     /     {r['depth_mm'][k]:+.2f} mm"
            )
            fig.canvas.draw()
            writer.append_data(np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy())
            if k == 146:
                fig.savefig(OUT / "preview.png")
    assert n == (len(t) - 1) // 2
    plt.close(fig)


if __name__ == "__main__":
    main()
