"""Render a line-following lap as an animation.

Run from the repository root:
    PYTHONPATH=src python experiments/make_animation.py

Uses the pure-Python ``ReferenceController`` (the same algorithm as the C
float controller) so the GIF can be regenerated on a machine without a C
compiler.  The trajectory itself comes from ``eas.sim.run_lap``.
"""
from __future__ import annotations

import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))

from eas.ctrl import ReferenceController  # noqa: E402
from eas.sim import Track, run_lap, stadium  # noqa: E402


def main() -> None:
    track = Track(stadium())
    # one blocker: 0.9 m ahead when the robot reaches 40% of the lap, 4 s dwell
    lap = run_lap(ReferenceController(), track, [(0.40, 0.9, 4.0)],
                  seed=0, ir_noise=0.05, us_noise=0.01,
                  record=True, speed_scale=1.0)
    traj = lap.traj
    if len(traj) < 2:
        raise SystemExit(f"simulation produced only {len(traj)} frames: {lap.reason}")

    fig, ax = plt.subplots(figsize=(6.4, 4.8))
    pts = track.p0
    ax.plot(pts[:, 0], pts[:, 1], color="#888", lw=14, alpha=0.25,
            solid_capstyle="round", label="track")
    ax.plot(pts[:, 0], pts[:, 1], color="#333", lw=1)
    (path,) = ax.plot([], [], color="#0072B2", lw=2, label="robot path")
    (bot,) = ax.plot([], [], "o", color="#D55E00", ms=8, mec="black", mew=0.6)
    info = ax.set_title("", fontsize=11, loc="left")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_aspect("equal"); ax.legend(loc="lower right", fontsize=8)
    fig.tight_layout()

    def frame(k):
        seg = traj[: k + 1]
        path.set_data([p[0] for p in seg], [p[1] for p in seg])
        bot.set_data([seg[-1][0]], [seg[-1][1]])
        info.set_text(f"t = {k * 0.02:5.2f} s   lap {lap.lap_time if lap.success else lap.reason}   "
                      f"RMS {lap.rms_clear_cm} cm")
        return path, bot

    out = os.path.join(ROOT, "figures", "demo_lap.gif")
    anim = FuncAnimation(fig, frame, frames=range(0, len(traj), 10), blit=False)
    anim.save(out, writer=PillowWriter(fps=12), dpi=80)
    plt.close(fig)
    print(f"wrote {out}")
    print(f"success={lap.success} reason={lap.reason} frames={len(traj)}")


if __name__ == "__main__":
    main()
