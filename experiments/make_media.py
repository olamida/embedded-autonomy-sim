"""Infographic + animation for embedded-autonomy-sim. Animation replays three real laps (seed 0) of the repo's own C controllers."""
import os, sys, csv, collections
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, "..", "src"))
from media_kit import *
from eas import FixedController, FloatController, Track, run_lap, wavy
FIG = os.path.join(HERE, "..", "figures"); RES = os.path.join(HERE, "..", "results")
BL = [(0.25, 0.9, 4.0), (0.70, 0.9, 4.0)]
wl = list(csv.DictReader(open(os.path.join(RES, "wordlength.csv")))); fpr = list(csv.DictReader(open(os.path.join(RES, "footprint.csv"))))
def succ(q):
    r = [x for x in wl if x["track"] == "wavy" and x["speed"] == "3.0" and x["q"] == str(q)]; return 100 * np.mean([int(x["success"]) for x in r])
m0 = {x["variant"]: x for x in fpr if "Cortex-M0" in x["target"]}


def info():
    infographic(os.path.join(FIG, "infographic.png"), kicker="embedded-autonomy-sim  |  hardware/software co-design",
        title="Your robot's brain has no floating-point unit. How many bits does it actually need to stay on the line?",
        story="Tiny microcontrollers often cannot do decimals in hardware, so every decimal costs time and flash. Fixed-point arithmetic stores a number as a whole number with an agreed decimal point. "
              "The question is how few fractional bits a line-following, obstacle-stopping controller can use before the robot loses the line.",
        steps=[("Write one controller twice", "The same line-follower and obstacle logic in C, once in floating point and once in fixed point."),
               ("Drive laps in simulation", "A simulated robot with noisy infrared sensors runs two tracks at two speeds with obstacles appearing."),
               ("Shrink the word length", "Fractional bits fall from 15 to 1; success is counted over seeds and the code is cross-compiled for size.")],
        stats=[(f"{succ(5):.0f}% vs {succ(1):.0f}%", "laps completed on the wavy track at 3x speed with 5 fractional bits vs 1 bit"),
               (f"{m0['fixed']['text_bytes']} B", f"fixed-point flash on a Cortex-M0, against {m0['float']['text_bytes']} B for float"),
               (f"{m0['fixed']['helper_call_sites']} vs {m0['float']['helper_call_sites']}", "calls to slow software arithmetic routines, fixed-point vs float, on that core")],
        caveat="A 2-D kinematic robot with synthetic sensor noise. Footprint counts bytes and helper calls, not cycles or energy, and gains were not re-tuned for each word length. "
               "It shows the direction and size of the trade-off, not a validated robot.", accent="amber", repo="github.com/olamida/embedded-autonomy-sim")


def anim():
    tr = Track(wavy()); runs = []
    for q, nm, c in ((0, "float", ACC["teal"]), (5, "fixed, 5 fractional bits", ACC["indigo"]), (1, "fixed, 1 fractional bit", ACC["coral"])):
        ctl = FloatController() if q == 0 else FixedController(q)
        r = run_lap(ctl, tr, BL, seed=0, ir_noise=0.05, speed_scale=3.0, record=True); runs.append((nm, c, np.array(r.traj), r))
    fig, _, _ = stage(10.4, 5.6, "Three robots, one wavy track", "Replay of the repo's own C controllers, seed 0, 3x speed, obstacles appear on the line")
    ax = fig.add_axes([0.04, 0.14, 0.58, 0.72]); ax.set_aspect("equal"); ax.axis("off")
    ax.fill(*np.r_[tr.p0, tr.p0[:1]].T, color="#ece7db", alpha=0.0)
    ax.plot(*np.r_[tr.p0, tr.p0[:1]].T, color="#cfc8b8", lw=10, solid_capstyle="round", zorder=1)
    for f, _, _ in BL:
        p = tr.pose_at(f * tr.total)[0]; ax.add_patch(Circle(p, 0.06, fc="none", ec=ACC["amber"], lw=2, ls="--", zorder=3))
    ax.set_xlim(tr.p0[:, 0].min() - 0.15, tr.p0[:, 0].max() + 0.15); ax.set_ylim(tr.p0[:, 1].min() - 0.15, tr.p0[:, 1].max() + 0.15)
    lines, dots = [], []
    for nm, c, t, r in runs:
        (l,) = ax.plot([], [], color=c, lw=(6 if nm == 'float' else 2.4), alpha=(0.45 if nm == 'float' else 1.0), zorder=4); (d,) = ax.plot([], [], "o", color=c, ms=9, mec="white", mew=1.5, zorder=5); lines.append(l); dots.append(d)
    side = fig.add_axes([0.66, 0.14, 0.31, 0.72]); side.axis("off"); side.set_xlim(0, 1); side.set_ylim(0, 1)
    badges = []
    for k, (nm, c, t, r) in enumerate(runs):
        y = 0.80 - k * 0.30
        side.add_patch(FancyBboxPatch((0, y - 0.20), 1, 0.25, boxstyle="round,pad=0,rounding_size=0.02", fc="white", ec=LINE)); side.add_patch(Rectangle((0, y - 0.20), 0.025, 0.25, fc=c, ec="none"))
        side.text(0.07, y + 0.01, nm, fontsize=10.5, fontweight="bold", va="center")
        badges.append(side.text(0.07, y - 0.11, "", fontsize=11, fontweight="bold", va="center", color=c))
    ct = caption(fig, ""); step = 6; nfr = int(np.ceil(max(len(r[2]) for r in runs) / step))
    def upd(i):
        k = i * step
        for j, (nm, c, t, r) in enumerate(runs):
            e = min(k, len(t) - 1); lines[j].set_data(t[:e + 1, 0], t[:e + 1, 1]); dots[j].set_data([t[e, 0]], [t[e, 1]])
            done = k >= len(t) - 1
            badges[j].set_text(("LOST THE LINE" if not r.success else "LAP COMPLETE") if done else "driving...")
        ct.set_text("One fractional bit is too coarse to steer: that robot loses the line in the first corner. Five bits drive like float.")
    print("gif", render_gif(fig, upd, nfr, os.path.join(FIG, "anim_laps.gif"), fps=16, colors=64, hold_last=20))
if __name__ == "__main__": info(); anim()
