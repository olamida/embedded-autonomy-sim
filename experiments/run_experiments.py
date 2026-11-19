"""Word-length x speed x track sweep. Writes results/wordlength.csv and results/agreement.csv.

    python experiments/run_experiments.py          # full (about 5 min on 2 cores)
    python experiments/run_experiments.py --quick  # smoke run, writes results/quick/
"""
import argparse
import csv
import os
import random
import sys
import time
from multiprocessing import Pool

ROOT = os.path.join(os.path.dirname(__file__), "..")
sys.path.insert(0, os.path.join(ROOT, "src"))
from eas import (FixedController, FloatController, ReferenceController, Track,  # noqa: E402
                 run_lap, stadium, wavy)

TRACKS = {"stadium": stadium, "wavy": wavy}
BLOCKERS = [(0.25, 0.9, 4.0), (0.70, 0.9, 4.0)]     # (arc fraction, appear dist m, dwell s)


def make(q):
    return FloatController() if q == 0 else FixedController(q)


def one(job):
    track, speed, q, seed = job
    r = run_lap(make(q), Track(TRACKS[track]()), BLOCKERS, seed=seed, ir_noise=0.05,
                speed_scale=speed)
    return dict(track=track, speed=speed, q=q, seed=seed, success=int(r.success),
                reason=r.reason, lap_time=r.lap_time if r.lap_time else "",
                rms_cm=round(r.rms_clear_cm, 4) if r.rms_clear_cm is not None else "",
                max_err_cm=round(r.max_err_cm, 3),
                min_clear_cm=round(r.min_clearance_cm, 3) if r.min_clearance_cm is not None else "")


def agreement(n=4000, seed=0):
    """Open-loop: same random sensor frames into float and fixed controllers."""
    rng = random.Random(seed)
    rows = []
    for q in (15, 12, 10, 8, 6, 5, 4, 3, 2, 1):
        f, x = FloatController(), FixedController(q)
        errs = []
        for _ in range(n):
            ir = [rng.random() ** 2 for _ in range(5)]
            us = [rng.random() for _ in range(3)]
            # quantise the same way the fixed controller will, so only arithmetic differs
            irq = [x.quantise(v) / x.one for v in ir]
            usq = [x.quantise(v) / x.one for v in us]
            a, b = f.step(irq, usq), x.step(irq, usq)
            errs.append(max(abs(a[0] - b[0]), abs(a[1] - b[1])))
        rows.append(dict(q=q, mean_abs_err=sum(errs) / n, max_abs_err=max(errs)))
    return rows


def write(path, rows):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("wrote", os.path.relpath(path), len(rows), "rows")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    a = ap.parse_args()
    out = os.path.join(ROOT, "results", "quick" if a.quick else "")
    qs = [0, 15, 8, 4, 2, 1] if a.quick else [0, 15, 12, 10, 8, 6, 5, 4, 3, 2, 1]
    seeds = range(4) if a.quick else range(30)
    jobs = [(t, sp, q, sd) for t in TRACKS for sp in (1.0, 3.0) for q in qs for sd in seeds]
    t0 = time.time()
    print(len(jobs), "laps")
    with Pool(2) as pool:
        rows = pool.map(one, jobs, chunksize=4)
    write(os.path.join(out, "wordlength.csv"), rows)
    write(os.path.join(out, "agreement.csv"), agreement(500 if a.quick else 4000))
    print(f"done in {time.time() - t0:.0f}s")


if __name__ == "__main__":
    main()
