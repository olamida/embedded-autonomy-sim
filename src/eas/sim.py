"""2D differential-drive simulator: line track, IR array, ultrasonic ranges.

Everything is seeded and runs without hardware. The controller under test is
any object with ``step(ir, us) -> (left, right)`` (see ctrl.py).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np

# robot / sensor parameters (SI units)
WHEEL_BASE = 0.12
V_MAX = 0.8                 # wheel speed at command = 1.0  [m/s]
BODY_R = 0.07
IR_X = 0.06                 # IR array is 6 cm ahead of the axle
IR_SPACING = 0.015
IR_HALF_WIDTH = 0.02        # reflectance falls to 0 at 2 cm from the line centre
US_MAX = 4.0
US_ANGLES = (math.radians(40), 0.0, math.radians(-40))   # left, front, right
DT = 0.02                   # 50 Hz control + physics step
TAU = 0.10                  # first-order wheel-speed lag [s] (braking is not instant)


def stadium(straight: float = 2.0, radius: float = 0.6, n_arc: int = 60):
    """Closed stadium-shaped track as a dense polyline (x, y)."""
    pts = []
    half = straight / 2
    pts += [(x, -radius) for x in np.linspace(-half, half, 40, endpoint=False)]
    for a in np.linspace(-math.pi / 2, math.pi / 2, n_arc, endpoint=False):
        pts.append((half + radius * math.cos(a), radius * math.sin(a)))
    pts += [(x, radius) for x in np.linspace(half, -half, 40, endpoint=False)]
    for a in np.linspace(math.pi / 2, 3 * math.pi / 2, n_arc, endpoint=False):
        pts.append((-half + radius * math.cos(a), radius * math.sin(a)))
    return np.array(pts)


def wavy(radius: float = 0.9, amp: float = 0.25, lobes: int = 3, n: int = 360):
    """Closed curvy track (a wobbling circle): harder than the stadium."""
    th = np.linspace(0, 2 * math.pi, n, endpoint=False)
    r = radius + amp * np.sin(lobes * th)
    return np.stack([r * np.cos(th), r * np.sin(th)], axis=1)


class Track:
    def __init__(self, pts: np.ndarray):
        self.p0 = pts
        self.p1 = np.roll(pts, -1, axis=0)
        self.d = self.p1 - self.p0
        self.len = np.hypot(self.d[:, 0], self.d[:, 1])
        self.cum = np.concatenate([[0.0], np.cumsum(self.len)[:-1]])
        self.total = float(self.len.sum())
        self.dd = (self.d ** 2).sum(axis=1)

    def nearest(self, p: np.ndarray) -> Tuple[float, float]:
        """(signed distance to the line, arc position of nearest point)."""
        rel = p - self.p0
        t = np.clip((rel * self.d).sum(axis=1) / self.dd, 0.0, 1.0)
        proj = self.p0 + self.d * t[:, None]
        diff = p - proj
        dist2 = (diff ** 2).sum(axis=1)
        k = int(np.argmin(dist2))
        cross = self.d[k, 0] * diff[k, 1] - self.d[k, 1] * diff[k, 0]
        sign = 1.0 if cross >= 0 else -1.0
        return sign * math.sqrt(dist2[k]), float(self.cum[k] + t[k] * self.len[k])

    def pose_at(self, s: float) -> Tuple[np.ndarray, float]:
        s = s % self.total
        k = int(np.searchsorted(self.cum, s, side="right") - 1)
        t = (s - self.cum[k]) / self.len[k]
        pos = self.p0[k] + self.d[k] * t
        return pos, math.atan2(self.d[k, 1], self.d[k, 0])


@dataclass
class LapResult:
    success: bool
    reason: str                   # "ok" | "collision" | "lost" | "timeout"
    lap_time: Optional[float]
    rms_clear_cm: Optional[float]  # cross-track RMS where no obstacle is near
    max_err_cm: float
    min_clearance_cm: Optional[float]
    steps: int
    traj: List[Tuple[float, float]] = field(default_factory=list)


def _ray_circle(o, d, c, r):
    oc = o - c
    b = oc @ d
    disc = b * b - (oc @ oc - r * r)
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    return t if t > 0 else None


def run_lap(controller, track: Track, obstacles: List[Tuple[float, float, float]],
            seed: int = 0, ir_noise: float = 0.02, us_noise: float = 0.01,
            obstacle_r: float = 0.06, max_time: float = 80.0,
            record: bool = False, speed_scale: float = 1.0) -> LapResult:
    rng = np.random.default_rng(seed)
    # obstacles: (arc fraction, appear_dist m, dwell s). A blocker appears on the line
    # `appear_dist` metres ahead of the robot's progress and stays for `dwell` seconds.
    obs_pos = [track.pose_at(f * track.total)[0] for f, _, _ in obstacles]
    obs_trigger = [f * track.total - d for f, d, _ in obstacles]
    obs_dwell = [w for _, _, w in obstacles]
    obs_start: List[Optional[float]] = [None] * len(obstacles)

    pos, hd = track.pose_at(0.0)
    x = pos + rng.uniform(-0.02, 0.02) * np.array([-math.sin(hd), math.cos(hd)])
    th = hd + rng.uniform(-0.09, 0.09)
    sensors_y = [-(i - 2) * IR_SPACING for i in range(5)]     # index 4 = rightmost

    unwrapped, last_s = 0.0, 0.0
    vl_act = vr_act = 0.0
    err_sq, n_err, max_err = 0.0, 0, 0.0
    min_clear = None
    traj = []
    for step in range(int(max_time / DT)):
        t_now = step * DT
        for k in range(len(obstacles)):
            if obs_start[k] is None and unwrapped >= obs_trigger[k]:
                obs_start[k] = t_now
        centers = [obs_pos[k] for k in range(len(obstacles))
                   if obs_start[k] is not None and t_now < obs_start[k] + obs_dwell[k]]
        c, s_ = math.cos(th), math.sin(th)
        fwd = np.array([c, s_])
        left = np.array([-s_, c])
        # IR array
        ir = []
        for yl in sensors_y:
            p = x + IR_X * fwd + yl * left
            dist, _ = track.nearest(p)
            r = max(0.0, 1.0 - abs(dist) / IR_HALF_WIDTH) + rng.normal(0, ir_noise)
            ir.append(min(1.0, max(0.0, r)))
        # ultrasonic ranges
        us = []
        for a in US_ANGLES:
            d = np.array([math.cos(th + a), math.sin(th + a)])
            best = US_MAX
            for cc in centers:
                t = _ray_circle(x, d, cc, obstacle_r)
                if t is not None and t < best:
                    best = t
            best = min(US_MAX, max(0.02, best + rng.normal(0, us_noise)))
            us.append(round(best * 100) / 100 / US_MAX)       # cm resolution, / 4 m
        # control + physics
        cl, cr = controller.step(ir, us)
        vl_cmd, vr_cmd = cl * V_MAX * speed_scale, cr * V_MAX * speed_scale
        vl_act += (vl_cmd - vl_act) * DT / TAU
        vr_act += (vr_cmd - vr_act) * DT / TAU
        v, w = 0.5 * (vl_act + vr_act), (vr_act - vl_act) / WHEEL_BASE
        th += w * DT
        x = x + v * DT * np.array([math.cos(th), math.sin(th)])
        if record:
            traj.append((float(x[0]), float(x[1])))
        # bookkeeping
        cross, s_now = track.nearest(x)
        ds = s_now - last_s
        if ds < -track.total / 2:
            ds += track.total
        elif ds > track.total / 2:
            ds -= track.total
        unwrapped += ds
        last_s = s_now
        near_obs = False
        for cc in centers:
            dist = float(np.hypot(*(x - cc)))
            clear = dist - obstacle_r - BODY_R
            min_clear = clear if min_clear is None else min(min_clear, clear)
            if clear < 0:
                return LapResult(False, "collision", None, _rms(err_sq, n_err),
                                 max_err * 100, 100 * min_clear, step, traj)
            if dist < 0.6:
                near_obs = True
        max_err = max(max_err, abs(cross))
        if not near_obs:
            err_sq += cross * cross
            n_err += 1
        if abs(cross) > 0.25:
            return LapResult(False, "lost", None, _rms(err_sq, n_err),
                             max_err * 100, _cm(min_clear), step, traj)
        if unwrapped >= track.total:
            return LapResult(True, "ok", (step + 1) * DT, _rms(err_sq, n_err),
                             max_err * 100, _cm(min_clear), step, traj)
    return LapResult(False, "timeout", None, _rms(err_sq, n_err), max_err * 100,
                     _cm(min_clear), step, traj)


def _rms(sq, n):
    return 100 * math.sqrt(sq / n) if n else None


def _cm(x):
    return None if x is None else 100 * x
