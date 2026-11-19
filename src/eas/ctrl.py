"""ctypes bindings to the C controller, plus an independent pure-Python reference."""
from __future__ import annotations

import ctypes as C
import os
import subprocess
from dataclasses import dataclass

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
LIB = os.path.join(ROOT, "build", "libctrl.so")


def build_library(force: bool = False) -> str:
    """Compile c/controller.c into build/libctrl.so (needs gcc or clang)."""
    if os.path.exists(LIB) and not force:
        return LIB
    os.makedirs(os.path.dirname(LIB), exist_ok=True)
    src = os.path.join(ROOT, "c", "controller.c")
    for cc in ("gcc", "cc", "clang"):
        try:
            subprocess.run([cc, "-O2", "-Wall", "-shared", "-fPIC", src, "-o", LIB],
                           check=True, capture_output=True)
            return LIB
        except (FileNotFoundError, subprocess.CalledProcessError):
            continue
    raise RuntimeError("no C compiler found")


class CtrlF(C.Structure):
    _fields_ = [("kp", C.c_float), ("kd", C.c_float), ("v_cruise", C.c_float),
                ("d_stop", C.c_float), ("d_slow", C.c_float),
                ("e_prev", C.c_float), ("last_dir", C.c_int8)]


class CtrlQ(C.Structure):
    _fields_ = [("kp_m", C.c_int16), ("kd_m", C.c_int16), ("inv_m", C.c_int16),
                ("v_cruise", C.c_int16), ("d_stop", C.c_int16), ("d_slow", C.c_int16),
                ("thr_lost", C.c_int16),
                ("kp_s", C.c_uint8), ("kd_s", C.c_uint8), ("inv_s", C.c_uint8),
                ("q", C.c_uint8), ("e_prev", C.c_int32), ("last_dir", C.c_int8)]


_lib = None


def lib():
    global _lib
    if _lib is None:
        _lib = C.CDLL(build_library())
        _lib.ctrl_f_init.argtypes = [C.POINTER(CtrlF)] + [C.c_float] * 5
        _lib.ctrl_f_step.argtypes = [C.POINTER(CtrlF), C.POINTER(C.c_float),
                                     C.POINTER(C.c_float), C.POINTER(C.c_float)]
        _lib.ctrl_q_init.argtypes = [C.POINTER(CtrlQ), C.c_uint8, C.POINTER(CtrlF)]
        _lib.ctrl_q_step.argtypes = [C.POINTER(CtrlQ), C.POINTER(C.c_int16),
                                     C.POINTER(C.c_int16), C.POINTER(C.c_int16)]
    return _lib


@dataclass(frozen=True)
class Gains:
    kp: float = 1.6
    kd: float = 6.0
    v_cruise: float = 0.6
    d_stop: float = 0.05      # 0.20 m
    d_slow: float = 0.125     # 0.50 m


class FloatController:
    """Float reference controller implemented in C."""
    kind = "float"

    def __init__(self, gains: Gains = Gains()):
        self.g = gains
        self.s = CtrlF()
        lib().ctrl_f_init(C.byref(self.s), gains.kp, gains.kd, gains.v_cruise,
                          gains.d_stop, gains.d_slow)
        self._ir = (C.c_float * 5)()
        self._us = (C.c_float * 3)()
        self._out = (C.c_float * 2)()

    def step(self, ir, us):
        for i in range(5):
            self._ir[i] = ir[i]
        for i in range(3):
            self._us[i] = us[i]
        lib().ctrl_f_step(C.byref(self.s), self._ir, self._us, self._out)
        return self._out[0], self._out[1]


class FixedController:
    """Fixed-point controller with ``q`` fractional bits (C, int16 I/O)."""
    kind = "fixed"

    def __init__(self, q: int = 15, gains: Gains = Gains()):
        assert 1 <= q <= 15
        self.q = q
        self.one = 1 << q
        gf = CtrlF()
        lib().ctrl_f_init(C.byref(gf), gains.kp, gains.kd, gains.v_cruise,
                          gains.d_stop, gains.d_slow)
        self.s = CtrlQ()
        lib().ctrl_q_init(C.byref(self.s), q, C.byref(gf))
        self._ir = (C.c_int16 * 5)()
        self._us = (C.c_int16 * 3)()
        self._out = (C.c_int16 * 2)()

    def quantise(self, x: float) -> int:
        v = int(round(x * self.one))
        return max(-(self.one - 1), min(self.one - 1, v))

    def step(self, ir, us):
        for i in range(5):
            self._ir[i] = self.quantise(ir[i])
        for i in range(3):
            self._us[i] = self.quantise(us[i])
        lib().ctrl_q_step(C.byref(self.s), self._ir, self._us, self._out)
        return self._out[0] / self.one, self._out[1] / self.one

    def step_raw(self, ir_q, us_q):
        """Integer-in / integer-out step (what the MCU would see)."""
        for i in range(5):
            self._ir[i] = ir_q[i]
        for i in range(3):
            self._us[i] = us_q[i]
        lib().ctrl_q_step(C.byref(self.s), self._ir, self._us, self._out)
        return int(self._out[0]), int(self._out[1])


class ReferenceController:
    """Independent pure-Python implementation of the same algorithm.

    Used by the tests to check the C float code was transcribed correctly.
    """
    kind = "python"

    def __init__(self, g: Gains = Gains()):
        self.g, self.e_prev, self.last_dir = g, 0.0, 1

    @staticmethod
    def _sat(x, lim=1.0):
        return max(-lim, min(lim, x))

    def step(self, ir, us):
        g = self.g
        s = sum(ir)
        num = -2 * ir[0] - ir[1] + ir[3] + 2 * ir[4]
        if s < 0.1:
            e = float(self.last_dir)
        else:
            e = self._sat(num * 0.25)
            if e > 0:
                self.last_dir = 1
            elif e < 0:
                self.last_dir = -1
        de = self._sat(e - self.e_prev)
        self.e_prev = e
        steer = self._sat(g.kp * e + g.kd * de)
        near = min(us)
        w = 0.0
        if near < g.d_slow:
            w = min(1.0, (g.d_slow - near) / (g.d_slow - g.d_stop))
        v, steer = g.v_cruise * (1 - w), (1 - w) * steer
        return self._sat(v + steer), self._sat(v - steer)
