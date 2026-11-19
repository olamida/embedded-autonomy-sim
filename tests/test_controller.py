import random

import pytest

from eas import (FixedController, FloatController, Gains, ReferenceController, Track,
                 run_lap, stadium)


def random_frame(rng):
    return [rng.random() ** 2 for _ in range(5)], [rng.random() for _ in range(3)]


def test_c_float_matches_independent_python_reference():
    rng = random.Random(1)
    c, ref = FloatController(), ReferenceController()
    for _ in range(3000):
        ir, us = random_frame(rng)
        a, b = c.step(ir, us), ref.step(ir, us)
        assert abs(a[0] - b[0]) < 1e-5 and abs(a[1] - b[1]) < 1e-5


def test_q15_is_close_to_float():
    rng = random.Random(2)
    f, x = FloatController(), FixedController(15)
    worst = 0.0
    for _ in range(3000):
        ir, us = random_frame(rng)
        irq = [x.quantise(v) / x.one for v in ir]
        usq = [x.quantise(v) / x.one for v in us]
        a, b = f.step(irq, usq), x.step(irq, usq)
        worst = max(worst, abs(a[0] - b[0]), abs(a[1] - b[1]))
    assert worst < 5e-3


def test_error_shrinks_with_more_fractional_bits():
    def mean_err(q, n=1500):
        rng = random.Random(3)
        f, x = FloatController(), FixedController(q)
        tot = 0.0
        for _ in range(n):
            ir, us = random_frame(rng)
            irq = [x.quantise(v) / x.one for v in ir]
            usq = [x.quantise(v) / x.one for v in us]
            a, b = f.step(irq, usq), x.step(irq, usq)
            tot += abs(a[0] - b[0]) + abs(a[1] - b[1])
        return tot / n
    assert mean_err(12) < mean_err(8) < mean_err(4) < mean_err(2)


@pytest.mark.parametrize("q", [3, 8, 15])
def test_outputs_never_overflow_for_any_valid_input(q):
    """Fuzz the full int16 input range allowed at this word length."""
    x = FixedController(q)
    one = 1 << q
    rng = random.Random(q)
    for _ in range(20000):
        ir = [rng.randint(0, one - 1) for _ in range(5)]
        us = [rng.randint(0, one - 1) for _ in range(3)]
        lo, hi = x.step_raw(ir, us)
        assert -one < lo < one and -one < hi < one


def test_extreme_inputs_are_safe():
    x = FixedController(15)
    for ir in ([0] * 5, [32767] * 5, [32767, 0, 0, 0, 32767]):
        for us in ([0] * 3, [32767] * 3, [0, 32767, 0]):
            lo, hi = x.step_raw(ir, us)
            assert -32768 < lo < 32768 and -32768 < hi < 32768


def test_stops_when_obstacle_is_at_stop_distance():
    for ctrl in (FloatController(), FixedController(12)):
        out = ctrl.step([0, 0, 1, 0, 0], [0.04, 0.04, 0.04])      # 16 cm: inside stop distance
        assert abs(out[0]) < 0.05 and abs(out[1]) < 0.05


def test_line_to_the_right_steers_right():
    for ctrl in (FloatController(), FixedController(12)):
        l, r = ctrl.step([0, 0, 0, 0.5, 1.0], [1.0, 1.0, 1.0])
        assert l > r                         # left wheel faster -> turn right


def test_lap_completes_float_and_q8_on_clear_track():
    tr = Track(stadium())
    for ctrl in (FloatController(), FixedController(8)):
        r = run_lap(ctrl, tr, [], seed=0)
        assert r.success and r.rms_clear_cm < 1.5


def test_blocker_causes_stop_not_collision():
    tr = Track(stadium())
    blockers = [(0.25, 0.9, 4.0)]
    for ctrl in (FloatController(), FixedController(8)):
        clear = run_lap(type(ctrl)() if ctrl.kind == "float" else FixedController(8), tr, [], seed=1)
        r = run_lap(ctrl, tr, blockers, seed=1)
        assert r.success and r.min_clearance_cm > 0
        assert r.lap_time > clear.lap_time + 2.0         # it actually waited


def test_simulation_is_deterministic():
    tr = Track(stadium())
    a = run_lap(FixedController(6), tr, [(0.25, 0.9, 4.0)], seed=5)
    b = run_lap(FixedController(6), tr, [(0.25, 0.9, 4.0)], seed=5)
    assert (a.lap_time, a.rms_clear_cm, a.min_clearance_cm) == (b.lap_time, b.rms_clear_cm, b.min_clearance_cm)


def test_regression_q15_saturated_error_state_does_not_wrap():
    """e = +1.0 is 2^15 at q=15; storing it in int16 once flipped its sign and
    swapped the wheel commands on the next frame (found by the agreement sweep)."""
    f, x = FloatController(), FixedController(15)
    seq = [([0, 0, 0, 0, 0], [1, 1, 1]),                   # lost line, last_dir=+1 -> e = +1
           ([0.0, 0.5, 0.06, 0.15, 0.85], [0.5, 0.5, 0.5])]
    for ir, us in seq:
        a, b = f.step(ir, us), x.step(ir, us)
    assert abs(a[0] - b[0]) < 5e-3 and abs(a[1] - b[1]) < 5e-3
