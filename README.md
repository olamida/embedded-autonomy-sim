# embedded-autonomy-sim

![ci](https://github.com/olamida/embedded-autonomy-sim/actions/workflows/ci.yml/badge.svg)


A small obstacle-aware line-following controller written **twice in C**: a float reference and a
**fixed-point version with a run-time word length (1-15 fractional bits)**, no division and no libm.
The C code is driven from Python (ctypes) inside a seeded 2D differential-drive simulator, so the
question "how few bits can the controller get away with?" is answered by closed-loop experiments, and
the code size is measured by cross-compiling for an 8-bit AVR and a Cortex-M0. **No hardware
is involved**; compilation only. Built to connect my MSc work in embedded systems to autonomy research.

![word length](figures/fig_wordlength.png)

## What it contains
* `c/controller.{h,c}`: PD line following (5 IR sensors) + speed scaling from the nearest of 3 ultrasonic beams, float and fixed variants.
* `src/eas/sim.py`: unicycle simulator, wheel-speed lag (tau = 0.1 s), sensor noise, stadium and wavy tracks, blockers that appear 0.9 m ahead and stay 4 s.
* `src/eas/ctrl.py`: ctypes bindings + an independent pure-Python reference of the same algorithm.
* `experiments/`: word-length sweep, float-vs-fixed agreement, footprint measurement, figures.
* `tests/`: 13 tests (C float vs Python reference; fixed vs float; overflow fuzzing over the full int16 range; stop-at-obstacle; determinism; a regression test for a real bug, below).

## Results (30 seeds per cell; `results/*.csv`)
Closed loop, 2 tracks x speed scale 1x and 3x, IR noise 0.05, two blockers per lap.

* **Q5 or more completed all 120 laps** (30 seeds x 4 conditions) with 0 collisions; float also 120/120.
* Tracking error barely moves down to ~Q6: stadium at 1x has cross-track RMS 0.168 cm (float), 0.165 (Q8), 0.161 (Q6), 0.215 (Q4), 0.461 (Q2).
* The hard condition is the wavy track at 3x speed: Q5 and above 30/30, Q4 28/30, Q3 25/30, Q2 28/30 (failures are "lost the line" or timeout, never a collision), float 30/30.
* **Q1 fails everywhere** (0/30): the 1-bit controller cannot represent its own gains. On the stadium, 10 of 30 laps end in a collision.
* Open-loop agreement vs float on random frames: mean abs error 6e-5 (Q15), 5e-4 (Q12), 2.5e-3 (Q10), 7.8e-3 (Q8), 3.7e-2 (Q6). The maximum error is occasionally ~1.4 at Q<=10: that is a **decision-boundary flip** (a frame whose sensor sum lands on one side of the "line lost" threshold in float and the other after rounding), not smooth arithmetic error.

### Code size, no hardware (`results/footprint.csv`, clang -Os, step function only)
| target | float | fixed |
|---|---|---|
| ATmega328P (8-bit) | 1256 B, **40 soft-float helper call sites** | 1476 B, 5 `__mulsi3` call sites |
| Cortex-M0 (no FPU) | 568 B, **40 helper call sites** | **380 B, 0 helper calls** |

The helper-call count matters more than bytes: every `__mulsf3`/`__addsf3` is a software routine costing tens of
cycles on a chip without an FPU. On the AVR the fixed version is *larger* in bytes (32-bit multiplies via `__mulsi3`); I did not measure cycles.

## A bug the experiments found
At Q15 the error state `e = +1.0` equals 2^15, which does not fit the `int16` I used to store it; it wrapped to -1.0 and, on the next
frame, **swapped the two wheel commands**. It surfaced as a 1.4 maximum error in the agreement sweep. Fix: store the state in `int32`;
`test_regression_q15_saturated_error_state_does_not_wrap` fails on the old code and passes now (checked). My earlier "never overflows" fuzz test only
checked that outputs stayed in range, which a wrapped value also satisfies; the lesson is to compare against a reference, not just bounds.

## Limitations
* Simulated sensors and a kinematic robot; no real-time, interrupt or timing behaviour, no cycle counts.
* Success is for this controller and these tracks; gains were hand-tuned once, not per word length.
* Quantisation here is round-to-nearest on inputs and rounded multiplies; other schemes (truncation, stochastic) not studied.

## Reproduce
```bash
pip install numpy matplotlib pytest      # needs gcc (host) and, for footprint, clang with AVR+ARM backends
PYTHONPATH=src python -m pytest -q tests                 # 13 passed
python experiments/run_experiments.py                    # ~75 s, 2 processes
python experiments/measure_footprint.py && python experiments/make_figures.py
```
MIT licensed.


## Simulated animation

[![Fixed-point controller completing a lap with a blocker](figures/demo_lap.gif)](figures/demo_lap.gif)

*Fixed-point controller completing a lap with a blocker. Regenerate with `python experiments/make_animation.py`; the frames are produced by this project's own simulator.*


## How this connects

Shares embedded-numerics concerns with [`iot-energy-lab`](https://github.com/olamida/iot-energy-lab); supplies the low-level control layer discussed in [`stc-corridors`](https://github.com/olamida/stc-corridors).

## Portfolio documentation

- [`APP-GUIDE.md`](APP-GUIDE.md) — work executed and work still to do.
- [`USER-GUIDE.md`](USER-GUIDE.md) — end-user manual.
- [`PENDING-TASKS.md`](PENDING-TASKS.md) — AI session-continuity ledger.
- [`SYSTEM-DOCUMENTATION.md`](SYSTEM-DOCUMENTATION.md) — developer/architecture reference.
