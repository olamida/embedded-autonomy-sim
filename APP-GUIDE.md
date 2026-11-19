# APP-GUIDE — embedded-autonomy-sim

**Question:** How few bits can a fixed-point line-following controller get away with?

**One-line summary:** A line-following + obstacle controller written twice in C (float and Q-format fixed point), evaluated in a seeded differential-drive simulator.

This guide records what the application/project has already done and what is still
to be done. It is the session-to-session entry point: read this first, then
`USER-GUIDE.md` to run it, `SYSTEM-DOCUMENTATION.md` to change it, and
`PENDING-TASKS.md` for the live work ledger.

## Work already executed

- Wrote `c/controller.c` with a float reference and a run-time word-length (Q1–Q15) fixed-point variant; no division and no libm in the fixed path.
- Bound the C library into Python with ctypes and added an independent pure-Python reference of the same algorithm.
- Built a unicycle simulator with wheel-speed lag, IR sensor noise, ultrasonic beams, stadium and wavy tracks, and temporary blockers.
- Ran a word-length sweep (30 seeds x 2 tracks x 2 speeds) and an open-loop float-vs-fixed agreement sweep; results in `results/*.csv`.
- Cross-compiled the step function with clang -Os for ATmega328P and Cortex-M0 and counted helper call sites.
- Found and fixed a real Q15 bug: error state +1.0 overflowed int16 and swapped wheel commands; added a regression test.
- Wrote 13 tests including full-int16 overflow fuzzing and determinism checks.
- Rendered a full lap as `figures/demo_lap.gif` using the pure-Python reference so no compiler is needed to regenerate it.

## Work to be executed (next)

- Measure cycle counts and real-time/interrupt behaviour on hardware (currently compilation only).
- Study other quantisation schemes (truncation, stochastic rounding) and per-word-length gain tuning.
- Port the controller to a real robot and compare with the simulated results.
- Extend to dynamic obstacles and a formal corridor-tracking guarantee.

## High-level flow

1. Configure a seeded scenario / task set / signal.
2. Run the simulator or experiment script in this repository.
3. Metrics are written to `results/`; figures to `figures/`.
4. The animation in `figures/demo_lap.gif` is rendered from the same simulator state.

## Commands at a glance

| Purpose | Command |
|---|---|
| Install | `pip install -r requirements.txt   # a C compiler (gcc) is required to build the controller` |
| Verify | `PYTHONPATH=src python -m pytest -q tests` |
| Experiments | `python experiments/run_experiments.py && python experiments/measure_footprint.py && python experiments/make_figures.py` |
| Animation | `python experiments/make_animation.py` |

## Where this connects

Shares embedded-numerics concerns with `iot-energy-lab`; supplies the low-level control layer discussed in `stc-corridors`.

## Honesty notes

All numbers quoted in this repository come from files under `results/`.
Simulation-only results are not hardware measurements, and the documented
limitations in `README.md` are part of the deliverable.
