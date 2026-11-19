# SYSTEM-DOCUMENTATION — embedded-autonomy-sim

Deep technical / developer documentation. For running instructions see
`USER-GUIDE.md`; for the work ledger see `PENDING-TASKS.md`.

## 1. Purpose and scope

A line-following + obstacle controller written twice in C (float and Q-format fixed point), evaluated in a seeded differential-drive simulator.

Research question: **How few bits can a fixed-point line-following controller get away with?**

This is a simulation study. No hardware measurements, external datasets or
proprietary data are involved. The repository is intentionally small enough to
be read end-to-end by a reviewer in one sitting.

## 2. Architecture

| Component | Responsibility |
|---|---|
| `c/controller.{h,c}` | Portable C controller: PD line following from 5 IR sensors, speed scaling from 3 ultrasonic beams. |
| `src/eas/ctrl.py` | ctypes bindings, FloatController, FixedController, independent ReferenceController. |
| `src/eas/sim.py` | Track geometry, ray-circle sensing, closed-loop physics, LapResult with optional trajectory. |
| `experiments/run_experiments.py` | Word-length and agreement sweeps. |
| `experiments/measure_footprint.py` | clang -Os cross-compilation and helper-call counting. |

Dependencies flow one way: configuration/scenario → model/algorithm →
experiment runner → results → figures/animation. The simulator does not read
its own results; results are an output only.

## 3. Data flow

1. A seeded scenario, task set, signal or topology is constructed.
2. The core model advances in discrete steps (ticks or control steps).
3. Metrics are accumulated independently of the decision logic where possible
   (for example, a ground-truth collision checker rather than the agents' beliefs).
4. `experiments/` writes machine-readable results under `results/`.
5. `make_figures.py` and `make_animation.py` read those results or re-run the
   seeded simulator to produce visual artefacts.

## 4. Algorithms / numerical methods

See `README.md` for the high-level description and, where present,
`docs/DESIGN.md` or `DEVELOPMENT_GUIDE.md` for the full derivation. The
implementation is the authoritative reference: start at the module table in
section 2 and follow the entry point used by `PYTHONPATH=src python -m pytest -q tests`.

Reproducibility rules:
- Every stochastic component is driven by an explicit seed.
- Experiment parameters are recorded in the result rows.
- A change to a result number requires regenerating the CSV/JSON, not editing prose.

## 5. Results and evidence

- Q5 or more completed all 120 laps (30 seeds x 4 conditions) with 0 collisions; float also 120/120 — `results/wordlength.csv`.
- Stadium at 1x cross-track RMS: 0.168 cm float, 0.165 Q8, 0.161 Q6, 0.215 Q4, 0.461 Q2 — `results/wordlength.csv`.
- Hard wavy track at 3x: Q5+ 30/30, Q4 28/30, Q3 25/30, Q2 28/30, float 30/30 — `results/wordlength.csv`.
- Code size (clang -Os): Cortex-M0 fixed 380 B with 0 helper calls vs float 568 B with 40; AVR fixed 1476 B vs float 1256 B — `results/footprint.csv`.

## 6. Animation pipeline

`python experiments/make_animation.py` renders `figures/demo_lap.gif`. It uses the project's own simulator
(or an explicitly documented pure-Python reference of the same controller) and
Matplotlib's Pillow writer. Frames are subsampled to keep the GIF small; the
underlying trajectory is not resampled or smoothed. One closed-loop lap of the stadium track with a temporary blocker, rendered from the simulator trajectory using the pure-Python reference controller.

## 7. Build, test and CI

```bash
pip install -r requirements.txt   # a C compiler (gcc) is required to build the controller
PYTHONPATH=src python -m pytest -q tests
python experiments/run_experiments.py && python experiments/measure_footprint.py && python experiments/make_figures.py
python experiments/make_animation.py
```

CI (`.github/workflows/ci.yml`) runs on push and pull request. Jobs install the
documented dependencies, set `PYTHONPATH=src` where required, and run the test
suite. Repositories that call C code install a system compiler in CI; footprint
measurement with cross-compilers is deliberately optional.

## 8. Extension points

- Add a new scenario/policy by extending the corresponding factory or registry
  and a seeded test, then re-run the full experiment suite.
- Add a new metric by writing it into the result row and updating
  `experiments/summarize.py` and the README table together.
- Add a new animation by recording the relevant simulator state (prefer an
  optional `record` flag over duplicating the stepping logic) and saving via
  `FuncAnimation`/`PillowWriter` in `experiments/`.

## 9. Known limitations

- Simulated sensors and kinematic robot; no real-time, interrupt or timing behaviour and no cycle counts.
- Gains were hand-tuned once, not per word length; success is for these tracks only.
- Only round-to-nearest quantisation was studied.

## 10. Relation to the rest of the portfolio

Shares embedded-numerics concerns with `iot-energy-lab`; supplies the low-level control layer discussed in `stc-corridors`.

## 11. Release metadata

`CITATION.cff` carries title, author (Yusuf Ndanusa Yahaya), version 0.1.0,
release date, repository URL and MIT license. No DOI or ORCID is claimed.
