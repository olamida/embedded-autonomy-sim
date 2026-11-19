# USER-GUIDE — embedded-autonomy-sim

End-user manual. You do not need to edit code to follow this guide.

## 1. What you can do with it

A line-following + obstacle controller written twice in C (float and Q-format fixed point), evaluated in a seeded differential-drive simulator.

The research question is: *How few bits can a fixed-point line-following controller get away with?*

## 2. Install

```bash
git clone https://github.com/olamida/embedded-autonomy-sim.git
cd embedded-autonomy-sim
pip install -r requirements.txt   # a C compiler (gcc) is required to build the controller
```

Python 3.10+ is assumed. On Windows use `.venv\Scripts\activate` instead of
`source .venv/bin/activate` if you create a virtual environment.

## 3. Watch the animation

Open `figures/demo_lap.gif` directly on GitHub or in any image viewer; GitHub plays
GIFs inline. The animation shows: One closed-loop lap of the stadium track with a temporary blocker, rendered from the simulator trajectory using the pure-Python reference controller.

To regenerate it from source:

```bash
python experiments/make_animation.py
```

## 4. Verify the installation

```bash
PYTHONPATH=src python -m pytest -q tests
```

A passing run prints a test summary with no failures. If a C compiler is
mentioned as missing, install a system C compiler (gcc on Linux, Xcode command
line tools on macOS, MinGW/MSVC on Windows) and rerun.

## 5. Run the full experiments

```bash
python experiments/run_experiments.py && python experiments/measure_footprint.py && python experiments/make_figures.py
```

Outputs appear in `results/` (CSV/JSON/Markdown tables) and `figures/`
(PNG/GIF). Re-running with the shipped seeds should reproduce the shipped
numbers; small differences can occur with different library versions.

## 6. How to read the outputs

- Q5 or more completed all 120 laps (30 seeds x 4 conditions) with 0 collisions; float also 120/120 — `results/wordlength.csv`.
- Stadium at 1x cross-track RMS: 0.168 cm float, 0.165 Q8, 0.161 Q6, 0.215 Q4, 0.461 Q2 — `results/wordlength.csv`.
- Hard wavy track at 3x: Q5+ 30/30, Q4 28/30, Q3 25/30, Q2 28/30, float 30/30 — `results/wordlength.csv`.
- Code size (clang -Os): Cortex-M0 fixed 380 B with 0 helper calls vs float 568 B with 40; AVR fixed 1476 B vs float 1256 B — `results/footprint.csv`.

## 7. Known limitations (please read)

- Simulated sensors and kinematic robot; no real-time, interrupt or timing behaviour and no cycle counts.
- Gains were hand-tuned once, not per word length; success is for these tracks only.
- Only round-to-nearest quantisation was studied.

## 8. Troubleshooting

| Symptom | Likely cause | Action |
|---|---|---|
| `ModuleNotFoundError` | Running from the wrong directory or missing `PYTHONPATH=src` | Run from the repository root and use the exact command in section 4. |
| Build fails with "gcc not found" | No system C compiler | Install gcc/Xcode CLT/MinGW; the pure-Python reference is only for the animation. |
| Animation script cannot find sibling repo | `stc-corridors` not beside `stc-formal` | Clone both repositories side by side, or install `stc` into the environment. |
| Numbers differ from README | Different seeds or library versions | Use the command in section 5 and compare against `results/` in the repo. |

## 9. Getting help

Open an issue with the exact command, your OS/Python version and the last 20
lines of output. Please do not attach private or employer data.
