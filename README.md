# Multi-Sensor Drone Detection & Tracking Platform

A civilian, defensive, educational platform that simulates, detects, tracks, and
visualizes drone-like moving objects using multiple sensor sources.

Python simulates the world and the sensors; a C++17 engine performs the tracking;
Python analyses and visualizes the results. The split is deliberate and mirrors how
software-in-the-loop environments are actually built — the software under test is one
program, the simulation environment is separate infrastructure. See
[ADR-006](docs/design-decisions.md).

> **Status: V0.3.** The simulator, radar model, and a linear Kalman filter work end to
> end. Data association, multi-target tracking, the camera, and sensor fusion are not
> implemented. Every performance figure below was measured; nothing is projected.

## Scope

This project is strictly educational and defensive. It performs detection, tracking,
and estimation only. It does not implement weapon control, fire control, guidance,
interception, or engagement logic, and it will not. All sensor data originates from
simulation or from recorded civilian footage (CON-001, CON-004).

## What works today

```
scenario YAML  →  simulator (Python)  →  measurements.jsonl  →  tracker (C++)  →  tracks.jsonl  →  metrics (Python)
```

| Capability | Version | Status |
|---|---|---|
| Scenario-driven constant-velocity world, 10+ targets | 0.1 | Working |
| Radar model: range/bearing noise, detection probability, false alarms | 0.2 | Working |
| Linear Kalman filter with converted radar measurements | 0.3 | Working |
| Position/velocity RMSE and NIS consistency scoring | 0.3 | Working |
| Data association and gating | 0.5 | Not started |
| Multi-target tracking and track management | 0.6 | Not started |
| Bearing-only camera, EKF, sensor fusion | 0.9 | Not started |

## Measured results

Scenario `G_single_clean`: one constant-velocity target, one 10 Hz radar at 447 m with
2 m range noise and 1° bearing noise, no clutter, 570 detections over 60 s. Measured on
DEV-1; full detail and method in [`docs/test-results.md`](docs/test-results.md).

| | |
|---|---|
| Unfiltered measurement position RMSE | 6.90 m |
| Filter position RMSE (after 5 s settling) | **1.81 m** |
| Filter velocity RMSE (after 5 s settling) | **0.67 m/s** |
| Improvement over a single measurement | **3.82×** |
| NIS mean (expected 2.0) | 1.87, −1.53 s.e. |
| NIS inside the 95% interval (SYS-006 needs ≥ 90%) | **94.55%** |

The Python reference filter and the C++ engine agree, over the same 570 measurements,
to within half the resolution `tracks.jsonl` is written at — that is, exactly.

## Quick start

Python tooling (simulation, analysis, plotting):

```bash
python -m venv .venv && . .venv/bin/activate && pip install -e "./python[dev]"
```

C++ engine:

```bash
cmake -B build -G Ninja && cmake --build build
```

Run the whole pipeline:

```bash
python -m mstt.sim.run --scenario config/scenarios/G_single_clean.yaml
```

```bash
./build/apps/tracker --run data/runs/G_single_clean --q 0.5
```

```bash
python -m mstt.analysis.evaluate --run data/runs/G_single_clean
```

```bash
python -m mstt.viz.plot_tracks --run data/runs/G_single_clean
```

Tests:

```bash
pytest python/tests && ctest --test-dir build --output-on-failure
```

## Repository layout

| Path | Contents |
|---|---|
| `config/scenarios/` | Scenario definitions. `G_single_clean` is the V0.3 evaluation scenario |
| `python/mstt/sim/` | World, targets, motion, scenario loading |
| `python/mstt/sensors/` | Radar model and coordinate geometry |
| `python/mstt/tracking/` | **Reference** Kalman filter — test equipment, not product ([ADR-009](docs/design-decisions.md)) |
| `python/mstt/analysis/` | RMSE and NIS metrics, `metrics.json` |
| `python/mstt/viz/` | Diagnostic plots |
| `include/`, `src/`, `apps/` | The C++17 tracking engine |
| `tests/` | C++ unit tests and the cross-language golden vectors |
| `docs/` | Conventions, requirements, design decisions, measured results |

## Documentation

| Document | What it is for |
|---|---|
| [`docs/conventions.md`](docs/conventions.md) | **Normative.** Frames, units, angles, time, identifiers, file schemas. If code and this document disagree, the code is wrong |
| [`docs/requirements.md`](docs/requirements.md) | Numbered requirements with verification methods and a traceability matrix |
| [`docs/design-decisions.md`](docs/design-decisions.md) | Twelve ADRs: the options considered, the choice, and the reasoning |
| [`docs/test-results.md`](docs/test-results.md) | Measured results only. An unmeasured value appears as a `Target` in the requirements, never as a result here |

## Testing

321 tests: 235 Python, 86 C++, all run in CI on Ubuntu for every push and pull request.

The cross-language contract is verified in both directions ([ADR-008](docs/design-decisions.md)):
committed golden vectors pin the Python reference, and the C++ engine is asserted
against the same vectors to 1e-12. The filter's vectors cover 73 sequential
predict/update cycles with varying intervals.
