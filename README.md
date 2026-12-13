# Multi-Sensor Drone Detection & Tracking Platform

A civilian, defensive, educational platform that simulates, detects, tracks, and
visualizes drone-like moving objects using multiple sensor sources.

Python simulates the world and the sensors; a C++17 engine performs the tracking;
Python analyses and visualizes the results. The split is deliberate and mirrors how
software-in-the-loop environments are actually built — the software under test is one
program, the simulation environment is separate infrastructure. See
[ADR-006](docs/design-decisions.md).

> **Status: V0.4.** The simulator, radar model, and a linear Kalman filter work end to
> end, and the filter is now tuned and scored against a manoeuvring target. Data
> association, multi-target tracking, the camera, and sensor fusion are not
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
| Coordinated-turn manoeuvres, scheduled per target | 0.4 | Working |
| NEES estimation-consistency scoring, split by flight phase | 0.4 | Working |
| Data association and gating | 0.5 | Not started |
| Multi-target tracking and track management | 0.6 | Not started |
| Bearing-only camera, EKF, sensor fusion | 0.9 | Not started |

## Measured results

Two scenarios, identical but for the manoeuvre: one 10 Hz radar, 2 m range noise, 1°
bearing noise, no clutter, 570 detections over 60 s, `q = 0.5 m²/s³`. `H_manoeuvring`
adds two opposing 90° turns at 10 °/s. Measured on DEV-1; full detail and method in
[`docs/test-results.md`](docs/test-results.md).

| | `G_single_clean` | `H_manoeuvring` |
|---|---|---|
| Unfiltered measurement position RMSE | 6.90 m | 5.49 m |
| Filter position RMSE (after 5 s settling) | **1.81 m** | **2.14 m** |
| Filter velocity RMSE (after 5 s settling) | **0.67 m/s** | **1.71 m/s** |
| Improvement over a single measurement | 3.82× | 2.56× |
| NIS mean (expected 2.0) | 1.87 (−1.53 s.e.) | **2.00 (+0.03 s.e.)** |
| NIS inside the 95% interval (SYS-006 needs ≥ 90%) | 94.55% | 94.90% |

The improvement factors are **not comparable between the two** — H's target flies
closer to the radar, so its raw measurements are intrinsically better.

The Python reference filter and the C++ engine agree, over the same 570 measurements,
to within half the resolution `tracks.jsonl` is written at — that is, exactly.

### The V0.4 finding: SYS-006 passes and the covariance is still wrong

NIS checks whether each one-step prediction was as wrong as the filter expected. NEES
checks whether the **estimate** is as wrong as the covariance claims. On
`H_manoeuvring`, split by flight phase:

| Phase | NIS (expected 2.0) | NEES (expected 4.0) |
|---|---|---|
| Straight, 42 s | 1.88 | 3.09 (−6.0 s.e.) underconfident |
| **Turning, 18 s** | **2.09 — passes** | **9.19 (+24.1 s.e.) overconfident by 2.3×** |

No single process noise fixes it: the straight legs reach NEES = 4 at `q = 0.280` and
the turns at `q = 1.170`, a factor of **4.18** apart. That is a measured demonstration
that a single-model constant-velocity filter cannot be consistent on a target that
both cruises and manoeuvres — the evidence for an interacting-multiple-model filter,
recorded as a measurement rather than an opinion. SYS-014 is open and failing;
see [ADR-014](docs/design-decisions.md).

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

Three plotting tools, for three stages — `plot_truth` for the targets alone,
`plot_run` to see what the sensors reported, `plot_tracks` for the filter's output.
Only the last needs a tracked run. See the
[runbook](docs/runbook.md#choosing-a-plot).

Tests:

```bash
pytest python/tests && ctest --test-dir build --output-on-failure
```

## Repository layout

| Path | Contents |
|---|---|
| `config/scenarios/` | Scenario definitions. `G_single_clean` is the V0.3 evaluation scenario, `H_manoeuvring` the V0.4 tuning scenario |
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
| [`docs/design-decisions.md`](docs/design-decisions.md) | Fourteen ADRs: the options considered, the choice, and the reasoning |
| [`docs/test-results.md`](docs/test-results.md) | Measured results only. An unmeasured value appears as a `Target` in the requirements, never as a result here |
| [`docs/v0.3-build-report.md`](docs/v0.3-build-report.md) | How the Kalman filter was built, step by step, with the commit guide |
| [`docs/v0.4-build-report.md`](docs/v0.4-build-report.md) | How the manoeuvring target and the tuning study were built, step by step |

## Testing

400 tests: 314 Python, 86 C++. Every figure in this README was measured on DEV-1
(macOS, Intel i7-8559U); platform definitions are in
[`docs/test-results.md`](docs/test-results.md).

> **CI is not currently running.** No GitHub Actions job has run since 2026-09-15.
> The workflow itself is fine — it loads and both jobs are created — but GitHub
> refuses to assign a runner, reporting:
>
> > The job was not started because your account is locked due to a billing issue.
>
> That is an account-level block and no change to this repository can clear it. Until
> it is resolved **the Ubuntu results are unverified**, and only the DEV-1 figures
> stand.

The cross-language contract is verified in both directions ([ADR-008](docs/design-decisions.md)):
committed golden vectors pin the Python reference, and the C++ engine is asserted
against the same vectors to 1e-12. The filter's vectors cover 73 sequential
predict/update cycles with varying intervals.
