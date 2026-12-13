# Multi-Sensor Drone Detection & Tracking Platform

A civilian, defensive, educational platform that simulates, detects, tracks, and
visualizes drone-like moving objects using multiple sensor sources.

Python simulates the world and the sensors; a C++17 engine performs the tracking;
Python analyses and visualizes the results. The split is deliberate and mirrors how
software-in-the-loop environments are actually built — the software under test is one
program, the simulation environment is separate infrastructure. See
[ADR-006](docs/design-decisions.md).

> **Status: V0.5.** The simulator, radar model, and a linear Kalman filter work end to
> end, tuned against a manoeuvring target, and now tracks several targets at once
> with gated global nearest-neighbour association. Track management, the camera and
> sensor fusion are not implemented. Every performance figure below was measured; nothing is projected.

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
| Validation gating and global nearest-neighbour association | 0.5 | Working |
| Multi-target tracking, 10 targets at 298 us per scan | 0.5 | Working |
| Track confirmation, deletion, and structured logging | 0.6 | Not started |
| Bearing-only camera, EKF, sensor fusion | 0.9 | Not started |

## Measured results

Four scenarios, `q = 0.5 m²/s³`, gate 0.9999, 5 s settling window, measured on
DEV-1. Method and every intermediate number in
[`docs/test-results.md`](docs/test-results.md).

| | `G_single_clean` | `H_manoeuvring` | `D_crossing` | `C_multi_target` |
|---|---|---|---|---|
| Targets | 1 | 1, manoeuvring | 2, crossing | **10** |
| Tracks held | 1 | 1 | 2 | 10 |
| Spurious tracks | 0 | 0 | 0 | 0 |
| Position RMSE | **1.81 m** | **2.14 m** | **1.69 m** | **2.18 m** |
| Velocity RMSE | 0.67 m/s | 1.71 m/s | 0.68 m/s | 0.72 m/s |
| Improvement | 3.82× | 2.56× | 4.55× | 4.30× |
| Mean NIS (expect 2.0) | 1.87 | 2.00 | 1.97 | 1.94 |
| SYS-006 | Pass | Pass | Pass | Pass |

Improvement factors are **not comparable between scenarios** — the geometry differs,
so the unfiltered baselines do too.

### SYS-007 is met

One update cycle for ten simultaneous targets, timed around the tracker only, over
601 scans and six runs: **worst single scan 298.6 µs against a 10 ms budget — a 33×
margin.** Read as a floor: ten targets with one sensor and no clutter is the easiest
ten-target case there is.

### The crossing

`D_crossing`'s two targets pass at **exactly 0.00 m** separation. **Both tracks hold
their original target before and after.** Identity flickers only inside the 0.4 s
window where the targets are closer together than the sensor's own 7.2 m cross-range
error — the information needed to tell them apart is not in the measurements there.
Velocity is what recovers it: the two predictions diverge after the crossing and the
global solver pairs correctly again.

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
| `config/scenarios/` | Eight scenarios. `G_single_clean` evaluates V0.3, `H_manoeuvring` tunes V0.4, `C_multi_target` and `D_crossing` exercise V0.5 association |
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

656 tests: 525 Python, 131 C++. Every figure in this README was measured on DEV-1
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
