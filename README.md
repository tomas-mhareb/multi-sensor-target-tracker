# Multi-Sensor Drone Detection & Tracking Platform

A civilian, defensive, educational platform that simulates, detects, tracks, and
visualizes drone-like moving objects using multiple sensor sources.

Python simulates the world and the sensors; a C++17 engine performs the tracking;
Python analyses and visualizes the results. The split is deliberate and mirrors how
software-in-the-loop environments are actually built — the software under test is one
program, the simulation environment is separate infrastructure. See
[ADR-006](docs/design-decisions.md).

> **Status: V0.7.** The simulator, radar model, and a linear Kalman filter work end to
> end, tuned against a manoeuvring target, track several targets at once with gated
> global nearest-neighbour association, confirm and delete tracks, and — new at V0.7 —
> no longer hand a target to a new identity when a fresh track outbids a mature one.
> The camera and sensor fusion are not implemented. Every performance figure below was
> measured; nothing is projected.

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
| Track confirmation, deletion, and structured logging | 0.6 | Working |
| Scoring a cluttered run: clutter-aware baseline, gate-aware NIS | 0.6 | Working |
| Association cost priced by each pair's own uncertainty, `nis + ln\|S\|` | 0.7 | Working |
| Track continuity and false-track count | 0.8 | Not started |
| Bearing-only camera, EKF, sensor fusion | 0.9 | Not started |

## Measured results

All seven trackable scenarios, `q = 0.5 m²/s³`, gate 0.9999, lifecycle 3/5/4, 5 s
settling window, measured on DEV-1. Method and every intermediate number in
[`docs/test-results.md`](docs/test-results.md).

| | `G_single_clean` | `H_manoeuvring` | `D_crossing` | `C_multi_target` | `B_single_noisy` | `E_missed_det.` | `F_false_alarms` |
|---|---|---|---|---|---|---|---|
| Targets | 1 | 1, manoeuvring | 2, crossing | **10** | 1 | 1 | 1 |
| Difficulty | clean | turns | zero separation | ten at once | 5% missed, light clutter | **40% missed** | **80% clutter** |
| Tracks initiated | 1 | 1 | 2 | 10 | 300 | 1 | **2371** |
| Tracks confirmed | 1 | 1 | 2 | 10 | 1 | 1 | 3 |
| Position RMSE | **1.81 m** | **2.14 m** | **1.69 m** | **2.18 m** | **1.68 m** | **2.01 m** | **1.57 m** |
| Velocity RMSE | 0.67 m/s | 1.71 m/s | 0.68 m/s | 0.72 m/s | 0.64 m/s | 0.75 m/s | 0.62 m/s |
| Improvement | 3.82× | 2.56× | 4.55× | 4.30× | 4.03× | 3.28× | 4.52× |
| Mean NIS | 1.87 | 2.00 | 1.96 | 1.94 | 1.79 | 1.92 | 1.97 |
| SYS-006 | Pass | Pass | Pass | Pass | Pass | Pass | Pass |

The last three columns are new at V0.6: before track management, a tracker that
initiated a track per unassociated measurement and deleted none could not process
clutter at all. **V0.7 reproduces every number in this table to the last digit** — on
both macOS and Ubuntu — because its change only acts when a gate rejects a target's own
detection, and at 0.9999 that almost never happens. What it changes is below.

**The expected mean NIS is 1.9982, not 2.0.** A validation gate accepts a measurement
only when its NIS falls below a threshold, so every NIS a gated tracker records comes
from the truncated distribution — the large innovations were rejected by the very
mechanism being measured. At the textbook gate of 0.99 a perfect filter reports
1.9070. SYS-006 was being judged against 2.0 until V0.6; the correction is derived and
verified three ways in [`docs/test-results.md`](docs/test-results.md).

### The target that changed identity

V0.6 found that tightening the gate made tracking *worse* ([ADR-017](docs/design-decisions.md)).
A detection rejected by a mature track started a new one, and the new track — still
carrying a 20 m/s velocity prior — had an uncertainty so wide that any measurement
looked close to it. Association minimised that normalised distance, so the newcomer
won the mature track's own detections until the mature track was deleted.

V0.7 adds the missing term: each pairing pays `ln|S|`, the log-area of its own
uncertainty ellipse ([ADR-018](docs/design-decisions.md)). `F_false_alarms` at gate 0.99,
same detections, before and after:

| | Who held the target over the 60 s run |
|---|---|
| **V0.6** | track 7 for 0.2–19.0 s → track **763** for 19.2–55.3 s → track **2264** to the end |
| **V0.7** | **track 7, for all 60 s** |

Confirmed tracks over the run at gate 0.99, against the true target count: `C_multi_target`
24 → **14** (10 targets), `D_crossing` 6 → **3** (2), `E_missed_detections` 4 → **1** (1),
`F_false_alarms` 6 → **3** (1). Across forty synthetic clutter fields, handovers fell from
13 to 1 — and the one left is a different, named defect, not this one.

Two things the original design got wrong and implementation caught: the uncertainty
term has to be charged **per pair**, not per track, because a converted radar
measurement's noise grows with its range (on `F_false_alarms` the spread in `ln|R|`
alone exceeds the whole gate); and the assignment solver's sentinel, derived from the
gate since V0.5, had to be rederived once cost and gating statistic became different
numbers.

### 80% clutter, one track

`F_false_alarms` gives the radar a detection probability of 1.00 and four false alarms
per scan: 3060 measurements, of which **2459 correspond to no target at all**. The
tracker initiated 2371 tracks and confirmed 3. Checked against the evaluation key:

| track | span | measurements | of them real |
|---|---|---|---|
| 7 | 0.0 – 60.0 s | 598 | **598** |
| 1275 | 32.3 – 33.1 s | 3 | 0 |
| 2170 | 55.3 – 56.1 s | 4 | 3 |

One track held the target for the whole run with no clutter in it, taking 598 of the
601 real detections. One false track confirmed out of 2371 initiated.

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
| `config/scenarios/` | Eight scenarios. `G_single_clean` evaluates V0.3, `H_manoeuvring` tunes V0.4, `C_multi_target` and `D_crossing` exercise V0.5 association, `F_false_alarms` and `E_missed_detections` exercise V0.6 track management |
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

877 tests: 672 Python, 205 C++, passing on both macOS and Ubuntu. Timing figures in
this README were measured on DEV-1 (macOS, Intel i7-8559U) and only there — the CI
runner is shared and unpinned, so it is not a valid platform for timing claims.
Platform definitions are in [`docs/test-results.md`](docs/test-results.md).

> **CI runs again, and the first Linux build failed.** The billing block that had
> stopped every job since 2026-09-15 is cleared. The first run to reach a compiler
> rejected the test suite: GCC's `-Wdangling-reference` fired on three lines that
> Clang accepts, and `-Werror` made it fatal. Fixed in
> [#19](https://github.com/tomas-mhareb/multi-sensor-target-tracker/pull/19).
>
> **Ubuntu now reproduces the macOS results exactly.** All seven trackable scenarios
> agree digit for digit on position RMSE, velocity RMSE, mean NIS and every track
> count — `G_single_clean` 1.8072 m and NIS 1.8723 on both, `F_false_alarms` 2371
> tracks initiated and 3 confirmed on both. That is the cross-platform half of SYS-003
> that had never been tested.

The cross-language contract is verified in both directions ([ADR-008](docs/design-decisions.md)):
committed golden vectors pin the Python reference, and the C++ engine is asserted
against the same vectors to 1e-12. The filter's vectors cover 73 sequential
predict/update cycles with varying intervals.
