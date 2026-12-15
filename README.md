# Multi-Sensor Drone Detection & Tracking Platform

[![CI](https://github.com/tomas-mhareb/multi-sensor-target-tracker/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/tomas-mhareb/multi-sensor-target-tracker/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)
![Python 3.11+](https://img.shields.io/badge/python-3.11%2B-3776AB.svg)
![Platforms](https://img.shields.io/badge/platforms-Ubuntu%20%7C%20macOS-lightgrey.svg)

## Overview

A civilian, educational platform that tracks moving objects -- simulated drones --
from noisy sensor measurements. Python simulates the world, a radar and a camera; a
**C++17 tracking engine** turns their detections into tracks with a Kalman filter,
data association and track management; Python scores every result against the ground
truth, which the tracker never sees.

![Ten targets tracked at once: ground truth, radar detections, tracks with IDs, velocity arrows and 95% covariance ellipses](docs/figures/v1.0-dashboard.gif)

*Ten targets, one radar, 60 seconds at 5× speed. Grey: raw radar detections. Blue:
the tracks, each with its ID, velocity and 95% uncertainty ellipse. Right: a zoom
that follows one target, ellipses to scale.*

**Measured, not projected** -- over 8 scenarios × 20 random seeds:

- The tracker is **2.8× to 5.4× more accurate than the measurements it is given**, on
  average by scenario, and more accurate in all 160 runs.
- **No target was missed** in 360 target-runs, including scenarios with 40% of
  detections missing and with 80% of detections false.
- Adding a camera, which measures direction but not range, cuts position error to
  **0.743 ± 0.012** of radar-only (40 paired seeds).
- Ten targets take **15.9 µs** per update cycle on a 2018 laptop CPU: **0.218%** of
  one core to keep up in real time. The requirement is 10 ms.

How each figure was produced, and how to reproduce it, is in
[`docs/test-results.md`](docs/test-results.md).

## Quick start

Needs Python 3.11+ (macOS's built-in `python3` is 3.9; `python3 --version` to check),
CMake 3.20+ and a C++17 compiler. The C++ dependencies are fetched at pinned versions.

```bash
python3 -m venv .venv && . .venv/bin/activate && pip install --upgrade pip && pip install -e "./python[dev,video]"
```

```bash
scripts/demo.sh
```

That builds the C++ tracker, then simulates, tracks, scores and draws three
scenarios; the dashboards land in `data/runs/<scenario>/`. About 2¼ minutes the first
time, of which the one-off C++ build is about a minute; 80 seconds after that, or 7
with `--quick`, which skips the animation. To build the unit tests too and run
everything:

```bash
cmake --build build -j && ctest --test-dir build --output-on-failure && pytest python/tests
```

Everything else -- one scenario at a time, other plots,
UDP transport, the benchmark -- is in the [runbook](docs/runbook.md).

## Scope

Detection, tracking and estimation only. It does not implement weapon control, fire
control, guidance, interception or engagement, and it will not. Every measurement
comes from simulation or from recorded civilian footage (CON-001, CON-004).

## Why I built this

I'm a computer science student with a mathematics and robotics background, preparing
for entry-level jobs in software engineering, systems engineering, robotics,
simulation, integration and test, and sensor software. I wanted one project that shows
practical ability across all of that: C++ and Python on Linux, Kalman filtering, data
association, sensor fusion, testing and CI. I also wanted it to look like a real
engineering project rather than a school assignment, with requirements, design
decisions, tests and measured results.

Most of all, I wanted to actually understand it, not just copy library code: well
enough to explain and defend every part of it in a technical interview.

## Architecture

```mermaid
flowchart LR
    SCN["scenario YAML"] --> SIM["simulator<br/>targets, radar, camera<br/>(Python)"]
    SIM -- "measurements.jsonl<br/>file or UDP" --> TRK["tracker<br/>(C++17)"]
    SIM -- "ground truth<br/>(tracker never sees it)" --> EVAL["evaluator, benchmark,<br/>dashboard (Python)"]
    TRK -- "tracks.jsonl, run.log,<br/>timing.json" --> EVAL
```

The C++ engine is the product; Python is the test environment and the test
equipment ([ADR-006](docs/design-decisions.md)). They share no code, only a frozen,
documented file schema ([`conventions.md`](docs/conventions.md)), so a real sensor
could replace the simulator without the tracker changing. A Python reference filter
implements the same mathematics, and the two must agree to 1e-12 on shared test
vectors, in both directions ([ADR-008](docs/design-decisions.md)).

More diagrams -- the C++ libraries, and one scan through the tracker -- are in
[`docs/architecture.md`](docs/architecture.md).

## Features

| Capability | Since |
|---|---|
| Scenarios from YAML: constant-velocity and scheduled coordinated-turn targets, 10+ at once | 0.1, 0.4 |
| Radar model: range and bearing noise, detection probability, false alarms | 0.2 |
| Linear Kalman filter on converted radar measurements, Joseph-form update | 0.3 |
| Validation gating and global nearest-neighbour association | 0.5 |
| Track initiation, confirmation and deletion, with a structured log of why | 0.6 |
| Association cost priced by each pair's own uncertainty, NIS + ln\|S\| | 0.7 |
| Track continuity, identity switches and false tracks, from measurement provenance | 0.8 |
| Pinhole camera; extended Kalman update on its pixel column; radar + camera fusion | 0.9 |
| UDP transport, tracks byte-identical to file replay | 0.9 |
| Drone detection in recorded civilian video, scored on held-out clips | 0.10 |
| Time to confirm, missed targets, association share, cycle time and CPU use | 1.0 |
| One-command benchmark: 8 scenarios × N seeds, mean ± standard error | 1.0 |
| Animated dashboard: truth, detections, tracks, velocity, covariance | 1.0 |

## Technology stack

| | |
|---|---|
| Tracking engine | C++17, CMake, Eigen 3.4.0, nlohmann/json 3.11.3, GoogleTest 1.18.0 (all pinned) |
| Simulation and analysis | Python 3.11+, NumPy, PyYAML, matplotlib; OpenCV for the video detector |
| Quality | GitHub Actions on Ubuntu; AddressSanitizer, UndefinedBehaviorSanitizer, LeakSanitizer; clang-tidy; ruff; Docker |

## System requirements

| ID | The system shall... | Status |
|---|---|---|
| SYS-002 | simulate at least 10 simultaneous targets | Met |
| SYS-005 | estimate position and velocity with a covariance | Met |
| SYS-006 | pass a NIS consistency check | Met |
| SYS-007 | update 10 targets within 10 ms | Met: worst cycle seen 522 µs, a 19× margin |
| SYS-008 | confirm and delete tracks by configurable M/N/K rules | Met |
| SYS-011 | fuse two sensor types with different measurement models | Met |
| SYS-014 | be consistent with its covariance in every flight phase | **Open**: overconfident in turns |

Sixteen system requirements and four constraints in all, each traced to its tests:
[`requirements.md`](docs/requirements.md), [`test-plan.md`](docs/test-plan.md).

## Tracking algorithm

The state is position and velocity, **x** = [x, y, vₓ, v_y], with a constant-velocity
motion model and continuous-time white-acceleration process noise. Each radar scan:

1. **Predict** every track to the scan's time.
2. **Gate**: a detection may update a track only if its normalized innovation squared,
   NIS = **y**ᵀ**S**⁻¹**y**, is under the χ²₂ 0.999 bound (13.8). **y** is the
   difference between the measurement and the prediction; **S** is its predicted
   covariance.
3. **Assign** detections to tracks with one global optimum (the Hungarian algorithm),
   at a cost of NIS + ln|**S**| per pair. The ln|**S**| term stops a new, uncertain
   track from looking close to everything ([ADR-018](docs/design-decisions.md)).
4. **Update** each assigned track with a Kalman update. The radar's range and bearing
   are converted to x and y, with their covariance carried through the conversion.
5. **Manage tracks**: an unassigned detection starts a tentative track; a track is
   confirmed after 3 detections in 5 scans and deleted after 4 consecutive misses.

## Sensor simulation

| Sensor | Measures | Noise (default) | Also |
|---|---|---|---|
| Radar | range, bearing | 2 m, 1.0° | Detection probability, Poisson false alarms over its coverage |
| Camera | pixel column only | 1.5 px at f = 800 px | Field of view; no range at all |

Nine scenarios exercise different failure modes: one target in clean conditions (G),
turning (H), two targets crossing at zero separation (D), ten at once (C), light
clutter (B), 40% missed detections (E), 80% false detections (F), radar with a camera
(I), and a sensorless check of the motion model (A). Output is byte-identical for a
given scenario and seed (SYS-003).

## Sensor fusion

The camera reports where in the image a target appears, which fixes a direction from
the camera and nothing else. The tracker models that column in pixels with an
extended Kalman update ([ADR-022](docs/design-decisions.md)), and only the radar may
start, confirm or delete a track ([ADR-023](docs/design-decisions.md)). The gain is
where geometry says it should be -- across the camera's line of sight:

| 40 paired seeds | Radar only | Radar + camera | Ratio |
|---|---|---|---|
| Position RMSE | 1.795 ± 0.029 m | 1.328 ± 0.021 m | **0.743 ± 0.012** |
| Across the camera's line of sight | 0.955 ± 0.021 m | 0.367 ± 0.004 m | 0.392 ± 0.010 |
| Along it | 1.516 ± 0.028 m | 1.276 ± 0.022 m | 0.845 ± 0.011 |

![Radar and camera fused: the track's ellipse lies along the camera's line of sight](docs/figures/v1.0-dashboard-fusion.png)

## Example scenario

`C_multi_target`, ten targets and one radar at the default seed, from `scripts/demo.sh`:

```
measurements  : position RMSE 9.3891 m
after 5 s     : position RMSE 2.1906 m, velocity RMSE 0.7230 m/s
improvement   : 4.29x over a single measurement
continuity    : 0.9948 worst (target 7) -- share of a target's detections held by one identity
false tracks  : 0 of 10 confirmed
SYS-006       : PASS
```

## Results

Every scenario at seeds 1-20 (`python -m mstt.analysis.benchmark --seeds 1-20`),
mean ± standard error, position RMSE after a 5 s settling period:

| Scenario | Targets | Measurement RMSE | Position RMSE | Improvement | Velocity RMSE | SYS-006 passed | Runs with a second track | Least scored |
|---|---|---|---|---|---|---|---|---|
| G_single_clean | 1 | 7.01 ± 0.05 m | 1.77 ± 0.04 m | 4.00 ± 0.07× | 0.68 ± 0.01 m/s | 20 / 20 | 0 / 20 | 100% |
| H_manoeuvring | 1 | 5.36 ± 0.03 m | 1.94 ± 0.05 m | 2.80 ± 0.08× | 1.98 ± 0.18 m/s | 20 / 20 | 4 / 20 | 21% |
| D_crossing | 2 | 7.63 ± 0.04 m | 1.92 ± 0.04 m | 3.99 ± 0.07× | 0.70 ± 0.01 m/s | 20 / 20 | 1 / 20 | 100% |
| C_multi_target | 10 | 9.44 ± 0.02 m | 2.23 ± 0.03 m | 4.25 ± 0.05× | 0.75 ± 0.02 m/s | 20 / 20 | 1 / 20 | 100% |
| B_single_noisy | 1 | 7.02 ± 0.05 m | 1.74 ± 0.04 m | 4.06 ± 0.08× | 0.68 ± 0.01 m/s | 20 / 20 | 0 / 20 | 97% |
| E_missed_detections | 1 | 7.02 ± 0.04 m | 2.19 ± 0.06 m | 3.25 ± 0.09× | 0.73 ± 0.01 m/s | 20 / 20 | 0 / 20 | 99% |
| F_false_alarms | 1 | 7.02 ± 0.04 m | 1.73 ± 0.03 m | 4.08 ± 0.07× | 0.69 ± 0.01 m/s | 20 / 20 | 0 / 20 | 100% |
| I_radar_camera | 1 | 7.01 ± 0.05 m | 1.30 ± 0.03 m | 5.44 ± 0.14× | 0.59 ± 0.01 m/s | 20 / 20 | 0 / 20 | 100% |

"Runs with a second track" counts runs in which a target was briefly held by two
tracks or lost and re-acquired; accuracy then covers the track scored, and "Least
scored" is the smallest share of a run that track covered.

![Measurement RMSE over tracker RMSE, one dot per run, all eight scenarios](docs/figures/v1.0-benchmark.png)

**What the measurements found** -- each in full in
[`test-results.md`](docs/test-results.md) and the ADRs:

- **A passing NIS test does not mean an honest filter.** In turns the filter's
  innovations pass (NIS 2.09, expected 2.0) while its estimate is 2.3× more wrong
  than its covariance claims (NEES 9.19, expected 4.0). No single process-noise
  setting fixes both straight and turning flight; the fix is a multiple-model filter.
  SYS-014 is open on this evidence.
- **Tightening the gate made tracking worse**, until association paid for each pair's
  own uncertainty. With ln|**S**| added, the worst-held target in `C_multi_target`
  went from keeping one identity for 55% of its detections to 91%
  ([ADR-017](docs/design-decisions.md), [ADR-018](docs/design-decisions.md)).
- **One seed hides things.** Twenty showed 4 short-lived false tracks in 20 runs at 80%
  clutter (each three false alarms in a row, deleted within 0.4 s) and 3 track
  breaks in 20 runs of the turning target. The default seeds showed none.
- **The expected mean NIS of a gated tracker is 1.986, not 2.0**: the gate removes
  the large innovations it is measuring.
- **Two targets crossing at zero separation** each keep their identity, exchanging
  four single detections around the crossing.
- **On recorded civilian video**, a per-frame detector found the drone in 91.5% of
  labelled frames of clips it was never tuned on, at 0.72 false alarms a frame, with
  0.284 ± 0.016 px of column jitter (SYS-015). Per clip it is bimodal: a drone against
  sky is found, one against trees often is not, so no single detection rate is
  claimed ([ADR-025](docs/design-decisions.md)).

## Performance

Measured on DEV-1 (macOS, Intel i7-8559U, `-O2`), over 20 seeds per scenario. CI
machines are shared, so no timing is quoted from them.

| | Cycle time, mean | p95 | Worst, any of 20 runs | Share of one core |
|---|---|---|---|---|
| `C_multi_target`, 10 targets | 15.9 µs | 20.3 µs | 149 µs | 0.218% |
| `F_false_alarms`, 80% clutter | 30.5 µs | 50.9 µs | 159 µs | 0.179% |

Worst cycles are outliers set by whatever else the machine is doing: one demo run of
`C_multi_target` saw 426 µs, and the largest in the whole benchmark was 522 µs. Even
that is 19× under SYS-007's 10 ms budget. The engine is single-threaded and has no
need of more yet.

## Demo

Run [`scripts/demo.sh`](scripts/demo.sh) for the whole pipeline: about 80 seconds once
the tracker is built.
[`docs/demo.md`](docs/demo.md) is the script and shot list for the narrated
walkthrough.

![80% of detections false: tentative tracks start across the clutter, one target is confirmed](docs/figures/v1.0-dashboard-clutter.png)

## Testing

1375 tests: 1126 Python, 249 C++, passing on both macOS and Ubuntu (CI run
49228755981, commit `e26d577`). This is the one place the counts are kept; the other
documents point here rather than repeating a number that goes stale.

On every pull request, CI builds with warnings as errors and runs every test and all
eight scenarios end to end; replays three of them over UDP and checks the tracks are
byte-identical; runs the C++ tests and scenarios again under AddressSanitizer,
UndefinedBehaviorSanitizer and LeakSanitizer; runs clang-tidy with any finding fatal;
and builds and runs the Docker image ([ADR-021](docs/design-decisions.md)). Each of
those tools was shown a planted defect before its clean result was believed, and so is
each new test: a test that cannot fail is rewritten. When Linux CI first ran, at V0.6,
Ubuntu reproduced every macOS result digit for digit.

## Repository structure

| Path | Contents |
|---|---|
| `include/`, `src/`, `apps/` | The C++17 tracking engine and the `tracker` command |
| `tests/` | C++ unit tests and the cross-language golden vectors |
| `python/mstt/sim/`, `sensors/` | World, targets, motion; radar and camera models |
| `python/mstt/tracking/` | The Python **reference** filter: test equipment, not product ([ADR-009](docs/design-decisions.md)) |
| `python/mstt/analysis/` | Metrics, the fusion study, the benchmark |
| `python/mstt/viz/`, `cv/` | Plots and the dashboard; the video detector |
| `config/scenarios/` | The nine scenarios |
| `scripts/` | End-to-end check, demo, UDP replay, golden-vector generators |
| `docs/` | Everything below |

| Document | What it is for |
|---|---|
| [`architecture.md`](docs/architecture.md) | How the system is divided, with diagrams |
| [`requirements.md`](docs/requirements.md) | Numbered requirements and their status |
| [`test-plan.md`](docs/test-plan.md) | Every requirement traced to its tests; the plan is itself tested |
| [`test-results.md`](docs/test-results.md) | Measured results only, each with the command that produced it |
| [`design-decisions.md`](docs/design-decisions.md) | Twenty-five ADRs: options, choice, reasoning |
| [`conventions.md`](docs/conventions.md) | **Normative**: frames, units, time, file schemas |
| [`runbook.md`](docs/runbook.md) | Every command: build, run, test, reproduce, release |
| [`demo.md`](docs/demo.md) | The demo and the walkthrough script |

## Future improvements

In the order they would matter, and deliberately after V1.0:

1. **An interacting-multiple-model filter**, so the tracker is consistent in turns as
   well as straight flight. SYS-014 records exactly how far off it is today.
2. **Pricing track existence** in association, the defect behind the remaining
   identity switches at loose gates ([ADR-020](docs/design-decisions.md)).
3. **Out-of-order and delayed measurements**, which a real network delivers.
4. **3D tracking**, and **ROS 2** as a transport, behind the existing file schema.
5. **Image-plane tracking** on the recorded footage, which has no radar to start tracks.

## What I learned

- **Being tested and being right are different things.** The filter passed its NIS
  test while being 2.3× overconfident in turns; only a second, independent check
  (NEES, split by flight phase) showed it.
- **Measure over many seeds before believing one.** Single runs hid false tracks,
  track breaks and a crash in the scorer, all found by running twenty seeds.
- **A test that cannot fail proves nothing.** Planting a bug before trusting a test
  found several that could not fail.
- **Write the interface first.** Because the file schema between Python and C++ was
  frozen, UDP transport was added without touching the tracker, and the video
  detector writes measurements the tracker could read unchanged.
- **Mathematics catches what intuition misses**: the gated NIS expectation of 1.986,
  and why a 2σ ellipse in two dimensions holds only 86.5%.

## How this was built

I wrote the specification this project follows: what the system must do, the roadmap
from one simulated target to V1.0, the scope limits, and the rule that no result may
be invented. Anything not measured is labelled a target, not a result. I directed the
work one version at a time and merged every release.

The code and documents were written with Claude, an AI assistant made by Anthropic,
working as the senior engineer and mentor my specification asked for. It is credited
as co-author on its commits. Every number in this repository comes from running the
software, and the [runbook](docs/runbook.md) has the command that reproduces it.

## License

[MIT](LICENSE).
