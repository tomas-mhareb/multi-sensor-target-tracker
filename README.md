# Multi-Sensor Drone Detection & Tracking Platform

A civilian, defensive, educational platform that simulates, detects, tracks, and
visualizes drone-like moving objects using multiple sensor sources.

Python simulates the world and the sensors; a C++17 engine performs the tracking;
Python analyses and visualizes the results. The split is deliberate and mirrors how
software-in-the-loop environments are actually built — the software under test is one
program, the simulation environment is separate infrastructure. See
[ADR-006](docs/design-decisions.md).

> **Status: V0.10.** The simulator, radar model, and Kalman filter work end to end,
> track several targets at once with gated global nearest-neighbour association,
> confirm and delete tracks, and report track continuity and false-track count. A
> simulated camera's pixel columns are fused into the radar's tracks, cutting position
> error to **0.743 ± 0.012** of radar-only over 40 paired seeds (SYS-011, V0.9). New at
> V0.10: **real footage.** A per-frame detector finds drones against sky in recorded
> civilian video; on clips it was never tuned on it detects **91.5%** of labelled
> frames at **0.72** false alarms a frame, and its column jitter is **0.284 ± 0.016
> px** (SYS-015). Detection only: the footage has no radar to start a track. Every
> performance figure below was measured; nothing is projected.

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
| Track continuity and false-track count, from measurement provenance | 0.8 | Working (simulation only) |
| Pinhole camera reporting pixel columns; extended Kalman update | 0.9 | Working |
| Radar + camera fusion, scored per sensor | 0.9 | Working (SYS-011 met) |
| Loopback UDP transport, tracks identical to file replay | 0.9 | Working |
| Detection on recorded civilian video, scored in pixels on held-out clips | 0.10 | Working (detection only) |

## Measured results

The seven radar-only scenarios, `q = 0.5 m²/s³`, gate 0.999, lifecycle 3/5/4, 5 s
settling window, measured on DEV-1. V0.9 left them unchanged: `tracks.jsonl` and
`run.log` byte-identical on all seven before and after the camera was added. Method
and every intermediate number in [`docs/test-results.md`](docs/test-results.md).

| | `G_single_clean` | `H_manoeuvring` | `D_crossing` | `C_multi_target` | `B_single_noisy` | `E_missed_det.` | `F_false_alarms` |
|---|---|---|---|---|---|---|---|
| Targets | 1 | 1, manoeuvring | 2, crossing | **10** | 1 | 1 | 1 |
| Difficulty | clean | turns | zero separation | ten at once | 5% missed, light clutter | **40% missed** | **80% clutter** |
| Tracks initiated | 1 | 1 | 2 | 13 | 301 | 1 | **2395** |
| Tracks confirmed | 1 | 1 | 2 | 10 | 1 | 1 | 2 |
| Position RMSE | **1.81 m** | **2.14 m** | **1.69 m** | **2.19 m** | **1.68 m** | **2.01 m** | **1.57 m** |
| Velocity RMSE | 0.67 m/s | 1.71 m/s | 0.68 m/s | 0.72 m/s | 0.64 m/s | 0.75 m/s | 0.62 m/s |
| Improvement | 3.82× | 2.56× | 4.55× | 4.29× | 4.03× | 3.28× | 4.52× |
| Mean NIS | 1.87 | 2.00 | 1.96 | 1.93 | 1.79 | 1.92 | 1.95 |
| SYS-006 | Pass | Pass | Pass | Pass | Pass | Pass | Pass |
| Identity switches | 0 | 0 | **8** | 0 | 0 | 0 | 2 |
| Worst continuity | 0.997 | 0.997 | 0.990 | 0.995 | 0.997 | 0.994 | 0.992 |
| False tracks | 0 | 0 | 0 | 0 | 0 | 0 | **0** |

The last three columns are new at V0.6: before track management, a tracker that
initiated a track per unassociated measurement and deleted none could not process
clutter at all. The last three rows are new at V0.8 (SYS-012). Continuity tops out at
0.997 rather than 1 because a track's first two detections arrive before it is
confirmed, and that lag is charged to the tracker. `D_crossing`'s 8 switches are four
single-detection exchanges at the crossing; each target ends on the identity it
started with.

**The expected mean NIS is 1.9862, not 2.0.** A validation gate accepts a measurement
only when its NIS falls below a threshold, so every NIS a gated tracker records comes
from the truncated distribution — the large innovations were rejected by the very
mechanism being measured. At the textbook gate of 0.99 a perfect filter reports
1.9070; at the shipped 0.999 it reports 1.9862. SYS-006 was being judged against 2.0
until V0.6; the correction is derived and verified three ways in
[`docs/test-results.md`](docs/test-results.md).

### What the camera adds (SYS-011)

`G_single_clean` (radar only) against `I_radar_camera` (the same radar, drawing the
identical random stream, plus a camera), 40 paired seeds, mean ± standard error:

| | Radar only | Radar + camera | Ratio | Better on |
|---|---|---|---|---|
| Position RMSE | 1.795 ± 0.029 m | 1.328 ± 0.021 m | 0.743 ± 0.012 | 40 of 40 |
| Across the camera's line of sight | 0.955 ± 0.021 m | 0.367 ± 0.004 m | 0.392 ± 0.010 | 40 of 40 |
| Along the camera's line of sight | 1.516 ± 0.028 m | 1.276 ± 0.022 m | 0.845 ± 0.011 | 39 of 40 |

![Per-seed ratio of RMSE with the camera to RMSE without](docs/figures/v0.9-fusion-study.png)

A camera measures direction and no range, so its gain is concentrated across its own
line of sight. The expectation written before measuring -- a large gain across the
*radar's* line of sight -- was wrong, because the two lines of sight cross at 40 to 86
degrees here; the study reports both sensors' axes. The filter's claimed uncertainty
follows every change, 14% above the measured error in each direction: the same
underconfidence it has without the camera. Reproduce with
`python -m mstt.analysis.fusion_study --seeds 1-40`.

### Detection on recorded footage (SYS-015)

114 visible-light clips of the Svanström Drone Detection Dataset (CC0), split by
block before scoring: clips 001-057 to develop on, 058-114 held out. The clutter
limit was chosen on the development clips by a rule written first -- the loosest
setting at no more than one false alarm a frame -- frozen, and the held-out clips
scored once.

| `max_clutter` 2.5 | Development | Held out |
|---|---|---|
| Labelled frames with the drone detected | 58.0% | 91.5% |
| False alarms per frame | 0.59 | 0.72 |
| Column jitter (2nd differences) | 0.279 ± 0.022 px | 0.284 ± 0.016 px |

![Detection rate against false alarms per frame, development and held-out clips](docs/figures/v0.10-detector-curve.png)

The column jitter reproduces on unseen clips; the detection rate does not, and is not
claimed as one number. Per clip it is bimodal: a drone against sky is found, and one
against trees is blanked along with the clutter -- in a single frame a drone and a
twig look alike ([ADR-025](docs/design-decisions.md)). The jitter is measured from the
detector's own output, never from the hand-drawn boxes, and is frame-to-frame noise
only: a lower bound on the error against the drone's true centre. Reproduce with
`scripts/fetch_footage.sh`, then the commands in the
[runbook](docs/runbook.md).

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

Re-measured at V0.8 with SYS-012's own metrics, all seven scenarios at gate 0.99:
**identity switches 112 → 26**, redundant tracks 27 → 7, and the worst-held target's
continuity on `C_multi_target` **0.5458 → 0.9080** — under V0.6 one of its ten targets
kept a single identity for barely half of its detections.

Two things the original design got wrong and implementation caught: the uncertainty
term has to be charged **per pair**, not per track, because a converted radar
measurement's noise grows with its range (on `F_false_alarms` the spread in `ln|R|`
alone exceeds the whole gate); and the assignment solver's sentinel, derived from the
gate since V0.5, had to be rederived once cost and gating statistic became different
numbers.

### 80% clutter, no false track

`F_false_alarms` gives the radar a detection probability of 1.00 and four false alarms
per scan: 3060 measurements, of which **2459 correspond to no target at all**. The
tracker initiated 2395 tracks and confirmed 2. Checked against the evaluation key:

| track | span | measurements | of them real | SYS-012 |
|---|---|---|---|---|
| 7 | 0.0 – 60.0 s | 598 | **598** | primary |
| 2192 | 55.3 – 55.7 s | 4 | 3 | redundant |

One track held the target for the whole run with no clutter in it, taking 598 of the
601 real detections. **No confirmed track was false.**

### Why the gate is 0.999

Until V0.8 this run confirmed one false track, three clutter returns in a row, at the
gate of 0.9999. One false track on one scenario is not evidence of anything, so F was
re-simulated with forty seeds and tracked at four gates
([ADR-020](docs/design-decisions.md)):

| Gate | False tracks, 40 fields | Identity switches | Worst continuity, min |
|---|---|---|---|
| 0.99 | 6 | 52 | 0.4975 |
| **0.999** | **12** | **2** | **0.9900** |
| 0.9999 | 21 | 2 | 0.9917 |

Seed by seed, 0.999 had fewer false tracks than 0.9999 on 8 fields and more on none,
and never cost an identity: its only cost is a few detections rejected into tentative
tracks, 0.085 percentage points of coverage on average. 0.99 cuts false tracks further
but multiplies identity switches by 26 — that is the unpriced track-existence defect,
and it is the reason the gate stops here.

Improvement factors are **not comparable between scenarios** — the geometry differs,
so the unfiltered baselines do too.

### SYS-007 is met

One update cycle for ten simultaneous targets, timed around the tracker only, over
601 scans and six runs: **worst single scan 298.6 µs against a 10 ms budget — a 33×
margin.** Read as a floor: ten targets with one sensor and no clutter is the easiest
ten-target case there is.

### The crossing

`D_crossing`'s two targets pass at **exactly 0.00 m** separation. **Both tracks hold
their original target before and after.** Around the crossing the measurements cannot
tell the targets apart, and the tracker exchanges them four times, each for a single
detection, between 19.2 s and 20.6 s at separations of 1.4 to 11.3 m. Velocity is what
recovers it: the two predictions diverge after the crossing and the global solver
pairs correctly again.

That description is V0.8's. V0.5 measured the flicker by distance and reported a 0.4 s
window under 7.2 m — but distance cannot resolve a zero-separation crossing, which is
the case it was used on. SYS-012 reads it from which measurement each track actually
consumed ([ADR-019](docs/design-decisions.md)).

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

The tracker can also receive the same records over a loopback UDP socket, with
`--udp <port>`, from `python -m mstt.io.udp_sender`; the tracks are byte-identical to
file replay. See the [runbook](docs/runbook.md#over-udp-v09) and ADR-024.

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
| `python/mstt/analysis/` | RMSE, NIS, NEES, continuity and false-track metrics, `metrics.json` |
| `python/mstt/viz/` | Diagnostic plots |
| `include/`, `src/`, `apps/` | The C++17 tracking engine |
| `tests/` | C++ unit tests and the cross-language golden vectors |
| `docs/` | Conventions, requirements, design decisions, measured results |

## Documentation

| Document | What it is for |
|---|---|
| [`docs/conventions.md`](docs/conventions.md) | **Normative.** Frames, units, angles, time, identifiers, file schemas. If code and this document disagree, the code is wrong |
| [`docs/requirements.md`](docs/requirements.md) | Numbered requirements with verification methods and a traceability matrix |
| [`docs/design-decisions.md`](docs/design-decisions.md) | Twenty-five ADRs: the options considered, the choice, and the reasoning |
| [`docs/test-results.md`](docs/test-results.md) | Measured results only. An unmeasured value appears as a `Target` in the requirements, never as a result here |
| [`docs/v0.3-build-report.md`](docs/v0.3-build-report.md) | How the Kalman filter was built, step by step, with the commit guide |
| [`docs/v0.4-build-report.md`](docs/v0.4-build-report.md) | How the manoeuvring target and the tuning study were built, step by step |

## Testing

1318 tests: 1069 Python, 249 C++, passing on both macOS and Ubuntu (CI run
49225423498, commit `01284d5`). This is the one place the counts are kept; the
other documents point here rather than repeating a number that goes stale. On every pull
request CI also runs the C++ tests and all eight scenarios under AddressSanitizer,
UndefinedBehaviorSanitizer and LeakSanitizer, replays three of them over UDP and
compares the tracks byte for byte, runs clang-tidy with any finding fatal, and builds
and runs the Docker image ([ADR-021](docs/design-decisions.md)). The
sanitizers and clang-tidy were each shown a planted defect before their clean results
were believed. Timing figures in
this README were measured on DEV-1 (macOS, Intel i7-8559U) and only there — the CI
runner is shared and unpinned, so it is not a valid platform for timing claims.
Platform definitions are in [`docs/test-results.md`](docs/test-results.md).

> **CI runs again, and the first Linux build failed.** The billing block that had
> stopped every job since 2026-09-15 is cleared. The first run to reach a compiler
> rejected the test suite: GCC's `-Wdangling-reference` fired on three lines that
> Clang accepts, and `-Werror` made it fatal. Fixed in
> [#19](https://github.com/tomas-mhareb/multi-sensor-target-tracker/pull/19).
>
> **Ubuntu reproduces the macOS results exactly.** On that first green run, with V0.6's
> tracker and the gate of the time, all seven trackable scenarios agreed digit for digit on position RMSE, velocity RMSE, mean NIS and every track
> count — `G_single_clean` 1.8072 m and NIS 1.8723 on both, `F_false_alarms` 2371
> tracks initiated and 3 confirmed on both. That is the cross-platform half of SYS-003
> that had never been tested.

The cross-language contract is verified in both directions ([ADR-008](docs/design-decisions.md)):
committed golden vectors pin the Python reference, and the C++ engine is asserted
against the same vectors to 1e-12. The filter's vectors cover 73 sequential
predict/update cycles with varying intervals.
