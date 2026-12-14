# Test Results

Measured results only. Every number in this document was produced by running the
software and is reproducible from the commit and platform recorded beside it.

Values that have not been measured do not appear here. They appear in
[`requirements.md`](requirements.md) marked `Target`, and are listed in the
"Not yet measured" section of each release below.

---

## Reference platforms

| | **DEV-1** (development) | **CI-1** (continuous integration) |
|---|---|---|
| OS | macOS 15.7.9 | Ubuntu (GitHub `ubuntu-latest`) |
| Architecture | x86_64 | x86_64 |
| CPU | Intel Core i7-8559U @ 2.70 GHz | GitHub-hosted runner, not pinned |
| Cores | 4 physical / 8 logical | 4 (as provisioned) |
| Memory | 16 GB | 16 GB (as provisioned) |
| Python | 3.13 (Homebrew) | 3.13 (`actions/setup-python@v7`) |
| Compiler | Homebrew clang 21.1.1 | not yet used |
| CMake | 4.4.3 | not yet used |

CI-1 is a shared, unpinned runner and its performance varies between runs. It is
suitable for verifying correctness and platform portability; it is **not** a valid
platform for timing claims. Performance requirements are measured on DEV-1 only,
and any figure quoted without a platform label should be treated as unverified.

---

## V1.0 — 2026-12-14

**Branch:** `feature/v1.0-metrics` (#40, #41)
**Platform:** DEV-1 for every measurement and timing; CI run 49228755981 for the tests
**What is new:** the four figures the specification's section 17 asked for and no
version had measured: tracking latency, missed targets, the share of measurements
associated, and processor use (SYS-016); the 20-seed benchmark of every scenario; the
dashboard; the architecture and test-plan documents; the demo.

### Definitions

From the same provenance join as continuity ([ADR-019](design-decisions.md)), so
simulation only:

- **Time to confirm** (tracking latency): from a target's first detection to the first
  of its detections taken by a confirmed track *credited with that target*. Credited,
  not merely confirmed: where two targets cross, one's first detection can go to the
  other's confirmed track, and counting it would report zero latency for a
  mis-association.
- **Missed target:** detected, never taken by its own confirmed track.
- **Associated / correctly associated:** target detections taken by any confirmed
  track / by the one credited with their target. The difference is mis-association.
- **False alarms associated:** false alarms taken by a confirmed track.

From the tracker, in `timing.json` ([conventions 6.8](conventions.md)), kept out of
every reproducible file:

- **p95 cycle time:** nearest-rank 95th percentile of one update cycle, wall clock.
- **Core share:** processor time from first read to end of stream, I/O included,
  over the simulated time covered.

### Results: one run per scenario, default seed

| Scenario | Targets | Missed | To confirm, mean / max | Associated | Correctly | False alarms taken | p95 cycle | Core share |
|---|---|---|---|---|---|---|---|---|
| G_single_clean | 1 | 0 | 0.20 / 0.20 s | 99.65% | 99.65% | — | 3.9 us | 0.025% |
| H_manoeuvring | 1 | 0 | 0.20 / 0.20 s | 99.65% | 99.65% | — | 3.6 us | 0.023% |
| D_crossing | 2 | 0 | 0.20 / 0.20 s | 99.48% | 98.96% | — | 5.1 us | 0.046% |
| C_multi_target | 10 | 0 | 0.20 / 0.20 s | 99.60% | 99.60% | — | 16.4 us | 0.207% |
| B_single_noisy | 1 | 0 | 0.20 / 0.20 s | 99.65% | 99.65% | 0.00% | 16.1 us | 0.047% |
| E_missed_detections | 1 | 0 | 0.30 / 0.30 s | 99.42% | 99.42% | — | 3.6 us | 0.014% |
| F_false_alarms | 1 | 0 | 0.20 / 0.20 s | 99.50% | 99.50% | 0.00% | 46.9 us | 0.174% |
| I_radar_camera | 1 | 0 | 0.20 / 0.20 s | 99.65% | 99.65% | — | 11.4 us | 0.053% |

("—": the scenario has no false alarms. The timing columns are one run each on DEV-1
and vary from run to run; the benchmark below replaces this table.)

**The latency is the confirmation rule, and nothing else.** The radar reports every
0.1 s and a track confirms on its third hit (M = 3), so the soonest a target can be
confirmed is two scans after its first detection: 0.2 s, which every scenario reaches
except E. E misses 40% of detections, and one of its first three was missed, so it
took one scan more. That delay is the price of reporting no clutter track in F, where 80% of
measurements are false.

**The detections not associated are the ones a tentative track takes.** Two per
target in G: 2 of 570 is 0.35%, which is the whole of the gap to 100%.

**D_crossing is the only run where "associated" and "correctly" differ**: 4 of its
770 detections (0.52%) went to the other target's confirmed track, all between 19.2
and 20.5 s, around the crossing at 20.0 s where the targets are 0 m apart. Two per
target, each a switch away and a switch back: that is all four of each target's
identity switches, the same event counted from the other side.

### The benchmark: eight scenarios, twenty seeds

`python -m mstt.analysis.benchmark --seeds 1-20`, on DEV-1 with the `RelWithDebInfo`
build (`-O2`), 2026-12-14. Every scenario generated at each seed, tracked, and
scored; the tables below are the command's output, pasted unedited.

Mean ± standard error over seeds 1–20 (20 per scenario).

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

| Scenario | Continuity | Identity switches | False tracks | Missed targets | Time to confirm | Correctly associated | False alarms associated |
|---|---|---|---|---|---|---|---|
| G_single_clean | 0.9960 ± 0.0002 | 0.00 ± 0.00 | 0 in 20 runs | 0 of 20 | 0.200 ± 0.000 s | 99.60 ± 0.02% | — |
| H_manoeuvring | 0.9421 ± 0.0317 | 0.90 ± 0.55 | 0 in 20 runs | 0 of 20 | 0.200 ± 0.000 s | 99.49 ± 0.04% | — |
| D_crossing | 0.9846 ± 0.0013 | 8.45 ± 0.90 | 0 in 20 runs | 0 of 40 | 0.210 ± 0.005 s | 98.54 ± 0.10% | — |
| C_multi_target | 0.9936 ± 0.0017 | 0.10 ± 0.07 | 0 in 20 runs | 0 of 200 | 0.213 ± 0.004 s | 99.53 ± 0.01% | — |
| B_single_noisy | 0.9962 ± 0.0002 | 0.00 ± 0.00 | 0 in 20 runs | 0 of 20 | 0.205 ± 0.005 s | 99.62 ± 0.02% | 0.000 ± 0.000% |
| E_missed_detections | 0.9941 ± 0.0003 | 0.00 ± 0.00 | 0 in 20 runs | 0 of 20 | 0.335 ± 0.026 s | 99.41 ± 0.03% | — |
| F_false_alarms | 0.9951 ± 0.0004 | 0.00 ± 0.00 | 4 in 20 runs | 0 of 20 | 0.200 ± 0.000 s | 99.51 ± 0.04% | 0.012 ± 0.007% |
| I_radar_camera | 0.9959 ± 0.0003 | 0.00 ± 0.00 | 0 in 20 runs | 0 of 20 | 0.210 ± 0.007 s | 99.59 ± 0.03% | — |

Timing, DEV-1: varies from run to run, and is quoted for this platform only.

| Scenario | Cycle time, mean | Cycle time, p95 | Worst cycle, any seed | Share of one core in real time |
|---|---|---|---|---|
| G_single_clean | 3.6 ± 0.1 us | 4.4 ± 0.2 us | 76 us | 0.026 ± 0.001% |
| H_manoeuvring | 3.6 ± 0.1 us | 4.8 ± 0.2 us | 89 us | 0.026 ± 0.000% |
| D_crossing | 5.3 ± 0.1 us | 7.6 ± 0.3 us | 65 us | 0.051 ± 0.000% |
| C_multi_target | 15.9 ± 0.2 us | 20.3 ± 0.7 us | 149 us | 0.218 ± 0.002% |
| B_single_noisy | 8.5 ± 0.1 us | 18.3 ± 0.3 us | 522 us | 0.049 ± 0.000% |
| E_missed_detections | 3.5 ± 0.1 us | 4.0 ± 0.1 us | 72 us | 0.016 ± 0.000% |
| F_false_alarms | 30.5 ± 0.3 us | 50.9 ± 0.6 us | 159 us | 0.179 ± 0.002% |
| I_radar_camera | 7.5 ± 0.1 us | 12.1 ± 0.2 us | 172 us | 0.056 ± 0.000% |

Failed runs: 0.

![Measurement RMSE over tracker RMSE, one dot per seed, for all eight scenarios](figures/v1.0-benchmark.png)

**The tracker beats its own measurements in all 160 runs**: on average by 2.80× (H,
turning) to 5.44× (I, with the camera), and in the worst single run by 2.17× (H,
seed 5). With the same radar, adding the camera takes position RMSE from 1.77 m (G)
to 1.30 m (I).

**What one seed per scenario had hidden:**

- **F_false_alarms confirms 4 false tracks in 20 runs** (seeds 9, 11 twice, and 20).
  Each was built from exactly three false alarms that happened to fall in a row
  inside the gate -- the three hits the confirmation rule asks for -- was confirmed
  for one scan, and was deleted 0.4 s later after four misses. That is in runs of
  about 3000 measurements, 80% of them false; the default seed shows none.
- **H_manoeuvring loses its track in a turn in 3 of 20 runs**: seed 4 in the second
  turn, seed 5 in the first, seed 7 in both. The constant-velocity filter falls
  behind the turning target, misses four measurements in a row, and the track is
  deleted and re-initiated. This is SYS-014's open finding (V0.4), now visible as a
  break. At seed 9 the track held, but a duplicate was confirmed just after the
  second turn and deleted 0.4 s later: the fourth run the table counts. Continuity
  falls to 0.94 ± 0.03.
- **In the broken runs the RMSE covers one track, not the target's whole run.** The
  accuracy figures score one track per target, the assignment's choice by lowest mean
  error. At seeds 4 and 7 that was the track started after the last turn, covering
  21-23% of the run's scans, and it reads 1.45-1.50 m against 1.95 m for the 16
  unbroken runs; at seed 5 it covers 71%, from the first turn on, and reads 2.43 m.
  Net, H's mean moves from 1.95 m (unbroken only) to 1.94 m (all twenty). The
  table's last two columns report this for every scenario rather than leaving it
  inside a mean.
- **A turn too short to score used to abort the whole evaluation.** H at seed 4 has
  15 scored samples in its turns, under the 30 the NEES interval needs; the evaluator
  raised, and with it went the run's RMSE and continuity. The turn is now recorded as
  `unscored_phases` and everything else is scored; `--require-sys-014` treats an
  unscored phase as a failure, since it could not be checked.

**D_crossing averages 8.45 identity switches**, all at the crossing: at every seed,
every detection that went to the other target's track did so between 17 and 23 s,
around the zero-separation crossing at 20 s, and each is a switch away and a switch
back.

**Timing.** Ten targets take 15.9 ± 0.2 us a cycle and 0.218% of one core to keep
up in real time; the heaviest stream, F's 80% clutter, 30.5 us and 0.179%. No run of
the 160 failed. The timing table is from a second run of the benchmark, made to add
the worst cycle; the accuracy and tracking tables came out identical, as a fixed seed
requires.

**SYS-007 at V1.0.** The worst single cycle with ten targets, over all twenty runs,
was 149 us; the largest anywhere in the benchmark, 522 us (B_single_noisy). Worst
cycles are outliers set by whatever else the machine is doing -- one `scripts/demo.sh`
run of C_multi_target saw 426 us -- so the margin is quoted from the largest seen:
**19× under the 10 ms budget**.

### Completion criteria (spec section 35)

Audited 2026-12-14 at `e26d577`, CI run 49228755981 green on all five jobs: 1126
Python and 249 C++ tests, all eight scenarios end to end, three over UDP.

| Criterion | Evidence | Met |
|---|---|---|
| C++ project builds cleanly | CI release build with `-Werror` on GCC; clang-tidy, no findings | Yes |
| Linux is supported | Every CI job runs on ubuntu-26.04 (CON-002) | Yes |
| Target simulator works | SYS-001, SYS-002, SYS-013 | Yes |
| Radar simulator works; noisy measurements produced | SYS-004 | Yes |
| Kalman tracker works | SYS-005, SYS-006; 2.80-5.44× better than its measurements, 160 of 160 runs | Yes; SYS-014 **open** (overconfident in turns) |
| Multi-object tracking works | C_multi_target: 10 targets, none missed in 20 runs | Yes |
| Data association works | 98.54-99.62% of target detections to the correct track, by scenario | Yes |
| Track management works | SYS-008; F: 4 false tracks in 20 runs, each deleted within 0.4 s | Yes |
| At least two sensor types | SYS-011: radar and camera fused into one track state | Yes |
| Automated tests pass; GitHub Actions works | SYS-010, run 49228755981 | Yes |
| Simulation scenarios are reproducible | SYS-003; the benchmark re-run reproduced every accuracy figure exactly | Yes |
| Performance metrics are calculated | SYS-012, SYS-016; the benchmark | Yes |
| Graphs demonstrate tracker performance | `v1.0-benchmark.png`, the dashboard, the fusion study | Yes |
| Documentation exists | All five documents of section 25, plus conventions, runbook and demo | Yes |
| README exists | Section 30's structure | Yes |
| Architecture diagram exists | Three Mermaid diagrams in `architecture.md`, checked rendering on GitHub | Yes |
| Demo exists | `scripts/demo.sh` runs end to end; the walkthrough script is in `demo.md` | Script yes; **the narrated recording is still to be made** |
| Code is organized professionally | Lint and clang-tidy clean; empty scaffold directories removed | Yes |
| Results are reproducible | Every figure has its command in the runbook | Yes |
| I can explain the important engineering decisions | 25 ADRs | **Only the author can judge this one** |

---

## V0.10 — 2026-12-13

**Branch:** `feature/v0.10-video-detection`
**Platform:** DEV-1 (all footage measurements); CI run 49211584204 for the tests
**What is new:** detection on recorded civilian video, scored in pixels
([ADR-025](design-decisions.md)). Detection only: the footage has no radar to start a
track, and no recorded camera pose.

### Footage and labels

The Svanström Drone Detection Dataset, CC0 1.0: the 114 visible-light drone clips,
640 x 512 at 30 fps, 300 to 329 frames each, filmed by a camera on a pan/tilt mount
that follows the target. Fetched by `scripts/fetch_footage.sh`, pinned to dataset
commit `442d0c6` and checked file by file against its git hashes; not committed.

The labels are per-frame boxes, drawn by hand. Decoded, every clip has one more label
slot than frames, the first empty; frame `i` takes slot `i + 1`. On the 3621 frames
where the pairing matters, the shifted box holds more image structure 2087 times to
1534 (9 standard deviations from even). The boxes are loose -- several pixels -- so
they decide only whether a detection is on the drone, never where the drone is.
Clips 106 and 107 have no boxes and are not scored.

### Method

- **Detector** (`mstt.cv.detector`): per frame, contrast against a wide median
  background; a pixel is foreground if it stands out from its own neighbourhood's
  clutter level (CFAR); a detection where that clutter exceeds `max_clutter` is not
  reported.
- **Sets, fixed before scoring:** development, clips 001-057; held out, 058-114, by
  block because neighbouring clips share a scene.
- **Operating point, by a rule written before the held-out clips were scored:** the
  loosest `max_clutter` at which the development clips average at most one false
  alarm a frame. It chose 2.5 grey levels (3.0 gave 1.02).
- **Held-out clips scored once**, at commit `f309bbd`, with nothing changed after.
- **Column noise** (`mstt.cv.noise`): from frames with exactly one detection on the
  drone, by second and third differences over consecutive frames, robust (MAD), with
  a bootstrap over clips. The labels never supply a column.

### Results

| `max_clutter` 2.5 | Development (001-057) | **Held out (058-114)** |
|---|---|---|
| Clips / frames | 57 / 17,626 | 55 / 17,266 |
| Drone detected in labelled frames | 58.0% | **91.5%** |
| False alarms per frame | 0.59 | **0.72** |
| Column noise, 2nd differences | 0.279 ± 0.022 px | **0.284 ± 0.016 px** |
| Column noise, 3rd differences | 0.286 ± 0.023 px | **0.295 ± 0.017 px** |
| Detector time per frame, DEV-1 | 16.1 ms | 23.6 ms |

![Detection rate against false alarms per frame, development and held-out clips](figures/v0.10-detector-curve.png)

**Column noise reproduces on clips the detector was never tuned on: 0.284 against
0.279 px.** The second- and third-difference estimates agree on both sets, so the
camera's own motion is not leaking into them. It measures white, frame-to-frame
noise -- what a tracker's `sigma_u` models -- and is therefore a lower bound on the
error against the drone's true centre: an offset that drifts slowly does not appear
in a difference. In angle, taking the paper's "about 24 degrees" across 640 pixels,
0.28 px is about 0.18 mrad; scenario I assumed 1.5 px at 800 px focal length,
1.9 mrad. The angle is approximate; the pixels are the measurement.

**Detection depends on the scene, and no single rate is claimed.** Per clip it is
bimodal: on the development clips 22 of 57 are at 90% or more and 21 below 50%; held
out, 46 of 55 and 3. A clip has the drone against sky, where the detector works, or
against trees and ground, where in one frame a drone looks like a twig and the
clutter limit removes both. The held-out clips have more sky.

**How it got here, development clips only:**

| Detector | Detected | False alarms per frame |
|---|---|---|
| One noise level for the whole frame (first version) | 86.8% | 21.55 |
| CFAR, everything reported | 89.1% | 11.80 |
| CFAR, `max_clutter` 2.5 | 58.0% | 0.59 |

(The first row is from every fifth frame, a quick comparison with a prototype; the
other two from every frame of the final detector.)

Both times are under the 33.3 ms a frame lasts at 30 fps, on DEV-1 only; why the
held-out clips took longer was not investigated.

### Not measured

- Detection against trees or ground: the detector is limited to targets against sky
  by design, and reports that limit as the curve above.
- Any error that varies slowly, such as the centroid moving as the drone turns.
- Footage from another camera or another place: every clip is from one site.

---

## V0.9 — 2026-12-13

**Branch:** `feature/ekf-bearing-update`
**Platform:** DEV-1, and the CI runner (ubuntu-26.04, GCC 15.2.0) where stated
**What is new:** a camera, modelled in pixels ([ADR-022](design-decisions.md)); fused
into the tracker, refining tracks but never starting, confirming or deleting them
([ADR-023](design-decisions.md)); SYS-006 scored per sensor; a loopback UDP transport
([ADR-024](design-decisions.md)).

### Behaviour unchanged where it should be

| Check | Platform | Result |
|---|---|---|
| Python unit tests | DEV-1; CI Docker image | 958 passed; 958 passed |
| C++ unit tests | DEV-1; CI release, sanitizer and Docker builds | 241 passed in each |
| `tracks.jsonl` and `run.log` on the seven radar-only scenarios, before and after the camera | DEV-1 | Byte-identical |
| Kalman golden vectors after the update was split for the EKF | DEV-1 | Regenerated byte-identical |
| Camera golden vectors, C++ against Python | DEV-1; CI | Agree to 1e-12 |
| `scripts/end_to_end.sh`, all eight scenarios | DEV-1; CI run 49200204864 | Passed; SYS-006 PASS on every sensor of all eight |

### Not yet measured

- Detection on recorded civilian video: moved to V0.10 (ADR-003, amended).
- Fusion in clutter, with several targets, or with a misplaced camera.
- SYS-014 still fails, as at V0.4: NEES about 2 against 4, in G and in I alike.

### SYS-011: what the camera adds

**Method.** `python -m mstt.analysis.fusion_study --seeds 1-40 --plot docs/figures/v0.9-fusion-study.png`, at commit d1fc971 plus
the study itself. For each seed, `G_single_clean` (radar only) and `I_radar_camera`
(the same radar plus a camera) are generated and tracked by the C++ engine. The radar
draws the identical random stream in both (`SeedSequence.spawn`; tested), so each seed
is a pair differing only by the camera. Each run is reduced to its last estimate at
each instant -- after every sensor reporting at that instant -- and scored only on the
instants both runs have, after 5 s: 511 to 531 instants per seed. Figures are the mean
over the 40 seeds ± the standard error of that mean; the ratio is taken per seed, then
averaged.

| | Radar only (G) | Radar + camera (I) | Ratio I/G | I better on |
|---|---|---|---|---|
| Position RMSE, m | 1.795 ± 0.029 | 1.328 ± 0.021 | 0.743 ± 0.012 | 40 of 40 |
| Across the camera's line of sight, m | 0.955 ± 0.021 | 0.367 ± 0.004 | 0.392 ± 0.010 | 40 of 40 |
| Along the camera's line of sight, m | 1.516 ± 0.028 | 1.276 ± 0.022 | 0.845 ± 0.011 | 39 of 40 |
| Across the radar's line of sight, m | 1.670 ± 0.031 | 1.226 ± 0.022 | 0.739 ± 0.014 | 40 of 40 |
| Along the radar's line of sight, m | 0.652 ± 0.010 | 0.509 ± 0.008 | 0.782 ± 0.009 | 40 of 40 |

![Per-seed ratio of RMSE with the camera to RMSE without, for each error component](figures/v0.9-fusion-study.png)

**The camera cuts the error across its own line of sight to 39%,** and the filter's
position error to 74% overall, on every one of the 40 seeds. Along the camera's line
of sight -- the one direction a bearing-only sensor cannot see -- the gain is 0.845,
and on one seed of the 40 there is none. That residual gain is indirect: a better
position across the line of sight gives a better velocity, which feeds every later
prediction -- a likely explanation, not one this study isolates.

**The expectation I wrote before measuring was wrong.** It was "a large gain across
the radar's line of sight and little along it". Measured on the radar's axes the gain
is 0.739 across and 0.782 along, nearly equal. The camera's information lies across
*its* line of sight, which meets the radar's at 39.5 to 86 degrees in this scenario,
so on the radar's axes it lands partly in both directions; near 90 degrees it would
be almost entirely *along* the radar's line of sight. Reporting only the radar's axes,
as first planned, would have hidden the camera's actual effect.

**The filter knows what it gained.** Its own claimed standard deviation (the square
root of `u' P u` along each axis, averaged over the same instants) moves with the
measured error in every direction, in the fused run:

| Direction (fused run) | Measured RMSE, m | Claimed σ, m |
|---|---|---|
| Across the camera's line of sight | 0.367 ± 0.004 | 0.417 ± 0.000 |
| Along the camera's line of sight | 1.276 ± 0.022 | 1.460 ± 0.001 |
| Across the radar's line of sight | 1.226 ± 0.022 | 1.404 ± 0.001 |
| Along the radar's line of sight | 0.509 ± 0.008 | 0.578 ± 0.000 |

Claimed σ sits 14 percent above the measured error in every direction (ratios 1.136,
1.144, 1.145 and 1.136). That is the underconfidence the filter already had without
the camera, not something fusion introduced:

| Over the same 40 seeds | G (radar only) | I (radar + camera) |
|---|---|---|
| Radar mean NIS, deviation from its truncated expectation, s.e. | −1.01 ± 0.17 | −0.77 ± 0.17 |
| Camera mean NIS, same | — | −1.07 ± 0.17 |
| Mean NEES (expected 4.0) | 2.009 ± 0.055 | 2.048 ± 0.044 |
| Inside the 95% NIS interval | — | radar 0.9532, camera 0.9572 |
| Confirmed tracks per run | 1 on every seed | 1 on every seed |

Both runs report a NEES near 2 against an expected 4, and a mean NIS about one
standard error low per run: `q = 0.5 m^2/s^3` is generous for a target that never
manoeuvres (the known issue carried since V0.4). The camera's NIS inherits the same
bias, and SYS-006 passes on every sensor of every seed.

**Not measured:** fusion in clutter, with several targets, or with a camera whose
pose is wrong. Each is a scenario still to be written.

### UDP transport (ADR-005, ADR-024)

**Method.** `scripts/udp_replay.sh`: each run tracked from its file, then again with
the tracker on `--udp 0` and `mstt.io.udp_sender` replaying the same file at 20x real
time over 127.0.0.1. Reference: the file replay's `tracks.jsonl`.

| Scenario | Records | Accepted | Late | Malformed | Lost | `tracks.jsonl` |
|---|---|---|---|---|---|---|
| `G_single_clean` | 570 | 570 | 0 | 0 | 0 | Byte-identical |
| `F_false_alarms` | 3060 | 3060 | 0 | 0 | 0 | Byte-identical |
| `I_radar_camera` | 1146 | 1146 | 0 | 0 | 0 | Byte-identical |

`run.log` differs from file replay by one added `udp` summary record and nothing else.
File replay itself is unchanged by the refactor that let both transports share one
parser: `tracks.jsonl` and `run.log` byte-identical on all eight scenarios against a
build of the previous commit.

Fault handling is tested, not measured: a lost, a junk and a long-late datagram
injected into G through the real tracker are each counted on stdout and warned in
`run.log`, and the run completes on the other 569 records. Eleven mutants of the
receiver, the app's reporting and the sender were each caught.

**Overload, observed.** A UDP replay must not outrun the tracker. On DEV-1 the
sanitizer build takes 6.8 ms a scan on F (16 ms at worst); with the receive buffer
held to Linux's default size (`--udp-receive-buffer 212992`):

| F over UDP, sanitizer build, DEV-1 | Records received of 3060 | Tracks |
|---|---|---|
| 20x (a scan every 5 ms), 212,992-byte buffer | 2230 (830 lost, counted) | Differ |
| 20x, 65,536-byte buffer | 1940 (1120 lost, counted) | Differ |
| 4x (a scan every 25 ms), 212,992-byte buffer | 3060 | Byte-identical |
| 4x, 65,536-byte buffer | 3060 | Byte-identical |

The release build takes 11 us a scan on F, so 20x leaves it idle 99.8% of the time.
CI's first run of this check found the overload (sanitizer job, 81 lost and the end
marker with them, run 49198633253); see ADR-024 for the two changes that followed.

**Not measured:** behaviour over a real network, and the receiver's maximum rate. Only
the rates in the tables above are claimed.

---

## V0.8.1 — 2026-12-13

**Branch:** `feature/v0.8.1-tooling`
**Platform:** DEV-1 and the CI runner (ubuntu-26.04, GCC 15.2.0), as stated per row
**What is new:** sanitizers, clang-tidy and a Docker image in CI
([ADR-021](design-decisions.md)). No change to the tracker's behaviour.

### Behaviour unchanged

| Check | Platform | Result |
|---|---|---|
| Python unit tests | DEV-1 | 696 passed |
| C++ unit tests | DEV-1 | 205 passed |
| `tracks.jsonl` and `run.log` on `F_false_alarms` and `C_multi_target`, before and after the clang-tidy fixes | DEV-1 | Byte-identical |
| `scripts/end_to_end.sh`, all seven scenarios | DEV-1 | Passed; SYS-006 PASS on all seven |

### Sanitizers

| Check | Platform | Result |
|---|---|---|
| 205 C++ unit tests, ASan + UBSan, Debug | DEV-1 (Apple Clang 17) | 205 passed, no reports |
| Seven scenarios through the sanitized tracker | DEV-1 | No reports; output byte-identical to the release build on all seven |
| Mean cycle time, sanitized Debug build against the release build | DEV-1 | 102× (B) to 506× (C) slower: G 476.9 µs against 3.57 µs, F 6990 µs against 34.6 µs, C 8666 µs against 17.1 µs. The ratio mixes `-O0` with instrumentation and is not a SYS-007 figure |
| Planted heap overflow, read into a local | DEV-1 | Caught at the planted line |
| Planted heap overflow, read through `EXPECT_EQ(p[i], 0)` | DEV-1 | **Not caught** -- the read happens inside GoogleTest, which is not instrumented |
| Planted signed overflow | DEV-1 | Caught |
| 205 unit tests and seven scenarios, ASan + UBSan + LeakSanitizer | CI, GCC 15.2.0 | 205 passed, no reports, SYS-006 PASS on all seven |
| Planted leak, throwaway branch, since deleted | CI, GCC 15.2.0 | LeakSanitizer: 400 bytes in 1 allocation; that test failed, the other 205 passed |

### Static analysis

| Check | Platform | Result |
|---|---|---|
| Every check family, before the configuration | DEV-1, clang-tidy 21.1.1 | 703 distinct findings; none a defect in `src/` or `apps/` |
| Same run without `-isysroot` | DEV-1 | Every file failed to parse; findings printed anyway, and wrong |
| Configured checks, after the twenty fixes | DEV-1 | 0 findings |
| Configured checks | CI, GCC 15.2.0's libstdc++ | 0 findings |
| Planted floating-point loop counter | DEV-1 | 3 findings, non-zero exit |
| Planted leak | CI | Caught by the static analyser as well as by LeakSanitizer |

### Docker

CI run 49179599739, commit `ea65f02`. The image is Ubuntu 26.04 with GCC 15.2.0 and
Python 3.14 -- a Python version nothing had run on before -- with numpy 2.5.5 and
matplotlib 3.11.2.

| Check | Result |
|---|---|
| Image build: packages, Python install, dependency fetch, `-Werror` build | 2 min 17 s |
| C++ unit tests in the container | 205 passed |
| Python unit tests in the container | 696 passed |
| `scripts/end_to_end.sh`, all seven scenarios | Passed; SYS-006 PASS on all seven |
| Every scored line the evaluator printed for the seven scenarios -- RMSE, NIS, track counts, switches, false tracks -- against DEV-1's | **All 78 lines identical** |

The last row is the cross-platform half of SYS-003 again, under more change than at
V0.6: a different operating system, compiler, standard library, *and* Python and numpy
version, and every printed figure agrees to its last digit.

---

## V0.8 — 2026-12-13

**Branch:** `feature/track-continuity`
**Platform:** DEV-1 unless stated
**What is new:** SYS-012's track continuity and false-track count, measured from
measurement provenance ([ADR-019](design-decisions.md)); and the default gate tightened
from 0.9999 to 0.999 on that evidence ([ADR-020](design-decisions.md)). No change to
the filter, the association cost or the lifecycle.

### Test suites

| Suite | Count | Result |
|---|---|---|
| `pytest python/tests` | **696** | all pass |
| `ctest --test-dir build` | **205** | all pass |
| `ruff check` / `ruff format --check` | clean | |

Python grew by 24: 20 for the continuity metrics and the key reader, 4 for continuity
in `evaluate_run`, `metrics.json` and the report. The C++ count is unchanged; only a
default and its comments moved.

### Requirement verification

| ID | Method | Result |
|---|---|---|
| **SYS-012** | Test | **Met** — continuity and false-track count reported for every run, alongside the RMSE it already had; asserted for all seven scenarios in CI |
| SYS-003 | Test | **Pass** — `tracks.jsonl` and `run.log` byte-identical across reruns of `F_false_alarms` and `C_multi_target` at the new gate |
| SYS-005 | Analysis | **Pass** on all seven |
| SYS-006 | Analysis | **Pass** on all seven, against the new truncated expectation of 1.9862 |
| SYS-007 | Test | **Pass** — worst scan 180.21 µs over fifteen runs, a 55× margin; the gate has no measurable effect on cycle time |
| SYS-014 | Analysis | **Fail** — unchanged from V0.4 |

### Every trackable scenario, at the shipped gate

Gate 0.999, `q = 0.5`, lifecycle 3/5/4, 5 s settling.

| | `G` | `H` | `D` | `C` | `B` | `E` | `F` |
|---|---|---|---|---|---|---|---|
| Targets | 1 | 1 | 2 | 10 | 1 | 1 | 1 |
| Tracks initiated | 1 | 1 | 2 | 13 | 301 | 1 | 2395 |
| Tracks confirmed | 1 | 1 | 2 | 10 | 1 | 1 | 2 |
| Position RMSE | 1.8072 m | 2.1422 m | 1.6927 m | 2.1906 m | 1.6762 m | 2.0115 m | 1.5686 m |
| Velocity RMSE | 0.6692 m/s | 1.7119 m/s | 0.6750 m/s | 0.7230 m/s | 0.6439 m/s | 0.7456 m/s | 0.6208 m/s |
| Mean NIS | 1.8723 | 2.0035 | 1.9628 | 1.9326 | 1.7865 | 1.9233 | 1.9458 |
| vs 1.9862 | −1.39 s.e. | +0.21 | −0.33 | −2.07 | −2.44 | −0.60 | −0.51 |
| **Identity switches** | 0 | 0 | **8** | 0 | 0 | 0 | 2 |
| **Worst continuity** | 0.9965 | 0.9965 | 0.9896 | 0.9948 | 0.9965 | 0.9942 | 0.9917 |
| **False tracks** | 0 | 0 | 0 | 0 | 0 | 0 | **0** |
| **Redundant tracks** | 0 | 0 | 0 | 0 | 0 | 0 | 1 |

Against V0.7: `G`, `H`, `D`, `B` and `E` keep identical RMSE and mean NIS; only their
deviation from expectation moves, because the expectation moved with the gate. `C`
pays the measured cost of the tighter gate, 13 initiations against 10 and 2.1906 m
against 2.1830 m. `F` confirms 2 tracks instead of 3, and the one it lost was false.

Continuity tops out at 0.9965 rather than 1 because a track's first two detections are
taken before it is confirmed (M = 3), and initiation lag is charged to the tracker.

### What the new metrics say about V0.7

ADR-018 was argued from ad hoc counts, because SYS-012's metrics did not yet exist.
Re-measured with them: v0.6.0's tracker rebuilt from its tag, both trackers run on the
same measurement files at gate 0.99.

| Scenario | Switches V0.6 → V0.7 | Worst continuity | Redundant tracks |
|---|---|---|---|
| `G_single_clean` | 0 → 0 | 0.9702 → 0.9772 | 0 → 0 |
| `H_manoeuvring` | 4 → **0** | 0.9632 → 0.9754 | 1 → 0 |
| `D_crossing` | 27 → **5** | 0.9171 → 0.9611 | 4 → 1 |
| `C_multi_target` | 57 → **17** | **0.5458 → 0.9080** | 14 → 4 |
| `B_single_noisy` | 0 → 0 | 0.9895 → 0.9930 | 0 → 0 |
| `E_missed_detections` | 11 → **0** | 0.7176 → 0.9856 | 3 → 0 |
| `F_false_alarms` | 13 → **4** | **0.5890 → 0.9734** | 5 → 2 |
| **Total** | **112 → 26** | | **27 → 7** |

Under V0.6 at this gate, one of `C_multi_target`'s targets was held by a single
identity for barely half of its detections. No false track appears at 0.99 under
either version.

### `D_crossing`, corrected

Eight switches with two confirmed tracks and none redundant. Every one is a
single-detection exchange:

| t | Target | Track | Separation |
|---|---|---|---|
| 19.2 s | 2 | 1 → 2 | 11.31 m |
| 19.3 s | 2 | 2 → 1 | 9.90 m |
| 20.1 s | 1 and 2 | exchanged | 1.41 m |
| 20.2 s | 1 and 2 | exchanged back | 2.83 m |
| 20.5 s | 1 | 2 → 1 | 7.07 m |
| 20.6 s | 1 | 1 → 2 | 8.49 m |

Each target ends on the identity it started with, so continuity is 0.9896. **V0.5
reported this as a flicker "only inside the 0.4 s window" under 7.2 m**, measured by
distance, which cannot resolve a zero-separation crossing. It is a 1.4 s window, at up
to 11.3 m. Not a V0.7 regression: v0.6.0's tracker writes a byte-identical
`tracks.jsonl` for this scenario.

### The gate: forty clutter fields

`F_false_alarms` regenerated with seeds 1–40 and tracked by V0.7 at four gates, each
run scored by the full evaluator.

| Gate | False tracks | Runs with one | Redundant | Switches | Worst continuity, mean / min | Position RMSE | Initiations, mean |
|---|---|---|---|---|---|---|---|
| 0.99 | 6 | 6 | 20 | 52 | 0.9546 / 0.4975 | 1.7970 m | 2363.8 |
| 0.995 | 7 | 7 | 6 | 22 | 0.9754 / 0.5008 | 1.7568 m | 2355.8 |
| **0.999** | **12** | **10** | 1 | 2 | 0.9948 / 0.9900 | 1.7477 m | 2340.8 |
| 0.9999 | 21 | 17 | 1 | 2 | 0.9957 / 0.9917 | 1.7448 m | 2322.5 |

Paired, 0.999 against 0.9999: fewer false tracks on 8 seeds, more on none; identical
switches on all 40; continuity lower on 14. On every seed the continuity lost equals
the coverage lost, to the last digit: mean 0.00085, max 0.00670. The tighter gate never
costs an identity, only a few detections rejected into tentative tracks. Tightening
was decided from this table; see ADR-020.

### Verification of the verification

| Mutant on `continuity.py` | Caught by |
|---|---|
| Detections taken by a tentative track counted as covered | 5 tests |
| Half-clutter track credited rather than false | 1 |
| The original false-track rule (no strict-majority target means false) | 1 |
| Redundant never set | 2 |
| Covered detections not sorted by time | 1, added after it first escaped |
| Never-confirmed tracks classified | 1 |
| Switches computed as distinct tracks minus one | 1 |

The time-sort mutant escaped the first suite: every test's key happened to list its
rows in time order. docs/conventions.md 6.2 promises that `meas_id` increases with time
but not that the key is written in that order, so a test now interleaves the key's
rows.

### Not in this version

ADR-002 promised sanitizers and static analysis at V0.8, and ADR-006 and the V0.1
environment caveat a Docker image. Neither is done. SYS-012 was taken first as the one
*requirement* assigned to 0.8.

### Known issues carried into V0.9

- **Track existence is not priced.** It is what stops the gate going tighter: at 0.99
  identity switches rise from 2 to 52 over forty clutter fields.
- **Continuity is simulation-only.** Recorded footage has no evaluation key; V0.9's
  recorded data will need a distance-based method with its radius stated.
- **SYS-014 still fails** through manoeuvres; an IMM is the remedy.
- **The V0.8 tooling** above.

---

## V0.7 — 2026-12-13

**Branch:** `feature/association-cost`
**Platform:** DEV-1 unless stated
**What is new:** the association cost. Gating is unchanged and still tests the NIS;
the solver now minimises `nis + ln|S|`, charged per track-measurement pair
([ADR-018](design-decisions.md)). The filter, the lifecycle and every other parameter
are unchanged from V0.6. V0.7 changes only which track wins a contested measurement.

### Test suites

| Suite | Count | Result |
|---|---|---|
| `pytest python/tests` | **672** | all pass |
| `ctest --test-dir build` | **205** | all pass |
| `ruff check` / `ruff format --check` | clean | |

Python grew by 126 and C++ by 22. Most of the Python growth is the golden file,
replayed in both languages, which went from 20 cases to 38: 11 price `ln|S|` per track
and 6 per pair, and the 20 pre-existing cases are unchanged in every column they
already had.

### Requirement verification

| ID | Method | Result |
|---|---|---|
| SYS-003 | Test | **Pass** — `tracks.jsonl` and `run.log` byte-identical across reruns of `F_false_alarms` and `C_multi_target`, at gate 0.9999 and at 0.99, where the new cost changes decisions |
| SYS-005 | Analysis | **Pass** on all seven, every figure identical to V0.6 |
| SYS-006 | Analysis | **Pass** on all seven, identical to V0.6 |
| SYS-007 | Test | **Pass** — worst scan 120.99 µs over six runs, an 83× margin; the new term costs 9.2% at the median (below) |
| SYS-012 | Test | **Partial** — unchanged; the defect that broke continuity is fixed, and the metric is still V0.8 |
| SYS-014 | Analysis | **Fail** — unchanged from V0.4 |

### At the shipped gate, nothing changes

| | `G` | `H` | `D` | `C` | `B` | `E` | `F` |
|---|---|---|---|---|---|---|---|
| Tracks initiated | 1 | 1 | 2 | 10 | 300 | 1 | 2371 |
| Tracks confirmed | 1 | 1 | 2 | 10 | 1 | 1 | 3 |
| Position RMSE | 1.8072 m | 2.1422 m | 1.6927 m | 2.1830 m | 1.6762 m | 2.0115 m | 1.5686 m |
| Velocity RMSE | 0.6692 m/s | 1.7119 m/s | 0.6750 m/s | 0.7207 m/s | 0.6439 m/s | 0.7456 m/s | 0.6208 m/s |
| Mean NIS | 1.8723 | 2.0035 | 1.9628 | 1.9390 | 1.7865 | 1.9233 | 1.9663 |

Gate 0.9999, `q = 0.5`, lifecycle 3/5/4, 5 s settling. **Identical to V0.6 to the last
recorded digit on every scenario.** The new term acts only when a gate rejects a
target's own detection, which at 0.9999 almost never happens.

### Before and after, where it does act

V0.6's tracker was rebuilt from `develop` in a separate worktree, and both versions
were run on the same measurement files and scored by the same evaluator. Confirmed
tracks over the run, against the true target count:

| Gate | `C_multi_target` (10) | `D_crossing` (2) | `E_missed_detections` (1) | `F_false_alarms` (1) | `H_manoeuvring` (1) |
|---|---|---|---|---|---|
| 0.99 | 24 → **14** | 6 → **3** | 4 → **1** | 6 → **3** | 2 → **1** |
| 0.995 | 17 → 13 | 3 → **2** | 2 → **1** | 2 → 2 | 2 → **1** |
| 0.999 | 12 → **10** | 2 → 2 | 1 → 1 | 2 → 2 | 1 → 1 |
| 0.9999 | 10 → 10 | 2 → 2 | 1 → 1 | 3 → 3 | 1 → 1 |

`B_single_noisy` and `G_single_clean` confirm exactly one track at every gate under
both versions.

Confirmed tracks **held at the end** of `C_multi_target` at gate 0.99 — the metric
ADR-017 published — 12 → **10**. V0.6's rebuilt tracker reproduces ADR-017's 12
exactly, which is what makes the comparison sound.

On `E_missed_detections` at 0.99, position RMSE after settling falls from **2.7152 m
to 2.0421 m**. Gaps in detection widen a mature track's covariance, so this is the
scenario where the old outbidding cost most.

**Who held the target**, `F_false_alarms` at gate 0.99:

| Version | Identity over the 60 s run |
|---|---|
| V0.6 | track 7, 0.2–19.0 s (181 rows) → track 763, 19.2–55.3 s (354 rows) → track 2264, 56.7–60.0 s |
| V0.7 | **track 7, 0.2–60.0 s (585 rows)** |

Confirmed tracks later deleted on the same run: 5 → 2, and track 7 — the deletion
ADR-017 quoted from `run.log` — is no longer among them.

### Why `ln|S|` is charged per pair

The converted radar covariance has `|R_xy| = r² σ_r² σ_θ²`, so a measurement's own
range enters `S`. Spread in `ln|R|` across each run's measurements:

| Scenario | Range span | Spread |
|---|---|---|
| `G_single_clean` | 352.8–448.1 m | 0.478 |
| `C_multi_target` | 200.1–880.5 m | 2.963 |
| `F_false_alarms` | 0.1–999.8 m | **19.447** |

The gate at 0.9999 is 18.421. Pieces 1 and 2 of this version charged `ln|S|` per track,
as the textbook does for a fixed `R`; the measurement above is why that was corrected
before the tracker used it.

### The forty-field test

A target at 300 m in uniform clutter, four false returns per scan, 600 scans, gate
0.99, seeds 1–40. A field is lost when no single identity holds the target for 55 of
its 59.9 s.

| Cost | Fields lost |
|---|---|
| `nis` (V0.6) | **13 of 40** — seeds 1 3 8 14 20 22 23 24 25 29 31 38 40 |
| `nis + ln\|S\|` (V0.7) | **1 of 40** — seed 38 |

Two earlier versions of this test passed with the fix removed, and were caught by
mutation testing. One field of 120 scans was too short: at gate 0.99 a target's own
detection is rejected about one time in a hundred, so a competitor rarely appears. 600
scans drawn through `std::uniform_real_distribution` did discriminate, but the
standard distributions are implemented differently in libstdc++ and libc++, so the GCC
runner would have tested a different field; with draws taken from `std::mt19937`
directly, that one seed no longer discriminated at all. Counting across forty fields is
what made it a test rather than a coincidence.

### What is left: track existence

Seed 38 loses the target at 30.0 s under **both** costs:

| t | Detection | Track | NIS | `ln\|S\|` | Cost |
|---|---|---|---|---|---|
| 29.7 s | 1485 | 1, confirmed | **13.97** | 5.64 | rejected by the gate (9.21) |
| 29.8 s | 1490 | 1, confirmed | 3.88 | 5.65 | 9.53 |
| 29.8 s | 1490 | 1158, tentative, one scan old | 0.82 | 7.23 | **8.06** |

The rejected detection at 29.7 s initiated track 1158 sitting on the target. After one
0.1 s scan its `ln|S|` penalty is 1.58, under the NIS gap of 3.06, so it wins by either
cost, and by the likelihood it is not wrong. Neither cost represents how much less
likely a one-scan-old track is to exist than one confirmed on hundreds of detections.

### The gate stays at 0.9999

At 0.999, V0.7 confirms exactly the right number of tracks on every scenario except
`F_false_alarms`. Against 0.9999 it gives identical confirmed counts and RMSE on five
scenarios; on F it confirms one fewer false track but initiates 24 more (2395 against
2371); on C it initiates 3 more and adds 0.0076 m of RMSE (2.1906 against 2.1830). That
is not a measured improvement, so the default does not move. See ADR-018.

### SYS-007 — what the new term costs

`C_multi_target`, 601 scans, ten tracks, timed around `process_scan` only. Both
trackers built `RelWithDebInfo`, runs alternated.

| Run | V0.6 median | V0.7 median | V0.6 max | V0.7 max |
|---|---|---|---|---|
| 1 | 13.66 µs | 15.33 µs | 49.89 µs | 81.15 µs |
| 2 | 13.59 µs | 14.89 µs | 144.75 µs | 114.45 µs |
| 3 | 13.36 µs | 14.20 µs | 89.73 µs | 75.98 µs |
| 4 | 13.03 µs | 14.21 µs | 63.21 µs | 58.23 µs |
| 5 | 13.75 µs | 14.37 µs | 115.30 µs | 120.99 µs |
| 6 | 13.08 µs | 14.90 µs | 59.99 µs | 66.68 µs |

Median per scan averaged over six runs: 13.41 µs → 14.65 µs, **+1.24 µs (+9.2%)**, and
higher in 6 of 6 paired runs, so it is a real cost and not noise. It is one 2×2
determinant and one logarithm per pair. Worst scan: **120.99 µs against a 10 ms
budget, an 83× margin. SYS-007 is met.** The maxima are set by scheduler jitter and
say nothing about either version.

### Verification of the verification

| Mutant | Caught by |
|---|---|
| Sentinel reverted to V0.5's formula (Python / C++) | 5 tests / 1 |
| Gate tested on the cost instead of the NIS (Python / C++) | 13 / 8 |
| `ln\|S\|` negated, dropped, halved (Python) | 4, 4, 3 |
| `ln\|S\|` negated (C++), `total_cost` summing the NIS | 6, 3 |
| `ln\|R\|` used for `ln\|S\|` in the filter | 3 |
| `ln\|S\|` halved in the filter | 2 |
| `ln\|S\|` removed from the tracker | the forty-field test, naming 13 seeds |

Two equivalent mutants, recorded rather than counted as gaps. Bounding the sentinel
over inadmissible entries too only enlarges it, and the margin is a lower bound.
Adding a constant to `ln|S|` shifts every same-size assignment equally; only the
exact-value test notices, which is correct, since the accessor is documented as
returning `ln|S|`.

### Known issues carried into V0.8

- **Track existence is not priced.** A rejected target detection seeds a tentative
  track on the target that can win the next detection on genuine geometry. Measured
  above; it is also why the gate stays wide.
- **SYS-012 is Partial.** Continuity and false-track count are still not computed.
- **SYS-014 still fails** through manoeuvres; an IMM is the remedy.

---

## V0.6 — 2026-12-13

**Branch:** `feature/track-management`
**Platform:** DEV-1 unless stated
**What is new:** track confirmation and deletion (SYS-008) and structured logging
(SYS-009). The filter mathematics is unchanged from V0.3 and the association algorithm
from V0.5; V0.6 decides which tracks are worth believing and when one has stopped
being real.

### Test suites

| Suite | Count | Result |
|---|---|---|
| `pytest python/tests` | **546** | all pass |
| `ctest --test-dir build` | **183** | all pass |
| `ruff check` / `ruff format --check` | clean | |

C++ grew by 52 (17 logging, 20 lifecycle, 15 lifecycle-in-the-tracker); Python by 19.

### Requirement verification

| ID | Method | Result |
|---|---|---|
| **SYS-008** | Test | **Pass** — see the lifecycle section below |
| **SYS-009** | Inspection | **Pass** — four named fields, severity threshold, deterministic |
| SYS-003 | Test | **Pass** — `tracks.jsonl` and `run.log` byte-identical across reruns on `F_false_alarms`, which initiates 2371 tracks |
| SYS-005 | Analysis | **Pass** on all seven trackable scenarios |
| SYS-006 | Analysis | **Pass** on all seven, against the *gated* expectation (below) |
| SYS-010 | Demonstration | **Blocked at the time of V0.6** — the account was billing-locked and the engine had never been compiled on Linux. Cleared on 2026-12-13, after this version shipped; see the carried-issues note below |
| SYS-012 | Test | **Partial** — RMSE reported everywhere; continuity and false-track count still absent |
| SYS-014 | Analysis | **Fail** — unchanged from V0.4 |

### Every trackable scenario, scored

Three of these have never had a number against them. `B_single_noisy`,
`E_missed_detections` and `F_false_alarms` could not be tracked before V0.6, because a
tracker that initiates a track per unassociated measurement and never deletes one
cannot process clutter.

| Scenario | initiated | confirmed | scored | position RMSE | velocity RMSE | improvement | mean NIS | expected | deviation | coverage |
|---|---|---|---|---|---|---|---|---|---|---|
| `B_single_noisy` | 300 | 1 | 1 | 1.6762 m | 0.6439 m/s | 4.03x | 1.7865 | 1.9982 | -2.54 s.e. | 97.95% |
| `C_multi_target` | 10 | 10 | 10 | 2.1830 m | 0.7207 m/s | 4.30x | 1.9390 | 1.9982 | -2.24 s.e. | 100.00% |
| `D_crossing` | 2 | 2 | 2 | 1.6927 m | 0.6750 m/s | 4.55x | 1.9628 | 1.9982 | -0.49 s.e. | 100.00% |
| `E_missed_detections` | 1 | 1 | 1 | 2.0115 m | 0.7456 m/s | 3.28x | 1.9233 | 1.9982 | -0.70 s.e. | 100.00% |
| `F_false_alarms` | 2371 | 3 | 1 | 1.5686 m | 0.6208 m/s | 4.52x | 1.9663 | 1.9982 | -0.39 s.e. | 99.50% |
| `G_single_clean` | 1 | 1 | 1 | 1.8072 m | 0.6692 m/s | 3.82x | 1.8723 | 1.9982 | -1.51 s.e. | 100.00% |
| `H_manoeuvring` | 1 | 1 | 1 | 2.1422 m | 1.7119 m/s | 2.56x | 2.0035 | 1.9982 | +0.06 s.e. | 100.00% |

`C`, `D`, `G` and `H` reproduce V0.5 **to the last digit**, which is the regression
check that matters: track management must not change a scenario that has no tracks to
manage.

Two figures in that table deserve reading carefully.

`F_false_alarms` has the *best* position RMSE of any scenario, at 1.5686 m. That is
not a surprise once stated: it runs scenario B's geometry at a detection probability of
1.00, so the filter is fed a real detection in every one of 601 scans with no gaps at
all. The clutter is dealt with by association and the lifecycle, and costs accuracy
nothing. What it costs is 2371 track initiations to produce 3 confirmations.

`H_manoeuvring` is the only scenario whose mean NIS sits *above* its expectation, at
+0.06 s.e. That is the V0.4 result restated: through a turn the innovations are larger
than a constant-velocity model predicts. SYS-006 still passes; SYS-014 is what fails,
and it fails for the same reason.

### The baselines, and what the filter is worth

| Scenario | real returns | false alarms skipped | baseline RMSE | filter RMSE | improvement |
|---|---|---|---|---|---|
| `G_single_clean` | 570 | 0 | 6.8999 m | 1.8072 m | 3.82x |
| `B_single_noisy` | 572 | 303 | 6.7588 m | 1.6762 m | 4.03x |
| `F_false_alarms` | 601 | 2459 | 7.0947 m | 1.5686 m | 4.52x |

The false-alarm column is the difficulty of the scenario, and is reported rather than
silently dropped: on `F`, **four measurements in five correspond to no target at all**.
A baseline quoted without it would make F look as easy as G.

### SYS-008 — the lifecycle, measured

Defaults are M = 3 detections within N = 5 scans to confirm, and K = 4 consecutive
misses to delete.

| Scenario | initiated | confirmed | deleted | of those, never confirmed | held at the end |
|---|---|---|---|---|---|
| `G_single_clean` | 1 | 1 | 0 | 0 | 1 |
| `E_missed_detections` | 1 | 1 | 0 | 0 | 1 |
| `D_crossing` | 2 | 2 | 0 | 0 | 2 |
| `C_multi_target` | 10 | 10 | 0 | 0 | 10 |
| `B_single_noisy` | 300 | 1 | 299 | 299 | 1 |
| `F_false_alarms` | 2371 | 3 | 2368 | 2366 | 3 |

**`F_false_alarms` is the result.** 2371 tracks initiated from 3060 measurements, of
which 2459 were clutter; 3 confirmed. Checked against `measurement_truth.csv`:

| track | span | measurements | of them real |
|---|---|---|---|
| 7 | 0.0 – 60.0 s | 598 | **598** |
| 1275 | 32.3 – 33.1 s | 3 | 0 |
| 2170 | 55.3 – 56.1 s | 4 | 3 |

One track holds the target for the entire run with **no clutter in it at all**, having
taken 598 of the 601 real detections. One false track confirmed out of 2371 initiated.
One brief duplicate.

### SYS-009 — the log

`run.log`, one JSON object per line, schema in
[`conventions.md`](conventions.md) section 6.5. The four fields SYS-009 names, plus the
message; `track_id` is absent rather than zero when a record concerns no track.

The timestamp is **simulation time, never the wall clock**, because SYS-003 requires a
run to reproduce byte for byte and a wall clock breaks that on the second run. Verified
by rerunning `F_false_alarms` and comparing: both `tracks.jsonl` and `run.log` are
byte-identical.

It earned its place on its first real run. Diagnosing why the mean NIS had moved took
one line of it:

```
t=  19.2  track  763  confirmed on 3 detections in 5 scans
t=  19.4  track    7  deleted after confirmation: 4 consecutive misses
```

Three detections that all belonged to track 7. That observation is ADR-017.

### SYS-006 is gate-dependent, and was being judged wrongly

**A validation gate truncates the very distribution SYS-006 measures.** A measurement
is accepted only when its NIS falls below `-2 ln(1 - p)`, so every NIS a gated tracker
records is a sample from below that threshold: the large innovations are not merely
absent from the average, they were *rejected by the mechanism being measured*. A
perfectly consistent filter therefore does not report 2.0.

| gate p | threshold | expected mean | expected variance |
|---|---|---|---|
| 0.99 | 9.2103 | **1.906966** | 3.134472 |
| 0.999 | 13.8155 | 1.986171 | 3.808749 |
| 0.9999 | 18.4207 | 1.998158 | 3.966061 |
| ungated | — | 2.0 | 4.0 |

Demonstrated on `G_single_clean` rather than asserted. The same filter reports a mean
NIS of **1.8717 at p = 0.9999** and **1.7307 at p = 0.99**. Taking the 569 innovations
from the wide-gate run and simply discarding the 7 that exceed the tight gate's
threshold gives **1.7594**. Truncation accounts for almost the whole difference; the
remaining 0.02 is the second-order effect of those rejections actually happening.

The closed forms were verified three independent ways before being relied on — the
by-parts algebra, a forty-million-sample Monte Carlo, and numerical quadrature of the
truncated density — agreeing to five decimals. Quadrature checks the integration;
sampling checks that the integrand is the distribution a gate actually produces.

The variance is smaller too, so the standard error narrows and the nominal figure would
*understate* how far a measured mean has strayed. The gate probability reaches the
scoring tooling from `tracker_config.json`, written by the tracker beside its output,
rather than from a flag the operator has to match by hand.

### The gate sweep — a V0.6 expectation that was wrong

V0.6 was expected to return the gate to the textbook 0.99, since V0.5 had only opened
it to 0.9999 to stop gate rejections becoming permanent duplicate tracks. The
duplicates are indeed cleared now: at 0.99, `G_single_clean` initiates 9 tracks,
deletes 8 and ends with 1.

**Tightening the gate is still worse, monotonically, on every multi-target scenario.**

| gate p | `C_multi_target` held (10 targets) | `D_crossing` (2) | `F_false_alarms` confirmed over the run (1 target) |
|---|---|---|---|
| 0.99 | **12** | 2 | 6 |
| 0.995 | 12 | 2 | 3 |
| 0.999 | 11 | 2 | 2 |
| **0.9999** | **10** | 2 | **3** |

The cause is in the association cost, not the gate or the lifecycle: a rejected
measurement initiates a fresh track whose large covariance gives it a small NIS
whatever its prediction, so it outbids the mature track it was rejected from. Confirmed
by shrinking the initial velocity prior, which shrinks the advantage — on
`F_false_alarms`, 20 m/s gives 6 confirmations, 10 m/s gives 4, 5 m/s gives 3.

Recorded as [ADR-017](design-decisions.md) with the designed fix; the gate stays at
0.9999 and the fix is deferred to its own version.

### Known issues carried into V0.7

- ~~**SYS-010 is Blocked.**~~ **Resolved on 2026-12-13, after V0.6 shipped.** The
  billing block cleared, and the first Ubuntu build of the project failed: GCC's
  `-Wdangling-reference` rejected three lines of the association golden-vector test
  that Clang accepts. Fixed, and run 49099974590 on `develop` is green. **CON-002 is
  verified** and every figure in the V0.6 table above now also holds on ubuntu-26.04 —
  position RMSE, velocity RMSE, mean NIS and all track counts agree to the last
  recorded digit on all seven scenarios. Timing is still DEV-1 only; the runner is
  shared and unpinned. See [`requirements.md`](requirements.md).
- **ADR-017's association defect is unfixed.** Track continuity is imperfect and
  unmeasured.
- **SYS-014 still fails** through manoeuvres; an IMM is the remedy.

---

## V0.5 — 2026-12-12

**Branch:** `feature/data-association`
**Platform:** DEV-1 unless stated
**What is new:** gating and global nearest-neighbour association. The filter
mathematics is unchanged from V0.3; all of V0.5 is deciding which measurement updates
which track.

### Test suites

| Suite | Count | Result |
|---|---|---|
| `pytest python/tests` | **525** | all pass |
| `ctest --test-dir build` | **131** | all pass |
| `ruff check` / `ruff format --check` | clean | |

Python grew by 204, C++ by 45. `SingleTargetTracker` and its 8 tests were removed;
three migrated to the new suite because they assert the tracking cycle rather than
association.

### Requirement verification

| ID | Method | Result |
|---|---|---|
| SYS-003 | Test | **Pass** — `tracks.jsonl` byte-identical across reruns on the 10-target run |
| SYS-005 | Analysis | **Pass** on all four trackable scenarios |
| SYS-006 | Analysis | **Pass** on all four |
| **SYS-007** | Test | **Pass** — worst scan 298.6 µs against a 10 ms budget |
| SYS-014 | Analysis | **Fail** — unchanged from V0.4 |

### The regression check

Before anything else: the multi-target path must reproduce the single-target result,
or the refactor has changed the answer rather than the structure.

| | V0.4 | V0.5 |
|---|---|---|
| `G_single_clean` position RMSE | 1.8072 m | **1.8072 m** |
| `G_single_clean` velocity RMSE | 0.6692 m/s | **0.6692 m/s** |
| `G_single_clean` mean NIS | 1.8717 | **1.8717** |
| `H_manoeuvring` position RMSE | 2.1422 m | **2.1422 m** |
| `H_manoeuvring` mean NIS | 2.0026 | **2.0026** |

Identical to the last digit. The association layer is a no-op on a single-target
scenario, which is exactly what it should be.

### The gate, and why the default is not the textbook value

The first run of the multi-target path on `G_single_clean` produced **three tracks for
one target** and a mean NIS of 1.2175. Not a coding error.

A consistent filter exceeds a gate set at probability `P_G` about `(1 - P_G)` of the
time. With no deletion rule, every such rejection starts a permanent duplicate track.

| `P_G` | Threshold | Expected rejections over 569 updates | Tracks on `G_single_clean` | Mean NIS |
|---|---|---|---|---|
| 0.99 | 9.21 | 5.69 | **3** | 1.2175 |
| 0.999 | 13.82 | 0.569 | 1 | 1.8717 |
| **0.9999** | **18.42** | **0.057** | **1** | **1.8717** |
| 0.99999 | 23.03 | 0.006 | 1 | 1.8717 |

`P_G = 0.9999` is the default, chosen so the expected count stays well below one per
run. The cost is a wider gate admitting more clutter, but V0.5 cannot handle clutter
for the same missing reason, so nothing that exists is traded away. **This is a
mitigation, not a fix**; SYS-008 at V0.6 is what lets the gate be tightened back
toward the 0.99 the literature suggests.

### Accuracy across all four trackable scenarios

`q = 0.5 m²/s³`, gate 0.9999, settling window 5 s.

| | `G_single_clean` | `H_manoeuvring` | `D_crossing` | `C_multi_target` |
|---|---|---|---|---|
| Targets | 1 | 1 (manoeuvring) | 2 | 10 |
| Tracks held | 1 | 1 | 2 | 10 |
| Spurious tracks | 0 | 0 | 0 | 0 |
| Measurements | 570 | 570 | 770 | 5724 |
| Position RMSE | 1.8072 m | 2.1422 m | **1.6927 m** | **2.1830 m** |
| Velocity RMSE | 0.6692 m/s | 1.7119 m/s | **0.6750 m/s** | **0.7207 m/s** |
| Improvement | 3.82× | 2.56× | 4.55× | 4.30× |
| Mean NIS | 1.8717 | 2.0026 | 1.9681 | 1.9396 |
| Inside 95% | 0.9455 | 0.9490 | 0.9544 | 0.9543 |
| SYS-006 | Pass | Pass | Pass | Pass |

Improvement factors are not comparable between scenarios with different geometry; see
the V0.4 note.

### SYS-007 — cycle time for ten simultaneous targets

`C_multi_target`, 601 scans, 10 tracks held throughout. Timed around `process_scan`
only: predict every track, build the gated cost matrix, solve the assignment, update
every paired track. Reading, parsing and writing are excluded.

| Run | Mean | Median | Max |
|---|---|---|---|
| 1 | 12.79 µs | 11.60 µs | 298.56 µs |
| 2 | 13.79 µs | 12.36 µs | 102.60 µs |
| 3 | 13.95 µs | 12.79 µs | 54.54 µs |
| 4 | 12.75 µs | 11.94 µs | 135.78 µs |
| 5 | 11.97 µs | 11.45 µs | 57.36 µs |
| 6 | 14.76 µs | 12.80 µs | 262.62 µs |

**Worst single scan across six runs: 298.6 µs, against a 10 ms budget. A 33× margin.
SYS-007 is met.**

Read as a floor, not a headline. Ten targets with one sensor and no clutter is the
easiest ten-target case there is: gating holds the cost matrix at 10×10 and the
solver's O(n³) has nothing to work on.

### The crossing — what `D_crossing` was written for

The two targets pass at **exactly 0.00 m** separation at t = 20.0 s.

| t (s) | Truth separation |
|---|---|
| 19.0 | 14.14 m |
| 19.5 | 7.07 m |
| 19.7 | 4.24 m |
| 20.0 | **0.00 m** |
| 20.3 | 4.24 m |
| 21.0 | 14.14 m |

**Both tracks hold their original target before and after.** Identity flickers four
times, all inside 19.7–20.1 s, where truth separation is under 4.24 m against a
cross-range measurement sigma of 7.2 m at that range. The information needed to tell
the two apart is not in the measurements there, so no algorithm could do better.

What recovers it is **velocity**. The two tracks' predictions depend on heading, so
after the crossing they diverge and the global solver pairs correctly again. A
position-only tracker would have no way back.

### Verification of the solver

Checked against **brute force** — every permutation, for matrices small enough to
enumerate — on both sides of the language boundary, 80 random cases per side across
both orientations. Exhaustive enumeration establishes that an answer is optimal, where
a second library would establish only that two implementations concur.

#### Mutation testing

Python, against the golden vectors:

| Injected | Result |
|---|---|
| Greedy `argmin` instead of the global solver | **caught**, 35 cases |
| Gate skipped entirely | **caught**, 7 cases |
| Gate comparison `<=` → `<` | escaped, then caught after a boundary case was added |
| Size-derived sentinel → fixed `gate + 1` | escaped, then caught after a real counterexample was added |

C++, same vectors:

| Injected | Result |
|---|---|
| Gate comparison made strict | **caught**, 3 cases |
| Sentinel loses its size scaling | **BUILD FAILED** under `-Werror` |
| Forced pairs no longer discarded | **caught**, 4 cases |
| Dual potentials stop updating | **caught**, 2 cases |

### Defects found and corrected during V0.5

1. **Three tracks for one target**, found by regression rather than by a test. The
   gate default, not the code; see above.
2. **The sentinel justification was wrong, though its conclusion was right.** The
   docstring claimed a fixed constant "would fail by preferring a gated-out pair". A
   hand-built case to provoke that failed to reproduce it, and the argument offered
   next — that any sentinel above the gate suffices, since swapping a sentinel for an
   admissible pair always reduces the total — is also wrong: it compares one position
   at a time where two assignments differ in several at once. Brute force over 4000
   random gated matrices found **111 disagreements**. In the one now kept as the
   golden case `sentinel_pressure`, a sentinel of 10.21 makes the solver abandon a
   track holding an admissible measurement at 8.13, because dropping it buys two
   cheaper pairs elsewhere.
3. **Two wrong test expectations, both mine.** A sentinel test compared a value taken
   from a 1×1 matrix against a requirement about a 5×5 one. A truth-to-track test
   asserted a swapped assignment for numbers where greedy and global in fact agree —
   the implementation was right to disagree with it.
4. **Two orphaned test helpers**, caught by `-Werror` after the single-target tests
   were removed.

### Not yet measured

- **Clutter.** `B_single_noisy`, `E_missed_detections` and `F_false_alarms` remain
  untracked. V0.5 initiates a track per unassociated measurement and never deletes
  one, so a cluttered run grows the track list without bound. The tracker refuses past
  a ceiling and the app warns, rather than producing a plausible-looking answer.
- **SYS-008, SYS-009** — track confirmation, deletion, structured logging. V0.6.
- **Track continuity and false-track count** (the rest of SYS-012). Both need
  deletion before either means anything.
- **SYS-007 under clutter or a second sensor.** Both change the scan size, which is
  what the cost is quadratic in.

---

## V0.4 — 2026-12-11

**Branch:** `feature/manoeuvring-target`
**Commit under test:** `aea7a20`
**Platform:** DEV-1 unless stated
**Scenario under test:** `H_manoeuvring` — scenario G's target, radar, seed, timing and
noise, with two opposing 90 deg turns at 10 deg/s added (15–24 s right, 39–48 s left)
and **nothing else changed**. 570 detections of 601 opportunities (94.8%), no false
alarms. A test asserts H and G agree on seed, timing, start state and sensor, so any
change in the measured error is attributable to the manoeuvre rather than the geometry.

V0.4 answers the question V0.3 recorded as unanswerable: **is `q = 0.5 m²/s³` right?**

### Test suites

| Suite | Count | Time | Result |
|---|---|---|---|
| `pytest python/tests` | **314** | 6.32 s | all pass |
| `ctest --test-dir build` | **86** | 0.78 s | all pass |
| `ruff check` / `ruff format --check` | 47 files | — | clean |

The 86 C++ cases are **unchanged** from V0.3 and pass unchanged. V0.4 touches the
simulator and the analysis tools; the tracking engine is not modified. That the engine
needed no change to run a manoeuvring target is itself a result about the V0.3
interface.

Python grew by 79: 33 in `test_manoeuvre.py`, 18 for the manoeuvre schema and scenario
H in `test_scenario.py`, 14 for estimation consistency in `test_metrics.py`, 13 for
NEES and the chi-squared intervals in `test_kalman.py`, and 1 elsewhere.

### Requirement verification

| ID | Method | Result |
|---|---|---|
| SYS-003 | Test | **Pass** — `measurements.jsonl` and `tracks.jsonl` byte-identical across reruns |
| SYS-005 | Analysis | **Pass** — 2.1422 m position RMSE after settling, 2.56× better than a raw measurement |
| SYS-006 | Analysis | **Pass** — mean NIS 2.0026, 94.90% inside the 95% interval |
| SYS-013 | Test | **Pass** — scheduled coordinated turns, 51 tests |
| SYS-014 | Analysis | **Fail** — mean NEES 9.19 against an expected 4.0 during turns; see below |

SYS-014 is newly written at V0.4 and is recorded as failing. A requirement the system
does not meet is listed as unmet.

### Accuracy (SYS-005)

At `q = 0.5 m²/s³`, settling window 5 s.

| | `G_single_clean` (straight) | `H_manoeuvring` |
|---|---|---|
| Unfiltered measurement RMSE | 6.8999 m | 5.4890 m |
| Position RMSE, whole run | 2.0939 m | 2.3656 m |
| **Position RMSE, after 5 s** | **1.8072 m** | **2.1422 m** |
| **Velocity RMSE, after 5 s** | **0.6692 m/s** | **1.7119 m/s** |
| Max position error after 5 s | 5.1067 m | 6.5918 m |
| Position bias after 5 s | (−0.2973, +0.0024) m | (+0.0242, +0.1196) m |
| Improvement over one measurement | 3.82× | 2.56× |

Three things in that table are worth reading carefully.

**The unfiltered baseline is *lower* on H, not higher.** H's target spends the second
half of the run between 121 m and 191 m from the radar instead of 358–447 m, and
cross-range error is `range × σ_θ`, so its measurements are intrinsically better. The
improvement factors are therefore **not comparable between the two scenarios** — 2.56×
against a better baseline is not necessarily worse filtering than 3.82× against a
worse one. Quoting an improvement factor without its geometry is close to meaningless.

**Velocity RMSE is 2.6× worse on H.** That is the manoeuvre showing up where it should:
a constant-velocity filter asked to follow a turning target is wrong about velocity
first and about position only as a consequence.

**The −0.30 m x bias on G does not appear on H.** The converted-measurement bias
ADR-004 accepts points toward the sensor, and H's trajectory sweeps through a wide
range of bearings, so the bias largely averages out in Cartesian coordinates. It has
not been fixed — it has been hidden by geometry, which is a useful reminder that a
small bias measured on one trajectory says little about another.

### Consistency (SYS-006)

| | `G_single_clean` | `H_manoeuvring` |
|---|---|---|
| Mean NIS (expected 2.0) | 1.8717 | **2.0026** |
| Deviation | −1.53 s.e. | **+0.03 s.e.** |
| Inside the 95% interval | 0.9455 | 0.9490 |
| SYS-006 | Pass | Pass |

### Process noise tuning — the question V0.3 could not answer

V0.3 recorded that NIS was blind to `q` on a non-manoeuvring target: varying `q` over
500× moved the mean from 1.90 to 1.83. With a manoeuvre present the statistic has
leverage.

**Prediction recorded before measuring.** The sustained lateral acceleration of a
coordinated turn is `v·ω` = 8.9443 × 0.1745 = **1.5611 m/s²**, so the obvious estimate
is `q ≈ σ_a² = 2.437 m²/s³`, about five times the V0.3 value.

#### Sweep on `H_manoeuvring`

| q (m²/s³) | Position RMSE | Velocity RMSE | Max error | Mean NIS | Deviation |
|---|---|---|---|---|---|
| 0.10 | 3.3874 m | 2.3288 m/s | 10.2203 m | 2.5178 | +6.18 s.e. |
| 0.25 | 2.5360 m | 1.9422 m/s | 7.7022 m | 2.1428 | +1.70 s.e. |
| 0.40 | 2.2478 m | 1.7790 m/s | — | 2.0391 | +0.47 s.e. |
| **0.50** | **2.1422 m** | **1.7119 m/s** | **6.5918 m** | **2.0026** | **+0.03 s.e.** |
| 0.60 | 2.0698 m | 1.6630 m/s | — | 1.9775 | −0.27 s.e. |
| 0.80 | 1.9792 m | 1.5976 m/s | — | 1.9447 | −0.66 s.e. |
| 1.00 | 1.9272 m | 1.5583 m/s | 5.9690 m | 1.9240 | −0.91 s.e. |
| 2.00 | 1.8531 m | 1.5126 m/s | 5.8430 m | 1.8772 | −1.46 s.e. |
| 2.40 | 1.8521 m | 1.5229 m/s | 5.9564 m | 1.8678 | −1.58 s.e. |
| 4.00 | 1.8811 m | 1.6092 m/s | 6.2958 m | 1.8454 | −1.84 s.e. |
| 10.0 | 2.0191 m | 1.9953 m/s | 6.9205 m | 1.8112 | −2.25 s.e. |
| 20.0 | 2.1703 m | 2.5013 m/s | 7.3235 m | 1.7847 | −2.57 s.e. |

**Mean NIS reaches exactly 2.0 at `q ≈ 0.51 m²/s³`**, by interpolation between the
0.50 and 0.55 rows. Position RMSE is minimised separately, near `q = 2.4`.

**The prediction was wrong by a factor of five.** `σ_a² = 2.44` is the peak
acceleration, but the target turns for only 18 s of 60. Weighting by that 30% duty
cycle gives a mean-square acceleration of **0.731 m²/s³**, within 1.4× of the measured
0.51 and far closer than the peak. The white-noise-acceleration intensity should be
matched to the **mean-square** acceleration over a run, not the peak.

#### Why `q = 0.5` and not `q = 2.4`

Minimum RMSE on H appears to argue for 2.4. Running both candidates on both scenarios
removes the argument.

| q | G position RMSE | H position RMSE | Sum | G NIS dev | H NIS dev |
|---|---|---|---|---|---|
| **0.5** | **1.8072 m** | 2.1422 m | **3.949 m** | −1.53 s.e. | **+0.03 s.e.** |
| 2.4 | 2.1682 m | **1.8521 m** | 4.020 m | −1.83 s.e. | −1.58 s.e. |

`q = 2.4` buys 0.29 m on H and gives back 0.36 m on G, while being less consistent on
both. It is worse on aggregate accuracy *and* less honest. There is no trade to make.

The stronger reason is methodological: **NIS can be computed on real sensor data and
RMSE cannot.** Tuning by RMSE means tuning against ground truth the deployed system
will never have, and a tuning procedure that cannot be repeated on real data is not a
procedure. **`q = 0.5 m²/s³` is retained unchanged** — the V0.3 physical argument is
confirmed, not revised.

### Estimation consistency (SYS-014) — the result that matters

SYS-006 passes everywhere above. A second statistic says the covariance is wrong
anyway.

NIS compares each **innovation** against the size the filter predicted for it, one step
ahead, in measurement space. NEES compares the **estimation error** against `P`, in
state space. A filter that lags a manoeuvring target can keep producing innovations
consistent with `S` while its estimate sits well away from the truth, and only the
second check sees that.

At `q = 0.5`, settling window 5 s, 522 samples:

| Run / phase | Samples | Mean NIS (exp. 2.0) | Mean NEES (exp. 4.0) | Verdict |
|---|---|---|---|---|
| `G_single_clean`, whole | 522 | 1.81 | **1.873** (−17.2 s.e.) | underconfident |
| `H_manoeuvring`, whole | 522 | 1.95 | **5.098** (+8.9 s.e.) | overconfident |
| `H_manoeuvring`, straight (42 s) | 350 | 1.88 | **3.088** (−6.0 s.e.) | underconfident |
| `H_manoeuvring`, turning (18 s) | 172 | **2.09 — passes** | **9.188** (+24.1 s.e.) | **overconfident by 2.3×** |

**SYS-006 passes in both flight phases while the reported covariance is wrong by a
factor of 2.3 during the turns.** The whole-run figure of 5.098 understates it: the run
is 70% straight, and averaging dilutes a serious inconsistency into one that merely
looks poor. The phase split is what makes it visible, which is why the manoeuvre
intervals are now recorded in `run_summary.json`.

#### No single `q` fixes it

Bisecting for the intensity at which each phase reaches NEES = 4.0:

| Phase | q for NEES = 4.0 |
|---|---|
| Straight | **0.280 m²/s³** |
| Turning | **1.170 m²/s³** |
| Ratio | **4.18×** |

Checked at each endpoint:

| Setting | Straight NEES | Turning NEES |
|---|---|---|
| `q = 0.280` (straight-optimal) | 4.000 | **17.332** — 4.3× too confident |
| `q = 1.170` (turn-optimal) | **2.502** — 1.6× too uncertain | 4.000 |

Sweeping further does not help: by `q = 6` both phases are below 4 (underconfident
everywhere) and the turn is never corrected properly.

This is **not a tuning failure.** It is a measured demonstration that a single-model
constant-velocity filter cannot be consistent on a target that both cruises and
manoeuvres, and it is the evidence for a manoeuvre-adaptive filter — an
interacting-multiple-model bank running constant-velocity and coordinated-turn models
together — when one is justified. The coordinated-turn model such a filter needs
already exists in `mstt.sim.motion`.

SYS-014 does not fail the build by default; `--require-sys-014` enforces it. A check
that fails on every run is a check that gets ignored, which is worse than one that is
tracked, so enforcement waits for a filter that can pass.

### Determinism (SYS-003)

| Artifact | Result |
|---|---|
| `measurements.jsonl`, two runs of scenario H | byte-identical |
| `tracks.jsonl`, two runs of the tracker | byte-identical |

SHA-256 of `tracks.jsonl` at `q = 0.5`:
`0633ff9ef20c64c1dafabc1812c916286724182c97e8be3eb0bbff2fa36398b7`

The coordinated-turn transition is exactly the constant-velocity matrix at zero turn
rate — asserted with `array_equal`, not `approx` — so a scenario whose manoeuvre list
happens to be empty produces truth byte-identical to one without the key at all.

Target speed holds to **1.1 × 10⁻⁶ m/s** over 601 steps, the accumulated rounding
expected from repeated matrix application and consistent with the V0.1 drift result.

### Cycle time (not SYS-007)

Five runs on H, 569 updates each, measured around `tracker.process()` only:

| | Mean | Median | Max |
|---|---|---|---|
| Range over 5 runs | 0.54–0.57 µs | 0.46–0.49 µs | 12.96–14.78 µs |

Indistinguishable from V0.3's figures on G, which is expected: a turning target changes
the numbers the filter sees, not how many operations it performs. **This remains a
single-target measurement and is not a SYS-007 result**; SYS-007 is specified for ten
targets and stays `Target` until association and track management exist.

### Defects found and corrected during V0.4

1. **A wrong test expectation, not a wrong model.** A fixed 1e-9 tolerance asserted
   that a turn rate of 1e-6 rad/s should be indistinguishable from straight flight. The
   observed 1e-7 difference is the real turn, not numerical noise. The test now asserts
   the mathematical bound, `2·|ω|·Δt`, which is both correct and a stronger statement.
2. **Dataclass field ordering.** The new `manoeuvre_intervals` field was inserted
   before non-defaulted fields of `RunSummary`, which fails at import rather than at
   use. Caught immediately; moved to the end.
3. **Chi-squared CDF overflow, avoided by analysis rather than by debugging.** The
   exact interval for the time-averaged NEES would be that of `χ²(n·k)/n`, whose series
   term peaks near `e^(n·k/2)` and overflows a double once `n·k` reaches a few hundred.
   The central-limit interval is used instead and is documented as an approximation
   rather than presented as exact.

### Platform caveat — no CI job has run since V0.2

No GitHub Actions job has executed since 2026-09-15. Two distinct faults, diagnosed in
that order:

**1. `startup_failure` (2026-09-15 to 2026-12-12).** The workflow was never loaded, so
no job was created. GitHub recorded these under a synthetic workflow id with an empty
name and the path `BuildFailed`, which is why they never appeared as a failing check
on a pull request and went unnoticed across two releases.

Two candidate causes were tested and eliminated before the real one was found. A
non-ASCII character introduced in V0.3 was the only such character in a file that
previously had none — a fair suspect, and wrong: the corrected file still failed. A
branch carrying the workflow byte-identical to the version that had succeeded fifteen
times also failed, which ruled out the file entirely.

**Cause: the repository was private on a free account**, where Actions minutes are
capped. Making it public resolved this: the workflow now loads and registers under the
real CI workflow with both jobs created and their runner labels resolved.

**2. Jobs created but never started (2026-12-12 onward).** Both jobs now reach the
queue and are abandoned two seconds later with no runner assigned. GitHub's annotation
states the reason:

> The job was not started because your account is locked due to a billing issue.

Public repositories do not consume Actions minutes, but a locked account blocks
Actions regardless of repository visibility. This is an account-level block and no
change to this repository can clear it.

**What this affects.** Nothing measured in this document: every figure was produced on
DEV-1 and is recorded with its platform. What is affected is the **claim that these
results also hold on Ubuntu**. That has not been verified since V0.2, and whether the
suites pass there is genuinely unknown — the V0.3 and V0.4 code has never been
compiled or run on Linux.

### Not yet measured

- **SYS-007** — cycle time for ten targets. Needs association (V0.5) and track
  management (V0.6).
- **SYS-008, SYS-009** — track continuity and false-track rate. Undefined with one
  track and no clutter.
- **SYS-012** — truth-to-track assignment for multi-target scoring. V0.8.
- **Whether an IMM filter would meet SYS-014.** The case for building one is now a
  measurement; its effectiveness is not.
- **Turn rates other than 10 deg/s, and turns at other ranges.** One manoeuvre
  magnitude at one geometry. The 4.18× ratio is a result for this scenario, not a
  general constant.

---

## V0.3 — 2026-12-11

**Branch:** `feature/kalman-filter`
**Platform:** DEV-1 unless stated
**Scenario under test:** `G_single_clean` — one constant-velocity target, one radar at
the site datum, 10 Hz, 2.0 m range noise, 1.0 deg bearing noise, P_d = 0.95, **no false
alarms**, 60 s, seed 20260915. 570 detections of 601 opportunities (94.8%).

### Test suites

| Suite | Platform | Result | Duration |
|---|---|---|---|
| pytest | DEV-1 | 235 passed, 0 failed | 5.90 – 5.96 s over 3 runs |
| ctest | DEV-1 | 86 passed, 0 failed | 0.75 – 0.79 s over 3 runs |

Up from 131 and 10 at V0.2. 104 of the new Python tests and 76 of the new C++ cases
cover the filter, the measurement model, the stream I/O, and the metrics.

### Requirement verification

| ID | Requirement | Method | Result |
|---|---|---|---|
| SYS-005 | Position and velocity estimated with a covariance | Test | **Pass** |
| SYS-006 | NIS consistency, at least 90% inside the 95% bound | Analysis | **Pass** — 94.55% |
| SYS-003 | Bit-identical output for a given configuration | Test | **Pass** — extends to `tracks.jsonl` |

### Accuracy (SYS-005)

Measured by `python -m mstt.analysis.evaluate --run data/runs/G_single_clean`, which
reads `truth.csv` and the `tracks.jsonl` the **C++ engine** wrote. No figure here comes
from the Python reference filter.

| Quantity | Value |
|---|---|
| Unfiltered measurement position RMSE | **6.8999 m** (570 samples, max 22.0595 m) |
| Filter position RMSE, whole run | 2.0939 m (570 samples) |
| Filter position RMSE, after 5 s settling | **1.8072 m** (522 samples) |
| Filter velocity RMSE, whole run | 1.4436 m/s |
| Filter velocity RMSE, after 5 s settling | **0.6692 m/s** |
| Maximum position error after settling | 5.1067 m |
| Position bias after settling | (-0.2973, +0.0024) m |
| **Improvement over a single measurement** | **3.82x** |

The baseline is the point of the table. A position RMSE quoted alone says nothing: on
this geometry a single radar return already locates the target to about 2 m along range
and 7.8 m across it, so 1.8 m could describe a filter that helped or one that did not.
3.82x is what the filter is worth here.

The settling window is stated rather than chosen. A track is initiated with zero
velocity and a 20 m/s prior, so its first few seconds of velocity error reflect the
prior and not the filter; reporting only the whole-run figure would let that transient
dominate, and reporting only the settled figure would hide how long convergence takes.
Both appear.

The -0.30 m bias in x is roughly a sixth of the position RMSE and is consistent in sign
with the converted-measurement bias ADR-004 accepts: a Gaussian in polar coordinates is
not Gaussian in Cartesian ones, and the conversion pulls slightly toward the sensor.
The EKF at V0.9 removes it. It is recorded rather than corrected, because an unexplained
correction is worse than a measured bias.

### Consistency (SYS-006)

| Quantity | Expected | Measured | Standard error | Deviation |
|---|---|---|---|---|
| Mean NIS | 2.0 | 1.8717 | 0.0838 | **-1.53 s.e.** |
| Fraction inside the 95% interval | 0.950 | 0.9455 | 0.0091 | **-0.49 s.e.** |

569 update samples; the init row is excluded because it carries no innovation. The
interval is `[0.050636, 7.377759]`, from the closed-form chi-squared CDF for 2 degrees
of freedom.

A mean of 1.87 against an expected 2.0 looks like a discrepancy and is not: at 1.53
standard errors it is ordinary sampling variation, the same conclusion scenario E's
detection rate reached at V0.2. Standard errors are `sqrt(2k/n)` for the mean of a
chi-squared statistic with k degrees of freedom, and `sqrt(p(1-p)/n)` for the fraction.

### Process noise tuning, and what this scenario cannot tell us

`q` was swept over three orders of magnitude on the same measurement stream. Every row
below is measured.

| q (m²/s³) | Position RMSE after 5 s | Velocity RMSE after 5 s | Mean NIS | Inside 95% |
|---|---|---|---|---|
| 0.01 | 1.1298 m | 0.2729 m/s | 1.8994 | 0.9455 |
| 0.05 | 1.3313 m | 0.3388 m/s | 1.8923 | 0.9508 |
| 0.10 | 1.4611 m | 0.4002 m/s | 1.8879 | 0.9490 |
| 0.25 | 1.6545 m | 0.5284 m/s | 1.8798 | 0.9473 |
| **0.50** | **1.8072 m** | **0.6692 m/s** | **1.8717** | **0.9455** |
| 1.00 | 1.9626 m | 0.8570 m/s | 1.8618 | 0.9420 |
| 2.00 | 2.1242 m | 1.1047 m/s | 1.8501 | 0.9438 |
| 5.00 | 2.3527 m | 1.5515 m/s | 1.8316 | 0.9420 |
| 100 | 3.2631 m | 4.8099 m/s | 1.7223 | — |
| 1000 | 4.1060 m | 11.3302 m/s | 1.5534 | — |
| 10000 | 5.0319 m | 26.2710 m/s | 1.2438 | — |

**Accuracy improves monotonically as `q` falls, and NIS barely moves.** Both facts have
the same cause, and neither is a reason to lower `q`.

Scenario G's target flies an exactly constant-velocity path. There is no unmodelled
acceleration, so the model error `Q` exists to represent is genuinely zero, and any
`q > 0` tells the filter the target manoeuvres when it does not. Choosing `q` by RMSE
on this scenario would be fitting the tuning to the absence of the phenomenon it models.

NIS cannot arbitrate, and the reason is quantitative:

| q (m²/s³) | Q's position variance over one 0.1 s step | As a fraction of R's range variance |
|---|---|---|
| 0.01 | 0.000003 m² | 0.0001% |
| 0.50 | 0.000167 m² | 0.0042% |
| 5.00 | 0.001667 m² | 0.0417% |
| 1000 | 0.333333 m² | 8.3333% |

`R` here is 4 m² along range and 60.9235 m² across it at 447 m. At any sane `q`, `Q`
contributes a ten-thousandth of `S`, so the NIS statistic is a measurement of `R` and
the measurement model and is nearly blind to `q`. It does respond eventually — the mean
falls to 1.24 at `q = 10000` — which confirms the statistic works and simply has no
leverage in the range that matters. Note the direction: on a non-manoeuvring target a
larger `q` makes the filter *under*confident, so NIS falls. It never rises, which means
this scenario could not detect an overconfident filter either.

**`q = 0.5 m²/s³` is the V0.3 default**, chosen on physical grounds rather than from
this table: it corresponds to roughly 0.7 m/s² of one-sigma unmodelled acceleration over
a one-second correlation time, which is modest for a small drone in light wind. The
measured cost of that choice on a target that never manoeuvres is 0.68 m of position
RMSE against `q = 0.01`. That cost is recorded, not removed.

Tuning `q` properly needs a manoeuvring scenario, which is V0.4 work. This is a
limitation of the verification, not of the filter, and it is also written into
[`requirements.md`](requirements.md).

### Cross-language agreement (ADR-008)

The Python reference and the C++ engine were run over the same 570 measurements and
compared estimate by estimate:

| Quantity | Maximum difference | File's rounding resolution |
|---|---|---|
| State | 5.000e-07 | 1e-6 |
| Covariance | 4.996e-10 | 1e-9 |
| NIS | 4.996e-10 | 1e-9 |

Each maximum is exactly half the resolution at which the file is written, which is the
largest difference rounding can produce. The two implementations therefore agree to the
full precision `tracks.jsonl` records, and the residual is the file format rather than
the code.

The committed golden vectors assert the same agreement at 1e-12 over 73 steps, in both
directions, and run in CI.

### Determinism (SYS-003)

`tracks.jsonl` regenerated twice from the same input and compared byte for byte:

```
$ cmp a.jsonl b.jsonl
(no output — files identical)

SHA-256: 82bce79df56d07c11a1ba0d03c1d88ebb157ec82e2628883b33907bc686f2f39
```

### Cycle time (not SYS-007)

| Quantity | Value over 5 runs |
|---|---|
| Median | 0.46 – 0.49 us |
| Mean | 0.56 – 0.65 us |
| Maximum | 13.6 – 61.6 us |

Measured on DEV-1 with `RelWithDebInfo`, timing only `SingleTargetTracker::process` —
reading, parsing and writing excluded, because ADR-005 makes the file transport an
adapter and SYS-007 is about the filter's cycle.

**This is not a SYS-007 result and SYS-007 remains a `Target`.** That requirement
specifies ten simultaneous targets, which needs the data association and track
management of V0.5 and V0.6. One target is not a tenth of the work: association is
quadratic in the number of track/measurement pairs, and it is the part that will
dominate. The figure above is a floor, recorded so the later measurement has something
to be compared against.

The maximum varies by a factor of four between runs and is scheduler noise on a shared
desktop, not a property of the filter. The median is the figure to read.

### Mutation testing

The verification was itself tested, by injecting defects and confirming they fail.

| Injected defect | Caught by |
|---|---|
| Q's position term `dt³/3` → `dt³/4` (Python) | Golden vectors |
| Q dropped from predict (Python) | Golden vectors |
| Q's position/velocity coupling zeroed (Python) | Golden vectors |
| Conversion Jacobian sign flipped (Python) | Golden vectors |
| R rotation skipped entirely (Python) | Golden vectors |
| Conversion Jacobian sign flipped (C++) | Golden vectors |
| Q's position term `dt³/3` → `dt³/4` (C++) | Golden vectors |
| Q dropped from predict (C++) | **Compiler** — unused variable under `-Werror` |
| R rotation skipped (C++) | **Compiler** — unused variable under `-Werror` |
| Joseph form → short form (Python) | **Nothing.** See below |

The last row is the useful one. The two forms are algebraically identical at the optimal
gain, so every golden vector is unchanged to 1e-12 and the whole cross-language check
passes. The reason to prefer the Joseph form is numerical, not algebraic, so it is
verified instead by asserting that P stays exactly symmetric and positive definite
across 2000 predict/update cycles. A verification suite that could not distinguish them
would have been a quiet gap had it not been looked for.

### Defects found and corrected during V0.3

1. **`EXPECT_TRUE(cov.topLeftCorner<2, 2>().isApprox(...))` would not compile.** The
   preprocessor splits macro arguments on commas and does not parse template argument
   lists, so it saw two arguments. Extracted to a local.
2. **A test asserted NIS = 4.0** for an innovation of 8 with S = 32. The correct value
   is 64/32 = 2. The expectation was wrong, not the filter.
3. **The CSV fixture reader threw "no column named value"** on a file whose header
   plainly had one. Python's `csv` module writes CRLF terminators, which RFC 4180
   specifies, while `std::getline` splits on LF and leaves the CR on the final field —
   so the header's last column was `value\r`. A positional reader never noticed because
   `std::stod` stops at the CR. The reader now strips it.
4. **nlohmann/json would have silently swapped every measurement's values.** Its default
   `json` type stores objects in a `std::map` and returns keys alphabetically, so
   `{"range_m", "bearing_rad"}` comes back as `{"bearing_rad", "range_m"}` — pairing 4 m²
   of range variance with a bearing in radians on every line of the file. The result is
   still a symmetric positive-definite matrix, so nothing would have failed: the filter
   would have run and the track would have been meaningless. Caught by reasoning about
   the library's documented behaviour before the first run rather than by a test, then
   pinned by one. The engine parses with `nlohmann::ordered_json` and checks the order
   again at the measurement model.

### Not yet measured

- **SYS-007** (10 ms update cycle for 10 targets) — needs V0.5 association and V0.6
  track management. Remains `Target`. The single-target floor above is not a substitute.
- **SYS-008, SYS-009, SYS-011, SYS-012** — unchanged; the components do not exist.
- **Track continuity and false-track count** — undefined with one track and no clutter.
- **`q` against a manoeuvring target** — V0.4.
- **CPU and memory utilization** — not instrumented.

---

## V0.2 — 2026-09-15

**Branch:** `feature/radar-simulator`
**Platform:** DEV-1 unless stated

### Unit tests

| Platform | Result | Duration |
|---|---|---|
| DEV-1 | 125 passed, 0 failed | 3.36 - 3.62 s over 3 runs |

Duration grew from 0.2 s to 3.4 s because the statistical tests draw tens of
thousands of samples each. That is the price of checking a stochastic model against
its configuration rather than only checking that it runs.

### Requirement verification

| ID | Requirement | Method | Result |
|---|---|---|---|
| SYS-004 | Radar model with configurable noise, detection probability, and false-alarm rate | Test | **Pass** |
| SYS-003 | Bit-identical output for a given configuration and seed | Test | **Pass** — still holds with randomness in the pipeline |

### Sensor model verified end to end

Residuals recovered from the written artifacts of Scenario B -- not from the
generator in memory -- by joining `measurements.jsonl` to `truth.csv` through
`measurement_truth.csv`. This checks the whole path including serialization
precision, not just the noise draw.

| Quantity | Configured | Measured | Standard error | Deviation |
|---|---|---|---|---|
| Range error mean | 0.0 m | +0.0402 m | 0.0836 m | 0.48 s.e. |
| Range error sigma | 2.0 m | 1.9244 m | 0.0591 m | -1.28 s.e. |
| Bearing error mean | 0.0 deg | +0.0665 deg | 0.0418 deg | 1.59 s.e. |
| Bearing error sigma | 1.0 deg | 0.9491 deg | 0.0296 deg | -1.72 s.e. |

Sample size 572 detections. Standard errors are `sigma/sqrt(n)` for the mean and
`sigma/sqrt(2n)` for the standard deviation. Every deviation falls within two
standard errors, which is what a correctly implemented model should produce.

### Scenario runs

All three scenarios: 60 s duration, 0.1 s timestep, 601 timesteps, radar at 10 Hz,
seed 20260915, maximum range 1000 m.

| Scenario | Configured P_d | Scans | Detections | Missed | False alarms | Total measurements | Measured rate |
|---|---|---|---|---|---|---|---|
| B_single_noisy | 0.95 | 601 | 572 | 29 | 303 | 875 | 0.9517 |
| E_missed_detections | 0.60 | 601 | 347 | 254 | 0 | 347 | 0.5774 |
| F_false_alarms | 1.00 | 601 | 601 | 0 | 2459 | 3060 | 1.0000 |

Rates against configuration, with binomial standard error `sqrt(p(1-p)/n)` for
detection and Poisson standard error `sqrt(lambda*n)` for false alarm counts:

| Scenario | Quantity | Expected | Measured | Deviation |
|---|---|---|---|---|
| B | detection rate | 0.950 | 0.9517 | 0.20 s.e. |
| B | false alarms | 301 | 303 | 0.14 s.e. |
| E | detection rate | 0.600 | 0.5774 | -1.13 s.e. |
| F | false alarms | 2404 | 2459 | 1.12 s.e. |

Scenario E's 57.7% differs from its configured 60% by 2.3 percentage points, which
looks like a discrepancy and is not: at 1.13 standard errors it is ordinary sampling
variation. Eyeballing a rate without computing its standard error is how a correct
model gets "fixed" into an incorrect one.

### Defects found and corrected during V0.2

Both were found by inspecting output rather than by a failing test, which is why
plotting a run is treated as instrumentation rather than decoration.

1. **Degenerate geometry.** Scenarios B, E and F originally started the target at the
   origin, which is where the radar sat. Bearing is undefined at zero range, and the
   first measurement of Scenario B read 0.89 m at a meaningless bearing. Trajectories
   were moved to hold the target between roughly 358 m and 447 m from the sensor, and
   a test now asserts that clearance.
2. **Clutter scattered outside the region of interest.** Maximum range was 5000 m
   while the target never exceeded 447 m, so false alarms spread across a disc the
   target never visited and data association would have been trivially easy. Scenario
   F would have produced a reassuring V0.5 result while testing nothing. Maximum range
   is now 1000 m.

### Not yet measured

- **SYS-005, SYS-006, SYS-007, SYS-012** — no tracker exists. Unchanged from V0.1.
- Position and velocity RMSE cannot be computed without an estimator to evaluate.

---

## V0.1 — 2026-09-15

**Commit under test:** `3db8640` (merged to `develop` as `9291fd1`)
**CI run:** [34915031256](https://github.com/tomas-mhareb/multi-sensor-target-tracker/actions/runs/34915031256)

### Unit tests

| Platform | Result | Duration |
|---|---|---|
| DEV-1 | 55 passed, 0 failed | 0.22 – 0.37 s over 3 runs |
| CI-1 | 55 passed, 0 failed | 0.32 s |

Identical test counts and outcomes on both platforms. Static analysis
(`ruff check`) and formatting (`ruff format --check`) pass on both, with zero
workflow annotations.

### Requirement verification

| ID | Requirement | Method | Result |
|---|---|---|---|
| SYS-001 | Scenarios defined by external configuration | Test | **Pass** |
| SYS-002 | At least 10 simultaneous targets | Test | **Pass** — Scenario C runs 10 targets over 601 timesteps, 6010 truth rows |
| SYS-003 | Bit-identical output for a given configuration | Test | **Pass** — see below |
| SYS-010 | CI builds and tests on Ubuntu per push and PR | Demonstration | **Pass** — run 34915031256, 23 s |

### Determinism (SYS-003)

Scenario A executed twice into separate output directories and compared byte for byte:

```
$ cmp data/runs/A_single_cv/truth.csv /tmp/mstt_rerun/truth.csv
(no output — files identical)

SHA-256: 75f57a5db285183e...
```

### Numerical verification

Scenario A places one target at the origin travelling at (8.0, 4.0) m/s for 60 s.
Closed-form endpoint: `x = 8.0 * 60 = 480 m`, `y = 4.0 * 60 = 240 m`.

| Quantity | Expected | Produced |
|---|---|---|
| Final `t_s` | 60.000000 | `60.000000` |
| Final `x_m` | 480.000000 | `480.000000` |
| Final `y_m` | 240.000000 | `240.000000` |
| Truth rows | 601 | 601 |

### Floating-point drift from stepwise propagation

The simulator advances state by applying the transition matrix once per timestep,
rather than propagating from the initial state by total elapsed time. Stepwise
propagation is required for the manoeuvring targets planned in later releases, but
it accumulates rounding error. Measured over Scenario A's 600 steps:

| Quantity | Value |
|---|---|
| Stepwise result | `480.00000000000466 m` |
| Closed-form result | `480.0 m` |
| Drift in x | `4.661e-12 m` |
| Drift in y | `2.331e-12 m` |
| Output resolution | `1e-6 m` |
| Drift as a fraction of resolution | `4.66e-06` |

The drift is roughly five orders of magnitude below the output format's resolution,
which is why it rounds away entirely and does not threaten SYS-003. It grows with
step count, so this figure should be re-measured if run durations increase
substantially.

### Not yet measured

- **SYS-007** (10 ms update cycle for 10 targets) — no tracker exists. Remains `Target`.
- **SYS-006** (NIS filter consistency) — no filter exists.
- Position RMSE, velocity RMSE, track continuity, false-track count (SYS-012) — no
  tracks exist. These require V0.3 at the earliest.
- CPU and memory utilization — not instrumented.

### Environment caveat

The development virtual environment links against the Homebrew Python framework,
so a `brew upgrade` changes the interpreter underneath it (3.13.7 to 3.13.15 was
observed during V0.1 setup). This affects reproducibility on DEV-1 only; CI-1 pins
its interpreter through `actions/setup-python`. The Docker environment planned for
V0.8 removes the discrepancy.
