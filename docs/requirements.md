# System Requirements

## Purpose

This document defines what the system shall do, in a form that can be verified.
Every requirement has a unique identifier, a single testable statement, a
verification method, and the version in which it is first satisfied.

Requirements are traced to the tests that verify them in
[Section 5](#5-traceability). A requirement with no linked verification is not
considered satisfied, regardless of whether the code appears to work.

## 1. How to read a requirement

| Field | Meaning |
|---|---|
| **ID** | `SYS-nnn` system requirement, `CON-nnn` constraint. Identifiers are permanent and are never reused |
| **Requirement** | One testable statement using "shall". One requirement per statement — no "and" that hides two obligations |
| **Verify** | How satisfaction is demonstrated (see below) |
| **Version** | The release in which this requirement is first met |
| **Status** | `Open` / `Met` / `Target`. **`Target` means the value is a goal that has not yet been measured** |

### Verification methods

| Method | Definition |
|---|---|
| **Test** | Execute the system with controlled inputs and compare outputs against expected values |
| **Analysis** | Establish satisfaction by computation or statistical argument over collected data |
| **Demonstration** | Observe the system performing the function under representative conditions |
| **Inspection** | Examine the artifact — source, configuration, or documentation — without executing it |

## 2. Constraints

| ID | Constraint | Verify |
|---|---|---|
| **CON-001** | The system shall be limited to detection, tracking, and estimation. It shall not implement weapon control, fire control, guidance, interception, or engagement functions. | Inspection |
| **CON-002** | The system shall build and execute on Ubuntu Linux. | Demonstration |
| **CON-003** | The tracking engine shall be implemented in C++17 or later. | Inspection |
| **CON-004** | All sensor data shall originate from simulation or from recorded civilian footage. The system shall not require a physically transmitting radar. | Inspection |

## 3. Functional requirements

| ID | Requirement | Verify | Version | Status |
|---|---|---|---|---|
| **SYS-001** | The system shall define simulation scenarios via an external configuration file specifying targets, sensors, duration, and timestep. | Test | 0.1 | Met |
| **SYS-002** | The simulator shall generate ground-truth trajectories for at least 10 simultaneous targets. | Test | 0.1 | Met |
| **SYS-013** | The simulator shall generate manoeuvring target trajectories with a configurable, scheduled turn rate. | Test | 0.4 | Met |
| **SYS-003** | The simulator shall produce bit-identical output for a given configuration and random seed, on a given platform. | Test | 0.1 | Met |
| **SYS-004** | The radar model shall generate range and bearing measurements with configurable Gaussian noise, detection probability, and false-alarm rate. | Test | 0.2 | Met |
| **SYS-005** | The tracker shall estimate target position and velocity together with an associated covariance matrix. | Test | 0.3 | Met |
| **SYS-008** | The track manager shall confirm a track after M detections within N scans, and delete a track after K consecutive missed detections, where M, N, and K are configurable. | Test | 0.6 | Met |
| **SYS-009** | The system shall emit structured log records containing timestamp, component, severity, and optional track identifier, filtered by a configurable severity threshold. | Inspection | 0.6 | Met |
| **SYS-011** | The system shall fuse measurements from at least two sensor types having different measurement models into a common track state. | Test | 0.9 | Met |
| **SYS-012** | The system shall report position RMSE, velocity RMSE, track continuity, and false-track count for each scenario run. | Test | 0.8 | Met |
| **SYS-016** | The system shall report, for each scenario run, each target's time from first detection to confirmation, the count of targets never confirmed, the share of measurements associated (overall and to the correct target), the 95th-percentile update-cycle time, and the processor time needed per second of simulated time. | Test | 1.0 | Met |
| **SYS-015** | The system shall detect drones in recorded civilian video, write each detection as a camera measurement in the schema of `conventions.md` section 6.2, and report its detection rate, false-alarm rate and column noise on clips not used to tune it. | Test | 0.10 | Met |

### Note on SYS-006 and SYS-014

**SYS-006 is necessary and not sufficient, and V0.4 measured by how much.**

SYS-006 checks the *innovation*: was each one-step prediction as wrong as the filter
expected, in measurement space? SYS-014 checks the *estimate*: is the state as wrong as
`P` claims, in state space? A filter that lags a manoeuvring target keeps producing
innovations consistent with `S` while sitting well away from the truth, and only the
second check sees it. On `H_manoeuvring`, during the turns:

| Statistic | Expected | Measured | Verdict |
|---|---|---|---|
| NIS | 2.0 | 2.09 (+0.6 s.e.) | consistent — SYS-006 **passes** |
| NEES | 4.0 | 9.19 (+24.1 s.e.) | **overconfident by 2.3×** |

SYS-014 is therefore `Open`, and will stay open while the filter carries a single
motion model. No value of `q` satisfies it: the straight legs reach NEES = 4 at
`q = 0.280 m²/s³` and the turns at `q = 1.170`, a factor of **4.18** apart. That is a
measured property of a constant-velocity filter on a manoeuvring target, not a tuning
error, and it is the evidence for a manoeuvre-adaptive filter when one is justified.
See ADR-014.

SYS-014 needs ground truth, so unlike SYS-006 it can only ever be verified in
simulation. That is why SYS-006 is written around NIS and why both exist.

### Note on SYS-007 and what it is measured over

SYS-007 is met with a 33x margin, and the unit matters. The figure is the time to
complete **one scan**: predict every track, build the gated cost matrix, solve the
assignment, and update every paired track. Dividing by the measurement count would
report the cost of a track rather than of a cycle, and association is quadratic in a
scan's size, so the two diverge exactly where the requirement is interesting.

The margin should be read as a floor rather than a headline. Ten targets with one
sensor and no clutter is the easiest ten-target case there is: gating keeps the cost
matrix at 10x10, and the Hungarian solver's O(n^3) has nothing to work on. Clutter
multiplies the column count, and V0.9's second sensor doubles the scan rate. The
figure will be re-measured when either exists.

### Note on tuning the process noise

V0.3 could not validate `q = 0.5 m²/s³`, because `G_single_clean`'s target flies an
exactly constant-velocity path: with no unmodelled acceleration there is nothing for
`Q` to represent, its contribution to the innovation covariance is **0.004% of the
measurement covariance**, and NIS is nearly blind to `q`. Varying `q` over a factor of
500 moved the mean NIS from 1.90 to 1.83 while position RMSE changed by a factor of
two.

`H_manoeuvring` supplies the missing model error, and NIS then has leverage: the same
statistic runs from 2.52 to 1.78 across the sweep and selects `q ≈ 0.51`. The V0.3
value is confirmed unchanged. See ADR-014 and [`test-results.md`](test-results.md).

### Note on SYS-003

Bit-identity is a within-platform property. Values derived from transcendental
functions can differ in their last place between C library implementations -- Apple's
libm and glibc disagree by one unit in the last place on `hypot`, observed during V0.3
-- and IEEE-754 does not require otherwise.

This does not weaken the requirement in practice. Run artifacts are written at six and
seven decimal places, far coarser than the difference, so `truth.csv` and
`measurements.jsonl` compare byte for byte across platforms. Only full-precision
17-digit output, such as the cross-language golden vectors, exposes it, and that
comparison is made numerically with a tolerance instead. See ADR-008.

## 4. Performance requirements

Values in this section are **targets** until measured on the reference platform and
recorded in [`test-results.md`](test-results.md). An unmeasured target is never
reported as a result.

| ID | Requirement | Verify | Version | Status |
|---|---|---|---|---|
| **SYS-006** | The tracker's filter shall pass a normalized innovation squared (NIS) consistency check, with at least 90% of samples falling inside the 95% chi-squared confidence bound. | Analysis | 0.3 | Met |
| **SYS-014** | The tracker's estimation error shall be consistent with its reported covariance: the time-averaged normalized estimation error squared (NEES) shall fall inside the 95% interval about the state dimension, in every flight phase separately. | Analysis | 0.4 | **Open** |
| **SYS-007** | The tracker shall complete one update cycle for 10 simultaneous targets within 10 ms on the reference platform. | Test | 0.5 | Met |
| **SYS-010** | The build pipeline shall compile the project and execute all unit tests on Ubuntu for every push and pull request. | Demonstration | 0.1 | Met |

### Reference platform

Characterized as DEV-1 in [`test-results.md`](test-results.md). Performance figures
are measured on DEV-1 only; the CI runner is shared and unpinned, and is therefore
not a valid platform for timing claims.

## 5. Traceability

Each requirement links to the test that verifies it. Populated as tests are written;
empty cells are honest indications of unverified requirements, not oversights to hide.

| Requirement | Verified by | Result |
|---|---|---|
| SYS-001 | `test_scenario.py::test_shipped_scenario_a_loads`<br>`test_scenario.py::test_build_world_uses_configured_timing`<br>`test_scenario.py::test_unknown_top_level_key_rejected` | Pass |
| SYS-002 | `test_world.py::test_supports_at_least_ten_simultaneous_targets`<br>`test_scenario.py::test_scenario_c_has_ten_targets` | Pass |
| SYS-003 | `test_truth_csv.py::test_output_is_bit_identical_across_runs`<br>`test_world.py::test_timestamps_are_exact_multiples_of_the_timestep`<br>`test_generate.py::test_run_is_bit_identical_for_the_same_seed` | Pass |
| SYS-004 | `test_radar.py` (29 tests)<br>`test_generate.py::test_scenario_e_detection_rate_is_consistent_with_its_configuration` | Pass |
| SYS-005 | `test_kalman.py` (42 tests)<br>`test_radar_model.py` (24 tests)<br>`test_kalman_golden_vectors.py` (8 tests)<br>`test_kalman_filter.cpp` (31 cases)<br>`test_radar_measurement_model.cpp` (16 cases)<br>`test_kalman_golden_vectors.cpp` (6 cases)<br>`test_metrics.py::test_evaluate_run_reads_everything_from_disk` | Pass |
| SYS-006 | `test_kalman.py::test_nis_averages_two_when_the_filter_matches_the_truth_model`<br>`test_kalman.py::test_an_underestimated_process_noise_shows_up_as_an_inflated_nis`<br>`test_metrics.py::test_sys_006_passes_at_the_threshold_and_fails_below_it`<br>`mstt.analysis.evaluate` on `G_single_clean` | Pass — 94.55% inside, see [`test-results.md`](test-results.md) |
| SYS-007 | `C_multi_target` end to end, 601 scans with 10 tracks held, timed around `process_scan` on DEV-1 | Pass — at V1.0, over 20 seeds: worst cycle 149 us with 10 targets, and 522 us in any scenario, a 19x margin on the 10 ms budget (`mstt.analysis.benchmark`, `timing.json`). At V0.5: worst scan 298.6 us |
| SYS-008 | `test_track_lifecycle.cpp` (20 cases, incl. exhaustive over all 4095 hit/miss sequences to twelve scans)<br>`test_multi_target_tracker.cpp` lifecycle block (15 cases)<br>`F_false_alarms` end to end: 2371 initiated, 2368 deleted, 3 confirmed | Pass — see [`test-results.md`](test-results.md) |
| SYS-009 | `test_logging.cpp` (17 cases)<br>`run.log` from every scenario, schema in [`conventions.md`](conventions.md) section 6.5 | Pass — four named fields, `--log-level` threshold, byte-identical across reruns |
| SYS-010 | `.github/workflows/ci.yml`, run 49099974590 on `develop`; at V0.9, run 49200204864; at V0.10, run 49211584204 | Pass — latest, run 49225423498 at `01284d5` (V1.0 in progress): 1069 Python cases in the Docker job (1062 in the Python job, which skips the 7 that need the compiled tracker) and 249 C++ cases on ubuntu-26.04 (at V0.10: 1018 and 241), the detector tests running with OpenCV in both, all eight scenarios end to end, three of them over UDP, in release, sanitizer and Docker builds. See below. |
| SYS-011 | `test_camera_fusion.cpp` (11 cases): a radar-started track updated by camera columns, exactly as the extended update; the 1-dof gate; visibility; ln\|S\| in camera space; no initiation or lifecycle change<br>`test_camera_golden_vectors.cpp` / `test_camera_golden_vectors.py`: radar and camera interleaved on one filter, C++ == Python to 1e-12<br>`I_radar_camera` end to end in CI<br>`mstt.analysis.fusion_study`, 40 paired seeds | Pass — one track state updated by a radar (polar, converted) and a camera (pixel column, extended); position RMSE 0.743 ± 0.012 of radar-only, better on 40 of 40 seeds. See [`test-results.md`](test-results.md) |
| SYS-016 | `test_association_metrics.py` (8 tests, hand-built runs)<br>`test_metrics.py` latency and association in `evaluate_run` and the report (2 tests)<br>`test_run_timing.cpp` (8 cases: exact nearest-rank percentiles, p95 apart from max, null when unknown)<br>`metrics.json` and `timing.json` asserted for all eight scenarios in CI's end-to-end loop | Pass — reported for every run; benchmarked over 8 scenarios × 20 seeds: no target missed in 360 target-runs, 0.20-0.34 s to confirm, 10 targets at 0.218% of one core in real time on DEV-1. See [`test-results.md`](test-results.md) |
| SYS-012 | `test_continuity.py` (20 tests)<br>`test_metrics.py` continuity in `evaluate_run` (4 tests)<br>`metrics.json` asserted for all seven scenarios in CI's end-to-end loop | Pass — position RMSE, velocity RMSE, track continuity and false-track count reported for every run; see below |
| SYS-013 | `test_manoeuvre.py` (33 tests)<br>`test_scenario.py` manoeuvre schema and scenario H (18 tests) | Pass |
| SYS-014 | `test_metrics.py` estimation consistency (14 tests)<br>`test_kalman.py` NEES and chi-squared intervals (13 tests)<br>`mstt.analysis.evaluate --require-sys-014` | **Fail** — measured and recorded; see [`test-results.md`](test-results.md) |
| SYS-015 | `test_cv_detector.py`, `test_cv_labels.py`, `test_cv_noise.py`, `test_cv_score.py`, `test_cv_measure.py` (synthetic frames and series with known answers)<br>`mstt.cv.score` on held-out clips 058-114, once, at a frozen commit | Pass — measured, with no threshold set in advance: 91.5% detected, 0.72 false alarms a frame, column noise 0.284 ± 0.016 px on held-out clips; detection depends on the scene (58.0% on development clips). See [`test-results.md`](test-results.md) |

### Note on SYS-010 — blocked for three months, and what the first Linux build found

**History, because the status has been wrong in both directions.** SYS-010 was marked
Met from V0.1 on the strength of the workflow file existing, which confused *having a
pipeline* with *the pipeline running*. V0.6 corrected that to **Blocked**: every job
since 2026-09-15 had been abandoned by GitHub within two seconds with *"The job was not
started because your account is locked due to a billing issue."*

On 2026-12-13 the account block cleared and jobs began to be allocated runners again.
**The first run to reach a compiler failed**, and the failure was in this repository
rather than in the account:

```
test_association_golden_vectors.cpp:103:28: error: possibly dangling reference to a
temporary [-Werror=dangling-reference]
```

Three lines, bound since V0.5, that bind `CsvTable::text`'s result to a named
reference. The reference does not dangle — the table is a function-local static that
outlives every caller — but GCC 13 cannot prove the returned reference aliases the row
rather than the temporary `std::string` the `"case"` literal materialises, and Clang
has no equivalent warning. **Three months of macOS-only builds hid a defect that the
very first Ubuntu build caught in 54 seconds**, which is the argument for CON-002 made
better than any note could make it.

Fixed by returning by value; run 49099974590 on `develop` is green. SYS-010 is now
**Met**, on the basis of a run rather than a file.

**What the green run verifies.** 546 Python and 183 C++ cases on ubuntu-26.04 with
GCC and Python 3.13.18, then all seven trackable scenarios simulated, tracked and
scored end to end. **CON-002 is verified for the first time**: the engine builds and
executes on Ubuntu Linux.

**And the results agree exactly.** Position RMSE, velocity RMSE, mean NIS and every
track count match the DEV-1 figures in [`test-results.md`](test-results.md) to the last
recorded digit on all seven scenarios — `G_single_clean` 1.8072 m, 0.6692 m/s, NIS
1.8723 at −1.51 s.e.; `F_false_alarms` 2371 initiated, 3 confirmed, 1 scored. SYS-003
required determinism across reruns and that was verified at V0.6; this is the stronger
property of determinism across platforms and compilers, which had never been tested.

**What it still does not verify.** Timing. The runner is shared and unpinned, so
SYS-007's margin remains a DEV-1 measurement only.

### Note on SYS-012 — met at V0.8, from measurement provenance

Every scored run now reports, per target, **coverage**, **identity switches** and
**continuity**, and per confirmed track whether it was **false** or **redundant**
([ADR-019](design-decisions.md)). Which target a track was following is read from the
measurements it consumed, joined to the simulator's evaluation key -- exact, with no
distance threshold, and for that reason simulation-only.

At the shipped gate, across all seven scenarios: **no false tracks** -- F's one false
track at 0.9999 disappears at 0.999 ([ADR-020](design-decisions.md)); one redundant
track, a brief duplicate on `F_false_alarms`; worst continuity from 0.9896
(`D_crossing`) to 0.9965.

**Two readings this replaces.** V0.6's "confirmed tracks with no target left" was never
a false-track count: on `F_false_alarms` its two tracks were one false and one
duplicate, which only provenance can tell apart. And V0.5's description of the
crossing -- identity flickering "only inside the 0.4 s window" under 7.2 m -- came from
distance; provenance measures four single-detection exchanges over 1.4 s at 1.4 to
11.3 m, each target ending on the identity it started with.

**The remaining weakness is named, not hidden.** A rejected target detection seeds a
tentative track on the target that can win the next detection on genuine geometry,
because nothing prices how unlikely a one-scan-old track is to exist. It is why the
gate stops at 0.999: at 0.99, over forty clutter fields, identity switches rise from 2
to 52.
