# Test plan

How every requirement in [`requirements.md`](requirements.md) is verified: by which
test, at which level, and against what pass criterion. Results live in
[`test-results.md`](test-results.md); this document says what is run, not what came
out.

**This plan is itself tested.** `python/tests/test_traceability.py` fails if a
requirement has no test ID, if a test ID is used but not defined, or if a test this
plan names does not exist. Test *counts* are deliberately absent: they change with
every commit, and the README's Testing section is the one place they are kept.

## 1. Levels

| Level | Tool | What it can catch that the level below cannot |
|---|---|---|
| Unit | pytest, GoogleTest | A wrong formula, against a value derived by hand |
| Cross-language | Golden vectors, both directions (ADR-008) | The C++ engine and the Python reference disagreeing, to 1e-12 |
| End to end | `scripts/end_to_end.sh` | The pieces not fitting: schema, file handling, a real run scored |
| Statistical | NIS, NEES, multi-seed studies | A filter that is wrong on average while every single step looks right |
| Pipeline | GitHub Actions, sanitizers, clang-tidy, Docker | A defect only Linux, GCC, or a memory checker sees |
| Inspection | Reading the code and the data sources | What no test can assert: scope and provenance |

**How a test earns trust.** A new test is run against a deliberately planted defect
(a *mutant*) before its pass is believed; one that cannot fail is rewritten. The same
was done for each CI tool (ADR-021).

## 2. Environments

| Name | What | Used for |
|---|---|---|
| DEV-1 | macOS, Intel i7-8559U, Apple Clang, `RelWithDebInfo` (`-O2`) | Development, and the **only** platform timing figures are quoted for |
| CI | GitHub Actions, ubuntu-26.04, GCC; release and sanitizer builds | SYS-010 and CON-002; no timing claims, the runner is shared |
| Docker | The project's image, on CI | The whole suite in a clean, reproducible environment |

## 3. Test catalogue

| Test ID | Level | Verifies | Implemented by | Pass criterion |
|---|---|---|---|---|
| TEST-SIM-001 | Unit | Scenario files load and reject unknown keys | `python/tests/test_scenario.py::test_shipped_scenario_a_loads`<br>`python/tests/test_scenario.py::test_unknown_top_level_key_rejected`<br>`python/tests/test_scenario.py::test_build_world_uses_configured_timing` | All pass |
| TEST-SIM-002 | Unit | At least ten simultaneous targets | `python/tests/test_world.py::test_supports_at_least_ten_simultaneous_targets`<br>`python/tests/test_scenario.py::test_scenario_c_has_ten_targets` | All pass |
| TEST-SIM-003 | Unit | Identical output for one configuration and seed | `python/tests/test_truth_csv.py::test_output_is_bit_identical_across_runs`<br>`python/tests/test_generate.py::test_run_is_bit_identical_for_the_same_seed` | Byte-identical files |
| TEST-SIM-004 | Unit | Scheduled coordinated turns | `python/tests/test_manoeuvre.py` | All pass |
| TEST-RADAR-001 | Unit | Radar noise, detection probability and clutter as configured | `python/tests/test_radar.py`<br>`python/tests/test_generate.py::test_scenario_e_detection_rate_is_consistent_with_its_configuration` | All pass; rates inside their binomial intervals |
| TEST-CAM-001 | Unit | The pinhole camera's projection and its model in the tracker | `python/tests/test_camera_sensor.py`<br>`python/tests/test_camera_model.py`<br>`tests/unit/test_camera_model.cpp` | All pass |
| TEST-TRACK-001 | Unit | Kalman prediction and update, Python reference | `python/tests/test_kalman.py`<br>`python/tests/test_radar_model.py` | All pass |
| TEST-TRACK-002 | Unit | Kalman prediction and update, C++ engine | `tests/unit/test_kalman_filter.cpp`<br>`tests/unit/test_radar_measurement_model.cpp` | All pass |
| TEST-TRACK-003 | Cross-language | The two implementations agree | `python/tests/test_kalman_golden_vectors.py`<br>`tests/unit/test_kalman_golden_vectors.cpp`<br>`python/tests/test_association_golden_vectors.py`<br>`tests/unit/test_association_golden_vectors.cpp`<br>`python/tests/test_camera_golden_vectors.py`<br>`tests/unit/test_camera_golden_vectors.cpp` | Agreement to 1e-12 |
| TEST-TRACK-004 | Statistical | Innovations consistent with their covariance (NIS) | `python/tests/test_kalman.py::test_nis_averages_two_when_the_filter_matches_the_truth_model`<br>`python/tests/test_metrics.py::test_sys_006_passes_at_the_threshold_and_fails_below_it`<br>`python -m mstt.analysis.evaluate` on `G_single_clean` | At least 90% of NIS samples inside the 95% bound |
| TEST-TRACK-005 | Statistical | Estimation error consistent with its covariance (NEES), per flight phase | `python/tests/test_metrics.py::test_a_turn_too_short_to_score_is_named_and_the_rest_of_the_run_still_scored`<br>`python/tests/test_metrics.py::test_an_unscored_turn_fails_require_sys_014`<br>`python -m mstt.analysis.evaluate --require-sys-014` on `H_manoeuvring` | Mean NEES inside its 95% interval in every phase |
| TEST-ASSOC-001 | Unit | Gating, the NIS + ln\|S\| cost, the global assignment | `tests/unit/test_association.cpp`<br>`python/tests/test_association.py` | All pass |
| TEST-MGMT-001 | Unit | Confirmation at M of N, deletion after K misses | `tests/unit/test_track_lifecycle.cpp`<br>`tests/unit/test_multi_target_tracker.cpp` | All pass, including all 4095 hit/miss sequences to twelve scans |
| TEST-LOG-001 | Unit | Structured log records and the severity threshold | `tests/unit/test_logging.cpp` | All pass |
| TEST-FUSION-001 | Unit | Camera columns update a radar-started track; a camera never initiates | `tests/unit/test_camera_fusion.cpp`<br>`python/tests/test_per_sensor_consistency.py` | All pass |
| TEST-FUSION-002 | Statistical | Fusion improves accuracy | `python -m mstt.analysis.fusion_study`, 40 paired seeds<br>`python/tests/test_fusion_study.py` | Radar + camera RMSE below radar-only, with a confidence interval excluding no change |
| TEST-METRIC-001 | Unit | Continuity, identity switches, false tracks, from measurement provenance | `python/tests/test_continuity.py` | All pass |
| TEST-METRIC-002 | Unit | Position and velocity RMSE, read from a run on disk | `python/tests/test_metrics.py::test_evaluate_run_reads_everything_from_disk` | All pass |
| TEST-METRIC-003 | Unit | Time to confirm, missed targets, association shares | `python/tests/test_association_metrics.py`<br>`python/tests/test_metrics.py::test_evaluate_run_reports_latency_and_association` | All pass |
| TEST-PERF-001 | Unit and measurement | Cycle-time percentiles and processor use | `tests/unit/test_run_timing.cpp`<br>`timing.json` from `C_multi_target` on DEV-1 | Exact percentiles; worst cycle under 10 ms for 10 targets |
| TEST-PERF-002 | Statistical | Every metric over many seeds, failures counted | `python/tests/test_benchmark.py`<br>`python -m mstt.analysis.benchmark --seeds 1-20` | No failed run; results reported as mean ± standard error |
| TEST-E2E-001 | End to end | Eight scenarios simulated, tracked and scored | `scripts/end_to_end.sh` | Every scenario's `metrics.json` and `timing.json` present with the required fields |
| TEST-E2E-002 | End to end | File and UDP transports give the same tracks | `scripts/udp_replay.sh`<br>`tests/unit/test_udp_receiver.cpp`<br>`python/tests/test_udp_transport.py` | Byte-identical `tracks.jsonl` |
| TEST-CV-001 | Unit | The video detector, labels, noise estimate and scoring | `python/tests/test_cv_detector.py`<br>`python/tests/test_cv_labels.py`<br>`python/tests/test_cv_noise.py`<br>`python/tests/test_cv_score.py`<br>`python/tests/test_cv_measure.py` | All pass, on synthetic frames with known answers |
| TEST-CV-002 | Measurement | Detection on footage never used for tuning | `python -m mstt.cv.score` on held-out clips 058-114, once, at a frozen commit | Reported; no threshold was set in advance |
| TEST-VIZ-001 | Unit | The dashboard's geometry and frame contents | `python/tests/test_dashboard.py` | All pass, including a 95% region checked by sampling |
| TEST-CI-001 | Pipeline | Build and every test on Ubuntu, on every push and pull request | `.github/workflows/ci.yml` | All jobs green |
| TEST-CI-002 | Pipeline | Memory and undefined-behaviour errors, static analysis, a clean image | `.github/workflows/ci.yml` (sanitizer, clang-tidy and Docker jobs) | No sanitizer report, no clang-tidy finding |
| TEST-INSP-001 | Inspection | Scope: detection, tracking and estimation only | Review of `src/`, `apps/` and `python/mstt/` before each release | No control, guidance, interception or engagement function exists |
| TEST-INSP-002 | Inspection | Data provenance | Review of every measurement source: the simulator and `scripts/fetch_footage.sh` | All data simulated or recorded civilian footage |
| TEST-INSP-003 | Inspection | The engine's language standard | `CMakeLists.txt` | `CMAKE_CXX_STANDARD 17` |

## 4. Traceability

| Requirement | Method | Test IDs |
|---|---|---|
| SYS-001 | Test | TEST-SIM-001 |
| SYS-002 | Test | TEST-SIM-002 |
| SYS-003 | Test | TEST-SIM-003, TEST-E2E-002 |
| SYS-004 | Test | TEST-RADAR-001 |
| SYS-005 | Test | TEST-TRACK-001, TEST-TRACK-002, TEST-TRACK-003, TEST-E2E-001 |
| SYS-006 | Analysis | TEST-TRACK-004 |
| SYS-007 | Test | TEST-PERF-001 |
| SYS-008 | Test | TEST-MGMT-001, TEST-E2E-001 |
| SYS-009 | Inspection | TEST-LOG-001 |
| SYS-010 | Demonstration | TEST-CI-001, TEST-CI-002 |
| SYS-011 | Test | TEST-CAM-001, TEST-FUSION-001, TEST-FUSION-002, TEST-TRACK-003 |
| SYS-012 | Test | TEST-METRIC-001, TEST-METRIC-002, TEST-ASSOC-001, TEST-E2E-001 |
| SYS-013 | Test | TEST-SIM-004 |
| SYS-014 | Analysis | TEST-TRACK-005 |
| SYS-015 | Test | TEST-CV-001, TEST-CV-002 |
| SYS-016 | Test | TEST-METRIC-003, TEST-PERF-001, TEST-PERF-002, TEST-E2E-001 |
| CON-001 | Inspection | TEST-INSP-001 |
| CON-002 | Demonstration | TEST-CI-001, TEST-CI-002 |
| CON-003 | Inspection | TEST-INSP-003 |
| CON-004 | Inspection | TEST-INSP-002 |

**One gap, stated rather than hidden.** No requirement names data association
directly. It is verified through its consequences -- SYS-012's continuity and false
tracks, and SYS-016's share of measurements associated to the correct target -- and
directly by TEST-ASSOC-001, which is why that test is listed under SYS-012.
TEST-VIZ-001 traces to no requirement: the dashboard is a tool for showing results,
not a system function.

## 5. Release criteria

A version is released only when:

1. Every test in sections 3 and 4 passes on DEV-1 and in CI, except those whose
   requirement is recorded as **Open** with its evidence (at V1.0: SYS-014).
2. The end-to-end run passes for every scenario, over file and over UDP.
3. Every figure quoted in the README and `test-results.md` was produced by a command
   in the runbook, at a stated commit, and is labelled with its platform if it is a
   timing.
4. The inspections TEST-INSP-001 to 003 have been repeated.
