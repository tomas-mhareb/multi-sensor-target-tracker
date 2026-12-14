"""The benchmark's reduction and summary, on hand-built records (V1.0).

Running scenarios is end_to_end.sh's job; these pin what the benchmark does with the
results: which figure comes from where, what is a mean and what is a count, and that a
failed run is counted rather than dropped.
"""

from __future__ import annotations

import math

import pytest

from mstt.analysis.benchmark import FailedRun, RunRecord, format_markdown, record_from, summarise


def record(scenario="G_single_clean", seed=1, **overrides) -> RunRecord:
    fields = dict(
        scenario=scenario,
        seed=seed,
        targets=1,
        position_rmse_m=2.0,
        velocity_rmse_mps=0.5,
        measurement_rmse_m=8.0,
        improvement=4.0,
        meets_sys_006=True,
        mean_continuity=0.99,
        identity_switches=0,
        false_tracks=0,
        redundant_tracks=0,
        scored_scan_fraction=1.0,
        missed_targets=0,
        mean_time_to_confirm_s=0.2,
        correctly_associated=0.99,
        false_alarms_associated=None,
        cycle_mean_us=3.0,
        cycle_p95_us=4.0,
        cycle_max_us=6.0,
        core_share=0.0002,
    )
    return RunRecord(**(fields | overrides))


METRICS = {
    "steady_state": {"position_rmse_m": 1.5, "velocity_rmse_mps": 0.4},
    "baseline": {"position_rmse_m": 6.0},
    "improvement_factor": 4.0,
    "consistency_by_sensor": {
        "radar_0": {"meets_sys_006": True},
        "camera_0": {"meets_sys_006": False},
    },
    "continuity": {
        "mean_continuity": 0.98,
        "identity_switches": 2,
        "false_tracks": 1,
        "redundant_tracks": 1,
    },
    "scored_scan_fraction": 0.25,
    "association": {
        "targets": [{}, {}],
        "missed_targets": 1,
        "mean_time_to_confirm_s": 0.3,
        "correctly_associated_fraction": 0.97,
        "false_alarms_associated_fraction": 0.01,
    },
}
TIMING = {"cycle_us": {"mean": 5.0, "p95": 9.0, "max": 40.0}, "real_time_core_share": 0.001}


def test_a_record_takes_each_figure_from_its_own_field():
    r = record_from("I_radar_camera", 7, METRICS, TIMING)
    assert (r.position_rmse_m, r.measurement_rmse_m, r.improvement) == (1.5, 6.0, 4.0)
    assert (r.targets, r.missed_targets, r.false_tracks, r.identity_switches) == (2, 1, 1, 2)
    assert (r.cycle_p95_us, r.cycle_max_us, r.core_share) == (9.0, 40.0, 0.001)
    assert (r.redundant_tracks, r.scored_scan_fraction) == (1, 0.25)


def test_sys_006_passes_only_if_every_sensor_passes():
    assert record_from("I_radar_camera", 7, METRICS, TIMING).meets_sys_006 is False


def test_figures_are_a_mean_with_its_standard_error_and_counts_are_totals():
    runs = [
        record(seed=1, position_rmse_m=1.0, false_tracks=1, meets_sys_006=False),
        record(seed=2, position_rmse_m=2.0, missed_targets=1, cycle_max_us=90.0),
        record(seed=3, position_rmse_m=3.0, false_tracks=2, cycle_max_us=30.0),
    ]
    block = summarise(runs)["G_single_clean"]
    assert block["position_rmse_m"]["mean"] == pytest.approx(2.0)
    assert block["position_rmse_m"]["se"] == pytest.approx(1.0 / math.sqrt(3))
    assert (block["false_tracks"], block["missed_targets"], block["target_runs"]) == (3, 1, 3)
    assert (block["sys_006_passed"], block["seeds"]) == (2, 3)
    assert block["worst_cycle_us"] == 90.0, "the worst cycle of any run, not a mean"


def test_a_run_whose_target_gained_a_second_track_is_counted_and_its_coverage_shown():
    runs = [record(seed=1), record(seed=2, redundant_tracks=1, scored_scan_fraction=0.24)]
    block = summarise(runs)["G_single_clean"]
    assert block["runs_with_a_second_track"] == 1
    assert block["min_scored_scan_fraction"] == 0.24
    assert "| 1 / 2 | 24% |" in format_markdown(summarise(runs), [1, 2], "DEV-1")


def test_a_figure_no_run_has_is_absent_not_zero():
    block = summarise([record(seed=1), record(seed=2)])["G_single_clean"]
    assert block["false_alarms_associated"] is None


def test_a_failed_run_is_counted_not_dropped():
    failures = [FailedRun("G_single_clean", 3, "no track ever confirmed")]
    summary = summarise([record(seed=1), record(seed=2)], failures)
    assert summary["G_single_clean"]["failed"] == 1
    assert "Failed runs: 1." in format_markdown(summary, [1, 2, 3], "DEV-1")


def test_scenarios_keep_the_benchmark_order():
    runs = [record("F_false_alarms", 1), record("F_false_alarms", 2)]
    runs += [record("G_single_clean", 1), record("G_single_clean", 2)]
    assert list(summarise(runs)) == ["G_single_clean", "F_false_alarms"]


def test_the_markdown_names_the_timing_platform_and_shows_absent_figures_as_a_dash():
    text = format_markdown(summarise([record(seed=1), record(seed=2)]), [1, 2], "DEV-1")
    assert "Timing, DEV-1" in text
    assert "seeds 1–2 (2 per scenario)" in text
    (tracking_row,) = [line for line in text.splitlines() if "| 0 in 2 runs | 0 of 2 |" in line]
    assert tracking_row.endswith("| — |"), "no false alarms: a dash, not 0%"
