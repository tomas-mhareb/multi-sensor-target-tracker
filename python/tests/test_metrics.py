"""Tests for the run metrics (SYS-005, SYS-006, SYS-012).

Built on synthetic run directories with errors chosen so every expected figure can be
worked out by hand. A metrics module tested against a real run can only confirm that
the number did not change; it cannot confirm the number was ever right.
"""

from __future__ import annotations

import csv
import json
import math

import numpy as np
import pytest

from mstt.analysis.metrics import (
    TooFewSamplesError,
    assign_tracks_to_targets,
    consistency_metrics,
    error_metrics,
    estimation_consistency,
    evaluate_run,
    load_truth,
    measurement_baseline,
    read_manoeuvre_intervals,
    read_sensor_positions_for_plot,
)
from mstt.io.track_jsonl import TrackEstimate


def estimate(t_s, state, nis=2.0, kind="update", track_id=1, covariance=None, status="confirmed"):
    return TrackEstimate(
        kind=kind,
        status=status,
        t_s=t_s,
        track_id=track_id,
        meas_id=0,
        sensor_id="radar_0",
        state=np.asarray(state, dtype=np.float64),
        covariance=np.eye(4) if covariance is None else covariance,
        nis=nis,
    )


TRACKER_CONFIG = {
    "process_noise_intensity_mps3": 0.5,
    "initial_velocity_sigma_mps": 20.0,
    # 0.9999 rather than the engine's 0.99 default, so these fixtures' hand-chosen NIS
    # values of exactly 2.0 are still judged against an expectation of effectively 2.0.
    # A tight gate truncates the distribution and moves that expectation; the tests
    # that care about truncation set the gate deliberately.
    "gate_probability": 0.9999,
    "confirm_hits": 3,
    "confirm_window_scans": 5,
    "delete_misses": 4,
    "max_tracks": 500,
}


def write_run(tmp_path, truth_rows, track_records, measurements=None, key=None, config=None):
    """Build a run directory on disk, so metrics are read from files as in production."""
    run_dir = tmp_path / "run"
    run_dir.mkdir(exist_ok=True)

    with (run_dir / "truth.csv").open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(("t_s", "target_id", "x_m", "y_m", "vx_mps", "vy_mps"))
        writer.writerows(truth_rows)

    (run_dir / "tracks.jsonl").write_text("".join(json.dumps(r) + "\n" for r in track_records))
    (run_dir / "tracker_config.json").write_text(json.dumps(config or TRACKER_CONFIG))

    if measurements is not None:
        (run_dir / "measurements.jsonl").write_text(
            "".join(json.dumps(m) + "\n" for m in measurements)
        )
        with (run_dir / "measurement_truth.csv").open("w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(("meas_id", "target_id"))
            writer.writerows(key or [])
        (run_dir / "run_summary.json").write_text(
            json.dumps({"sensor_positions": {"radar_0": [0.0, 0.0]}})
        )

    return run_dir


def track_record(t_s, state, nis=2.0, kind="update", meas_id=0, status="confirmed"):
    return {
        "kind": kind,
        "status": status,
        "t_s": t_s,
        "track_id": 1,
        "meas_id": meas_id,
        "sensor_id": "radar_0",
        "state": dict(zip(("x_m", "y_m", "vx_mps", "vy_mps"), state, strict=True)),
        "covariance": np.eye(4).tolist(),
        "nis": nis,
    }


# ----------------------------------------------------------------- assignment


def test_assignment_maps_the_single_track_to_the_single_target():
    assignment = assign_tracks_to_targets([estimate(0.0, [0, 0, 0, 0], track_id=7)], [3])

    assert assignment == {7: 3}
    # The point of the mapping: a track_id is invented by the tracker and must never
    # be assumed equal to a target_id (docs/conventions.md section 5).
    assert 7 != 3


def test_assignment_solves_the_multi_target_case_globally():
    """Two tracks, two targets, and the greedy answer is wrong.

    Costs are the Euclidean distances from the positions below:

        track 1 -> target 1 =  3.00    track 1 -> target 2 = 60.07
        track 2 -> target 1 =  8.00    track 2 -> target 2 = 68.00

    Taking each track's own nearest target in turn gives track 1 target 1, which
    forces track 2 onto target 2, for 71.00. Conceding target 1 to track 2 costs
    68.07. Greedy assignment wearing a different hat has the same failure as greedy
    association: it commits before looking.

    A first version of this test asserted the swap for numbers where greedy and
    global in fact agree, and the implementation was right to disagree with it.
    """
    estimates = [
        estimate(0.0, [3.0, 0.0, 0, 0], track_id=1),
        estimate(0.0, [0.0, -8.0, 0, 0], track_id=2),
    ]
    truth = {
        (1, 0.0): np.array([0.0, 0.0, 0.0, 0.0]),
        (2, 0.0): np.array([0.0, 60.0, 0.0, 0.0]),
    }

    assignment = assign_tracks_to_targets(estimates, [1, 2], truth)

    assert assignment == {1: 2, 2: 1}


def test_assignment_pairs_ten_tracks_with_ten_targets():
    """Scenario C's shape. Each track sits on its own target, offset slightly, and a
    correct assignment is the identity pairing."""
    estimates = [estimate(0.0, [float(i) * 100.0 + 0.5, 0.0, 0, 0], track_id=i) for i in range(10)]
    truth = {(i, 0.0): np.array([float(i) * 100.0, 0.0, 0.0, 0.0]) for i in range(10)}

    assignment = assign_tracks_to_targets(estimates, list(range(10)), truth)

    assert assignment == {i: i for i in range(10)}


def test_assignment_is_one_to_one():
    """Two tracks that have both converged on the same target must still be given
    different ones. A tracker that duplicated a track would otherwise score as if
    both copies were correct."""
    estimates = [
        estimate(0.0, [0.1, 0.0, 0, 0], track_id=1),
        estimate(0.0, [0.2, 0.0, 0, 0], track_id=2),
    ]
    truth = {
        (1, 0.0): np.array([0.0, 0.0, 0.0, 0.0]),
        (2, 0.0): np.array([500.0, 0.0, 0.0, 0.0]),
    }

    assignment = assign_tracks_to_targets(estimates, [1, 2], truth)

    assert sorted(assignment.values()) == [1, 2]


def test_assignment_leaves_a_surplus_track_unassigned_rather_than_refusing(tmp_path):
    """Until V0.6 this refused, assuming a tracker whose track count matched the
    target count by construction. Track management made that false: a target dropped
    and picked up again appears as two confirmed tracks, and refusing would have left
    the scenarios V0.6 exists to handle as the only unscorable ones. The surplus is
    reported by evaluate_run instead.
    """
    truth = {
        (1, 0.0): np.array([0.0, 0.0, 0.0, 0.0]),
        (1, 0.1): np.array([0.0, 0.0, 0.0, 0.0]),
    }
    estimates = [
        estimate(0.0, [0, 0, 0, 0], track_id=1),
        estimate(0.1, [500, 500, 0, 0], track_id=2),
    ]

    assignment = assign_tracks_to_targets(estimates, [1], truth)

    assert assignment == {1: 1}, "the nearer track takes the one target"
    assert 2 not in assignment


def test_assignment_considers_only_confirmed_tracks():
    """A tentative track is a candidate the tracker had not committed to. On a
    cluttered run thousands are initiated and discarded; letting them compete would
    hand the target to whichever piece of clutter sat nearest.
    """
    truth = {(1, 0.0): np.array([0.0, 0.0, 0.0, 0.0])}
    estimates = [
        estimate(0.0, [100, 0, 0, 0], track_id=1, status="confirmed"),
        estimate(0.0, [1, 0, 0, 0], track_id=2, status="tentative"),
    ]

    assert assign_tracks_to_targets(estimates, [1], truth) == {1: 1}
    assert assign_tracks_to_targets(estimates, [1], truth, confirmed_only=False) == {2: 1}


def test_assignment_refuses_a_run_with_nothing_confirmed():
    estimates = [estimate(0.0, [0, 0, 0, 0], track_id=1, status="tentative")]

    with pytest.raises(ValueError, match="no confirmed tracks"):
        assign_tracks_to_targets(estimates, [1])


def test_multi_target_assignment_requires_truth():
    """Without it there is nothing to compute an assignment cost from, and silently
    falling back to pairing by index is the failure this function exists to avoid."""
    estimates = [
        estimate(0.0, [0, 0, 0, 0], track_id=1),
        estimate(0.0, [0, 0, 0, 0], track_id=2),
    ]

    with pytest.raises(ValueError, match="truth is required"):
        assign_tracks_to_targets(estimates, [1, 2])


def test_assignment_refuses_a_track_and_target_that_never_overlap():
    estimates = [
        estimate(0.0, [0, 0, 0, 0], track_id=1),
        estimate(0.0, [0, 0, 0, 0], track_id=2),
    ]
    truth = {(1, 0.0): np.zeros(4), (2, 99.0): np.zeros(4)}

    with pytest.raises(ValueError, match="share no timestamp"):
        assign_tracks_to_targets(estimates, [1, 2], truth)


def test_position_rmse_is_the_vector_norm_not_the_per_axis_value():
    """A 3 m error in x and 4 m in y is a 5 m error, not 3.54 m.

    Taking the RMSE per axis and quoting it as "the" position RMSE understates the
    error a tracker actually makes by about sqrt(2) and is not comparable to any
    published figure. The two differ by enough to flatter a result.
    """
    truth = {(1, 0.0): np.array([0.0, 0.0, 0.0, 0.0])}
    estimates = [estimate(0.0, [3.0, 4.0, 0.0, 0.0])]

    metrics = error_metrics(estimates, truth, {1: 1})

    assert metrics.position_rmse_m == pytest.approx(5.0)
    assert metrics.position_rmse_m != pytest.approx(math.sqrt((9 + 16) / 2))


def test_rmse_over_several_samples_matches_the_hand_computation():
    # Errors of 3-4-5 and 6-8-10: RMS of 5 and 10 is sqrt((25 + 100) / 2) = 7.9057.
    truth = {(1, 0.0): np.zeros(4), (1, 1.0): np.zeros(4)}
    estimates = [estimate(0.0, [3.0, 4.0, 0, 0]), estimate(1.0, [6.0, 8.0, 0, 0])]

    metrics = error_metrics(estimates, truth, {1: 1})

    assert metrics.samples == 2
    assert metrics.position_rmse_m == pytest.approx(math.sqrt(125.0 / 2.0))
    assert metrics.position_max_error_m == pytest.approx(10.0)


def test_velocity_rmse_is_computed_separately_from_position():
    truth = {(1, 0.0): np.zeros(4)}
    estimates = [estimate(0.0, [100.0, 0.0, 3.0, 4.0])]

    metrics = error_metrics(estimates, truth, {1: 1})

    assert metrics.position_rmse_m == pytest.approx(100.0)
    assert metrics.velocity_rmse_mps == pytest.approx(5.0)


def test_bias_is_reported_separately_from_rmse():
    """They fail differently and have nothing in common as remedies.

    A consistent +2 m offset and zero-mean scatter of +/-2 m give a similar RMSE; the
    first is a frame or sensor-position error, the second is just noise.
    """
    truth = {(1, 0.0): np.zeros(4), (1, 1.0): np.zeros(4)}
    biased = [estimate(0.0, [2.0, 0, 0, 0]), estimate(1.0, [2.0, 0, 0, 0])]
    noisy = [estimate(0.0, [2.0, 0, 0, 0]), estimate(1.0, [-2.0, 0, 0, 0])]

    assert error_metrics(biased, truth, {1: 1}).position_rmse_m == pytest.approx(
        error_metrics(noisy, truth, {1: 1}).position_rmse_m
    )
    assert error_metrics(biased, truth, {1: 1}).position_bias_m[0] == pytest.approx(2.0)
    assert error_metrics(noisy, truth, {1: 1}).position_bias_m[0] == pytest.approx(0.0)


def test_the_settling_window_excludes_early_samples():
    truth = {(1, 0.0): np.zeros(4), (1, 10.0): np.zeros(4)}
    estimates = [estimate(0.0, [100.0, 0, 0, 0]), estimate(10.0, [1.0, 0, 0, 0])]

    assert error_metrics(estimates, truth, {1: 1}).samples == 2
    after = error_metrics(estimates, truth, {1: 1}, since_s=5.0)
    assert after.samples == 1
    assert after.position_rmse_m == pytest.approx(1.0)


def test_rejects_an_estimate_with_no_matching_truth_row():
    """Silently scoring the overlap would report a number for a comparison never made."""
    truth = {(1, 0.0): np.zeros(4)}

    with pytest.raises(ValueError, match="not from the same run"):
        error_metrics([estimate(99.0, [0, 0, 0, 0])], truth, {1: 1})


def test_rejects_a_settling_window_that_excludes_everything():
    truth = {(1, 0.0): np.zeros(4)}

    with pytest.raises(ValueError, match="no estimates"):
        error_metrics([estimate(0.0, [0, 0, 0, 0])], truth, {1: 1}, since_s=10.0)


# ---------------------------------------------------------------- consistency


def test_consistency_excludes_init_rows():
    """An init row carries no innovation, so its recorded NIS of zero is not a sample.

    Including it would drag the mean down and put one value outside the lower bound,
    both of which would be artifacts of the schema rather than facts about the filter.
    """
    estimates = [
        estimate(0.0, [0, 0, 0, 0], nis=0.0, kind="init"),
        estimate(0.1, [0, 0, 0, 0], nis=2.0),
        estimate(0.2, [0, 0, 0, 0], nis=2.0),
    ]

    metrics = consistency_metrics(estimates)

    assert metrics.samples == 2
    assert metrics.mean_nis == pytest.approx(2.0)
    assert metrics.fraction_inside_interval == pytest.approx(1.0)


def test_consistency_interval_and_degrees_of_freedom():
    metrics = consistency_metrics([estimate(0.0, [0, 0, 0, 0], nis=2.0)])

    assert metrics.degrees_of_freedom == 2
    assert metrics.expected_mean_nis == pytest.approx(2.0)
    assert metrics.interval[0] == pytest.approx(0.0506356, abs=1e-7)
    assert metrics.interval[1] == pytest.approx(7.3777589, abs=1e-7)


def test_sys_006_passes_at_the_threshold_and_fails_below_it():
    """The requirement is a threshold, so both sides of it are worth pinning."""
    inside = [estimate(float(i), [0, 0, 0, 0], nis=2.0) for i in range(90)]
    outside = [estimate(float(90 + i), [0, 0, 0, 0], nis=1000.0) for i in range(10)]

    assert consistency_metrics(inside + outside).meets_sys_006
    assert not consistency_metrics(
        inside[:89] + outside + [estimate(0.0, [0] * 4, nis=1e3)]
    ).meets_sys_006


def test_standard_errors_match_the_closed_forms():
    """Chi-squared with k dof has variance 2k, so the mean's s.e. is sqrt(2k/n)."""
    estimates = [estimate(float(i), [0, 0, 0, 0], nis=2.0) for i in range(100)]

    metrics = consistency_metrics(estimates)

    assert metrics.mean_nis_standard_error == pytest.approx(math.sqrt(4.0 / 100.0))
    assert metrics.fraction_standard_error == pytest.approx(math.sqrt(0.95 * 0.05 / 100.0))
    assert metrics.mean_nis_deviation_se == pytest.approx(0.0)


def test_a_badly_tuned_filter_fails_the_consistency_check():
    """The point of SYS-006: a filter can look fine and be dishonest about itself."""
    estimates = [estimate(float(i), [0, 0, 0, 0], nis=50.0) for i in range(100)]

    metrics = consistency_metrics(estimates)

    assert metrics.fraction_inside_interval == pytest.approx(0.0)
    assert not metrics.meets_sys_006


def test_consistency_rejects_a_run_with_no_updates():
    with pytest.raises(ValueError, match="no update estimates"):
        consistency_metrics([estimate(0.0, [0, 0, 0, 0], kind="init")], confirmed_only=False)


def test_consistency_rejects_a_run_whose_updates_never_confirmed():
    """On a cluttered scenario most tracks never confirm. A statistic over all of them
    would average the filter's performance against targets together with its
    performance against clutter, so the default filters -- and a run with nothing
    confirmed has nothing to report rather than a figure about candidates.
    """
    with pytest.raises(ValueError, match="no confirmed update estimates"):
        consistency_metrics([estimate(0.0, [0, 0, 0, 0], status="tentative")])


def test_consistency_restricts_itself_to_confirmed_rows_by_default():
    rows = [
        estimate(0.0, [0, 0, 0, 0], nis=2.0, status="confirmed"),
        estimate(0.1, [0, 0, 0, 0], nis=2.0, status="confirmed"),
        estimate(0.2, [0, 0, 0, 0], nis=50.0, status="tentative"),
    ]

    assert consistency_metrics(rows).samples == 2
    assert consistency_metrics(rows).mean_nis == pytest.approx(2.0)
    assert consistency_metrics(rows, confirmed_only=False).samples == 3


def test_a_gate_lowers_the_mean_a_perfect_filter_is_expected_to_report():
    """A validation gate accepts a measurement only when its NIS is below
    ``-2 ln(1 - p)``, so every recorded NIS is a sample from the truncated
    distribution: the large innovations were rejected by the mechanism being measured.
    Judging a correct filter against 2.0 under a tight gate reports an artefact.
    """
    rows = [estimate(0.1 * i, [0, 0, 0, 0], nis=2.0) for i in range(100)]

    ungated = consistency_metrics(rows)
    tight = consistency_metrics(rows, gate_probability=0.99)
    loose = consistency_metrics(rows, gate_probability=0.9999)

    assert ungated.gate_probability is None
    assert ungated.expected_mean_nis == pytest.approx(2.0)
    assert tight.expected_mean_nis == pytest.approx(1.906966, abs=1e-6)
    assert loose.expected_mean_nis == pytest.approx(1.998158, abs=1e-6)

    # The standard error narrows with the gate too, because the truncated variance is
    # smaller. Using the nominal one would understate how far a mean has strayed.
    assert tight.mean_nis_standard_error < ungated.mean_nis_standard_error
    assert tight.mean_nis_standard_error == pytest.approx(math.sqrt(3.1344723 / 100), abs=1e-9)

    # And so the same measured mean reads as further from expectation, not closer.
    assert tight.mean_nis_deviation_se > ungated.mean_nis_deviation_se


# ------------------------------------------------------------------- baseline


def test_measurement_baseline_scores_the_unfiltered_measurements(tmp_path):
    """The figure the filter has to beat.

    A measurement placed exactly 10 m from truth must score 10 m, with the polar to
    Cartesian conversion and the sensor offset applied on the way.
    """
    run_dir = write_run(
        tmp_path,
        truth_rows=[(0.0, 1, 100.0, 0.0, 0.0, 0.0)],
        track_records=[track_record(0.0, [100.0, 0.0, 0.0, 0.0], kind="init")],
        measurements=[
            {
                "meas_id": 0,
                "t_s": 0.0,
                "sensor_id": "radar_0",
                "sensor_type": "radar",
                "frame": "polar",
                "values": {"range_m": 110.0, "bearing_rad": 0.0},
                "covariance": [[4.0, 0.0], [0.0, 0.0003]],
            }
        ],
        key=[(0, 1)],
    )

    baseline = measurement_baseline(run_dir)

    assert baseline.samples == 1
    assert baseline.position_rmse_m == pytest.approx(10.0)


def test_measurement_baseline_refuses_a_cluttered_run(tmp_path):
    """A false alarm has no true position, so there is nothing to score it against."""
    run_dir = write_run(
        tmp_path,
        truth_rows=[(0.0, 1, 100.0, 0.0, 0.0, 0.0)],
        track_records=[track_record(0.0, [100.0, 0.0, 0.0, 0.0], kind="init")],
        measurements=[
            {
                "meas_id": 0,
                "t_s": 0.0,
                "sensor_id": "radar_0",
                "sensor_type": "radar",
                "frame": "polar",
                "values": {"range_m": 500.0, "bearing_rad": 2.0},
                "covariance": [[4.0, 0.0], [0.0, 0.0003]],
            }
        ],
        key=[(0, -1)],
    )

    with pytest.raises(ValueError, match="false alarms"):
        measurement_baseline(run_dir)


# -------------------------------------------------------------- end to end


def test_evaluate_run_reads_everything_from_disk(tmp_path):
    """Exercises the path production uses: files in, RunMetrics out."""
    truth_rows = [(round(i * 0.1, 6), 1, i * 1.0, 0.0, 10.0, 0.0) for i in range(101)]
    measurements = [
        {
            "meas_id": i,
            "t_s": round(i * 0.1, 6),
            "sensor_id": "radar_0",
            "sensor_type": "radar",
            "frame": "polar",
            # Placed 2 m beyond truth along +x, so the baseline RMSE is exactly 2 m.
            "values": {"range_m": i * 1.0 + 2.0, "bearing_rad": 0.0},
            "covariance": [[4.0, 0.0], [0.0, 0.0003]],
        }
        for i in range(0, 101)
    ]
    # Estimates placed 1 m beyond truth, so the filter's RMSE is exactly 1 m and the
    # improvement factor is exactly 2.
    records = [track_record(0.0, [0.0, 0.0, 0.0, 0.0], kind="init", meas_id=0)] + [
        track_record(round(i * 0.1, 6), [i * 1.0 + 1.0, 0.0, 10.0, 0.0], meas_id=i)
        for i in range(1, 101)
    ]
    run_dir = write_run(
        tmp_path,
        truth_rows,
        records,
        measurements=[
            {**m, "values": {"range_m": m["meas_id"] * 1.0 + 2.0, "bearing_rad": 0.0}}
            for m in measurements
        ],
        key=[(i, 1) for i in range(0, 101)],
    )

    metrics = evaluate_run(run_dir, settling_s=1.0)

    assert metrics.track_count == 1
    assert metrics.estimate_count == 101
    assert metrics.update_count == 100
    assert metrics.steady_state.position_rmse_m == pytest.approx(1.0)
    assert metrics.baseline.position_rmse_m == pytest.approx(2.0)
    assert metrics.improvement_factor == pytest.approx(2.0)
    assert metrics.consistency.samples == 100


def test_load_truth_rejects_an_empty_file(tmp_path):
    path = tmp_path / "truth.csv"
    path.write_text("t_s,target_id,x_m,y_m,vx_mps,vy_mps\n")

    with pytest.raises(ValueError, match="no truth rows"):
        load_truth(path)


# ---------------------------------------------- estimation consistency (V0.4)


def nees_estimates(count, error_scale, covariance=None, t_start=0.0, dt=0.1):
    """Estimates displaced from a truth of zero by a fixed amount per axis."""
    covariance = np.eye(4) if covariance is None else covariance
    return [
        estimate(
            round(t_start + i * dt, 6),
            [error_scale, error_scale, error_scale, error_scale],
            covariance=covariance,
        )
        for i in range(count)
    ]


def zero_truth(estimates):
    return {(1, round(e.t_s, 6)): np.zeros(4) for e in estimates}


def test_a_perfectly_consistent_filter_scores_four():
    """Four state elements each one sigma out gives NEES = 4, the expectation."""
    estimates = nees_estimates(100, 1.0)

    metrics = estimation_consistency(estimates, zero_truth(estimates), {1: 1})

    assert metrics.degrees_of_freedom == 4
    assert metrics.mean_nees == pytest.approx(4.0)
    assert metrics.mean_nees_deviation_se == pytest.approx(0.0)
    assert metrics.is_consistent
    assert metrics.verdict == "consistent"


def test_an_overconfident_filter_is_named_as_such():
    """The estimate is three sigma out while P says one. NEES = 36 against 4."""
    estimates = nees_estimates(100, 3.0)

    metrics = estimation_consistency(estimates, zero_truth(estimates), {1: 1})

    assert metrics.mean_nees == pytest.approx(36.0)
    assert not metrics.is_consistent
    assert metrics.verdict == "overconfident"


def test_an_underconfident_filter_is_named_as_such():
    estimates = nees_estimates(100, 0.2)

    metrics = estimation_consistency(estimates, zero_truth(estimates), {1: 1})

    assert metrics.mean_nees == pytest.approx(4.0 * 0.04)
    assert not metrics.is_consistent
    assert metrics.verdict == "underconfident"


def test_the_interval_on_the_mean_narrows_with_more_samples():
    """k +/- z*sqrt(2k/n). Ten times the samples should narrow it by sqrt(10)."""
    few = estimation_consistency(
        nees_estimates(100, 1.0), zero_truth(nees_estimates(100, 1.0)), {1: 1}
    )
    many = estimation_consistency(
        nees_estimates(1000, 1.0), zero_truth(nees_estimates(1000, 1.0)), {1: 1}
    )

    width_few = few.interval_on_the_mean[1] - few.interval_on_the_mean[0]
    width_many = many.interval_on_the_mean[1] - many.interval_on_the_mean[0]
    assert width_few / width_many == pytest.approx(math.sqrt(10.0), rel=1e-9)


def test_the_standard_error_matches_the_closed_form():
    """A chi-squared variable with k dof has variance 2k."""
    estimates = nees_estimates(200, 1.0)

    metrics = estimation_consistency(estimates, zero_truth(estimates), {1: 1})

    assert metrics.mean_nees_standard_error == pytest.approx(math.sqrt(8.0 / 200.0))


def test_the_phase_split_separates_straight_flight_from_turns():
    """The split that makes the V0.4 finding visible.

    Averaged over a run that is mostly straight, a serious inconsistency during the
    turns is diluted into something that looks tolerable. Here the turn samples are
    four sigma out and the straight ones one sigma; the whole-run average hides both.
    """
    straight = nees_estimates(80, 1.0, t_start=0.0)
    turning = nees_estimates(80, 4.0, t_start=20.0)
    estimates = straight + turning
    truth = zero_truth(estimates)
    intervals = [(20.0, 40.0)]

    whole = estimation_consistency(estimates, truth, {1: 1}, manoeuvre_intervals=intervals)
    flat = estimation_consistency(
        estimates, truth, {1: 1}, phase="straight", manoeuvre_intervals=intervals
    )
    turn = estimation_consistency(
        estimates, truth, {1: 1}, phase="manoeuvring", manoeuvre_intervals=intervals
    )

    assert flat.samples == 80 and turn.samples == 80
    assert flat.mean_nees == pytest.approx(4.0)
    assert turn.mean_nees == pytest.approx(64.0)
    assert whole.mean_nees == pytest.approx(34.0)
    assert flat.is_consistent and not turn.is_consistent


def test_init_rows_are_excluded_from_nees():
    """An init row's covariance is the initiation prior, not a filtered estimate.

    Its error is dominated by the 20 m/s velocity prior, so including it would make
    the statistic a measurement of the prior rather than of the filter.
    """
    estimates = [estimate(0.0, [100.0, 0.0, 0.0, 0.0], kind="init")] + nees_estimates(
        100, 1.0, t_start=0.1
    )
    truth = zero_truth(estimates)

    metrics = estimation_consistency(estimates, truth, {1: 1})

    assert metrics.samples == 100
    assert metrics.mean_nees == pytest.approx(4.0)


def test_a_settling_window_applies_to_nees_as_well():
    estimates = nees_estimates(50, 10.0, t_start=0.0) + nees_estimates(100, 1.0, t_start=5.0)
    truth = zero_truth(estimates)

    metrics = estimation_consistency(estimates, truth, {1: 1}, since_s=5.0)

    assert metrics.samples == 100
    assert metrics.mean_nees == pytest.approx(4.0)


def test_nees_refuses_a_sample_too_small_for_the_approximation():
    """Reporting an interval from an approximation that does not hold would be worse
    than reporting nothing: it would look like a measurement."""
    estimates = nees_estimates(10, 1.0)

    with pytest.raises(ValueError, match="at least 30"):
        estimation_consistency(estimates, zero_truth(estimates), {1: 1})


def test_nees_rejects_an_unknown_phase():
    estimates = nees_estimates(50, 1.0)

    with pytest.raises(ValueError, match="unknown phase"):
        estimation_consistency(estimates, zero_truth(estimates), {1: 1}, phase="cruising")


def test_a_phase_split_without_intervals_is_rejected():
    """Silently returning the whole run would report a straight-flight figure that
    included the turns."""
    estimates = nees_estimates(50, 1.0)

    with pytest.raises(ValueError, match="requires manoeuvre_intervals"):
        estimation_consistency(estimates, zero_truth(estimates), {1: 1}, phase="straight")


def test_read_manoeuvre_intervals_returns_empty_for_a_straight_run(tmp_path):
    """Every scenario before V0.4 has no such field, so the reader must tolerate it."""
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    (run_dir / "run_summary.json").write_text(json.dumps({"scenario_name": "G"}))

    assert read_manoeuvre_intervals(run_dir) == ()


def test_read_manoeuvre_intervals_collects_every_targets_turns(tmp_path):
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    (run_dir / "run_summary.json").write_text(
        json.dumps(
            {
                "manoeuvre_intervals": {
                    "1": [{"start_s": 15.0, "end_s": 24.0, "turn_rate_degps": -10.0}],
                    "2": [{"start_s": 5.0, "end_s": 9.0, "turn_rate_degps": 20.0}],
                }
            }
        )
    )

    assert sorted(read_manoeuvre_intervals(run_dir)) == [(5.0, 9.0), (15.0, 24.0)]


def test_evaluate_run_reports_nees_for_every_phase_of_a_manoeuvring_run(tmp_path):
    truth_rows = [(round(i * 0.1, 6), 1, 0.0, 0.0, 0.0, 0.0) for i in range(101)]
    records = [track_record(0.0, [0.0, 0.0, 0.0, 0.0], kind="init", meas_id=0)] + [
        track_record(round(i * 0.1, 6), [1.0, 1.0, 1.0, 1.0], meas_id=i) for i in range(1, 101)
    ]
    measurements = [
        {
            "meas_id": i,
            "t_s": round(i * 0.1, 6),
            "sensor_id": "radar_0",
            "sensor_type": "radar",
            "frame": "polar",
            "values": {"range_m": 2.0, "bearing_rad": 0.0},
            "covariance": [[4.0, 0.0], [0.0, 0.0003]],
        }
        for i in range(0, 101)
    ]
    run_dir = write_run(
        tmp_path, truth_rows, records, measurements, [(i, 1) for i in range(0, 101)]
    )
    (run_dir / "run_summary.json").write_text(
        json.dumps(
            {
                "sensor_positions": {"radar_0": [0.0, 0.0]},
                "manoeuvre_intervals": {"1": [{"start_s": 5.0, "end_s": 8.0}]},
            }
        )
    )

    metrics = evaluate_run(run_dir, settling_s=0.0)

    assert [e.phase for e in metrics.estimation] == ["all", "straight", "manoeuvring"]
    assert sum(e.samples for e in metrics.estimation[1:]) == metrics.estimation[0].samples
    assert "is_consistent" in metrics.as_dict()["estimation"][0]


def test_evaluate_run_reports_only_the_whole_run_phase_for_a_straight_scenario(tmp_path):
    truth_rows = [(round(i * 0.1, 6), 1, 0.0, 0.0, 0.0, 0.0) for i in range(101)]
    records = [track_record(0.0, [0.0, 0.0, 0.0, 0.0], kind="init", meas_id=0)] + [
        track_record(round(i * 0.1, 6), [1.0, 1.0, 1.0, 1.0], meas_id=i) for i in range(1, 101)
    ]
    measurements = [
        {
            "meas_id": i,
            "t_s": round(i * 0.1, 6),
            "sensor_id": "radar_0",
            "sensor_type": "radar",
            "frame": "polar",
            "values": {"range_m": 2.0, "bearing_rad": 0.0},
            "covariance": [[4.0, 0.0], [0.0, 0.0003]],
        }
        for i in range(0, 101)
    ]
    run_dir = write_run(
        tmp_path, truth_rows, records, measurements, [(i, 1) for i in range(0, 101)]
    )

    metrics = evaluate_run(run_dir, settling_s=0.0)

    assert [e.phase for e in metrics.estimation] == ["all"]


def test_read_sensor_positions_for_plot(tmp_path):
    """A measurement is expressed relative to its own sensor.

    This existed only inside the C++ engine until V0.5, and the plotting tool
    converted measurements as though every radar sat at the origin. That was invisible
    while every radar did, and displaced every measurement by 141 m the moment one
    did not -- a plot that showed the filter missing its target by a wide margin when
    it was in fact tracking correctly.
    """
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    (run_dir / "run_summary.json").write_text(
        json.dumps({"sensor_positions": {"radar_0": [-100.0, -400.0], "radar_1": [0.0, 0.0]}})
    )

    positions = read_sensor_positions_for_plot(run_dir)

    assert positions == {"radar_0": (-100.0, -400.0), "radar_1": (0.0, 0.0)}


def test_read_sensor_positions_for_plot_tolerates_a_missing_summary(tmp_path):
    run_dir = tmp_path / "run"
    run_dir.mkdir()

    assert read_sensor_positions_for_plot(run_dir) == {}


# ------------------------------------------------- continuity in the run (V0.8)


def _single_target_run(tmp_path, extra_records=(), extra_key=(), extra_measurements=()):
    """One target, one track following it throughout, from files on disk."""
    truth_rows = [(round(i * 0.1, 6), 1, i * 1.0, 0.0, 10.0, 0.0) for i in range(101)]
    measurements = [
        {
            "meas_id": i,
            "t_s": round(i * 0.1, 6),
            "sensor_id": "radar_0",
            "sensor_type": "radar",
            "frame": "polar",
            "values": {"range_m": i * 1.0 + 2.0, "bearing_rad": 0.0},
            "covariance": [[4.0, 0.0], [0.0, 0.0003]],
        }
        for i in range(0, 101)
    ]
    records = (
        [track_record(0.0, [0.0, 0.0, 0.0, 0.0], kind="init", meas_id=0, status="tentative")]
        + [
            track_record(
                round(i * 0.1, 6),
                [i * 1.0 + 1.0, 0.0, 10.0, 0.0],
                meas_id=i,
                status="tentative" if i < 2 else "confirmed",
            )
            for i in range(1, 101)
        ]
        + list(extra_records)
    )
    return write_run(
        tmp_path,
        truth_rows,
        records,
        measurements=measurements + list(extra_measurements),
        key=[(i, 1) for i in range(0, 101)] + list(extra_key),
    )


def test_evaluate_run_reports_sys_012_continuity(tmp_path):
    """The two figures SYS-012 was missing until V0.8, read from files as production
    reads them. Two detections go to initiation, so 99 of 101 are covered."""
    metrics = evaluate_run(_single_target_run(tmp_path), settling_s=1.0)

    continuity = metrics.continuity
    assert continuity.identity_switches == 0
    assert continuity.false_tracks == 0
    assert continuity.redundant_tracks == 0
    assert continuity.min_coverage == pytest.approx(99 / 101)
    assert continuity.min_continuity == pytest.approx(99 / 101)


def test_evaluate_run_counts_a_confirmed_clutter_track_as_false(tmp_path):
    """The distinction ``unassigned_confirmed_tracks`` cannot make: here the surplus
    confirmed track was fed nothing but clutter."""
    clutter_track = [
        {
            **track_record(round(5.0 + 0.1 * k, 6), [50.0, 50.0, 0.0, 0.0], meas_id=200 + k),
            "track_id": 9,
            "kind": "init" if k == 0 else "update",
            "status": "tentative" if k < 2 else "confirmed",
        }
        for k in range(3)
    ]
    clutter = [
        {
            "meas_id": 200 + k,
            "t_s": round(5.0 + 0.1 * k, 6),
            "sensor_id": "radar_0",
            "sensor_type": "radar",
            "frame": "polar",
            "values": {"range_m": 70.0, "bearing_rad": 0.785},
            "covariance": [[4.0, 0.0], [0.0, 0.0003]],
        }
        for k in range(3)
    ]
    run_dir = _single_target_run(
        tmp_path,
        extra_records=clutter_track,
        extra_key=[(200, -1), (201, -1), (202, -1)],
        extra_measurements=clutter,
    )

    metrics = evaluate_run(run_dir, settling_s=1.0)

    assert metrics.continuity.false_tracks == 1
    assert metrics.unassigned_confirmed_tracks == 1
    # Its one confirmed row took a false alarm: one of three.
    assert metrics.association.false_alarms_associated == 1
    assert metrics.association.false_alarms == 3


def test_metrics_json_carries_the_continuity_headlines(tmp_path):
    """asdict does not see properties, so the headline figures are written explicitly;
    a reader of metrics.json should not have to recompute them from per-track rows."""
    data = evaluate_run(_single_target_run(tmp_path), settling_s=1.0).as_dict()["continuity"]

    for field in (
        "identity_switches",
        "false_tracks",
        "redundant_tracks",
        "min_continuity",
        "mean_continuity",
        "min_coverage",
    ):
        assert field in data, field
    assert len(data["targets"]) == 1
    assert len(data["tracks"]) == 1


def test_the_report_prints_the_sys_012_block(tmp_path):
    from mstt.analysis.evaluate import format_report

    report = format_report(evaluate_run(_single_target_run(tmp_path), settling_s=1.0))

    assert "continuity (SYS-012)" in report
    assert "0 identity switches across 1 target" in report
    assert "false tracks  : 0 of 1 confirmed" in report


def test_evaluate_run_reports_latency_and_association(tmp_path):
    """Section 17's figures from files on disk (V1.0). The track confirms on its third
    detection, at t = 0.2 s: latency 0.2 s, and 99 of 101 detections associated."""
    metrics = evaluate_run(_single_target_run(tmp_path), settling_s=1.0)

    association = metrics.association
    assert association.mean_time_to_confirm_s == pytest.approx(0.2)
    assert association.missed_targets == 0
    assert association.associated_fraction == pytest.approx(99 / 101)
    assert association.correctly_associated_fraction == pytest.approx(99 / 101)
    assert association.false_alarms_associated_fraction is None

    data = metrics.as_dict()["association"]
    assert data["mean_time_to_confirm_s"] == pytest.approx(0.2)
    assert data["targets"][0]["time_to_confirm_s"] == pytest.approx(0.2)


def test_the_report_prints_the_association_block(tmp_path):
    from mstt.analysis.evaluate import format_report

    report = format_report(evaluate_run(_single_target_run(tmp_path), settling_s=1.0))

    assert "association (section 17)" in report
    assert "0.20 s mean, 0.20 s worst" in report
    assert "missed        : 0 of 1 targets" in report
    assert "no false alarms in this run" in report


def test_a_turn_too_short_to_score_is_named_and_the_rest_of_the_run_still_scored(tmp_path):
    """V1.0: a track broken mid-turn leaves the turn with few scored samples. That
    used to abort the whole evaluation; now the phase is recorded as unscored."""
    run_dir = _single_target_run(tmp_path)
    summary = json.loads((run_dir / "run_summary.json").read_text())
    # 1.0 s of turn at 0.1 s a scan: ten samples, under the thirty an interval needs.
    summary["manoeuvre_intervals"] = {"1": [{"start_s": 5.0, "end_s": 6.0}]}
    (run_dir / "run_summary.json").write_text(json.dumps(summary))

    metrics = evaluate_run(run_dir, settling_s=1.0)

    assert metrics.unscored_phases == {"manoeuvring": 10}
    assert [e.phase for e in metrics.estimation] == ["all", "straight"]
    assert metrics.continuity.min_continuity == pytest.approx(99 / 101)
    assert metrics.as_dict()["unscored_phases"] == {"manoeuvring": 10}


def _consistent_run(tmp_path):
    """_single_target_run with every estimate exactly as wrong as its covariance says:
    1 m off in x with P[0][0] = 0.25, so every NEES sample is 4.0, the expectation."""
    run_dir = _single_target_run(tmp_path)
    rows = [json.loads(line) for line in (run_dir / "tracks.jsonl").read_text().splitlines()]
    for row in rows:
        row["covariance"][0][0] = 0.25
    (run_dir / "tracks.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    return run_dir


def test_an_unscored_turn_fails_require_sys_014(tmp_path, capsys):
    """Could not be checked is not the same as passed: the same run passes SYS-014
    with no turn, and fails it with a turn too short to score."""
    from mstt.analysis.evaluate import main

    run_dir = _consistent_run(tmp_path)
    assert main(["--run", str(run_dir), "--require-sys-014"]) == 0, "every phase consistent"

    summary = json.loads((run_dir / "run_summary.json").read_text())
    summary["manoeuvre_intervals"] = {"1": [{"start_s": 5.0, "end_s": 6.0}]}
    (run_dir / "run_summary.json").write_text(json.dumps(summary))
    capsys.readouterr()

    assert main(["--run", str(run_dir), "--require-sys-014"]) == 1
    out = capsys.readouterr().out
    assert "manoeuvring : NOT SCORED — 10 samples, 30 needed" in out
    assert "FAILED: SYS-014" in out


def test_too_few_samples_has_its_own_error_type_and_other_errors_do_not():
    """evaluate_run records only *this* error as an unscored phase; an unknown phase or
    files from different runs must still stop it."""
    few = [estimate(round(0.1 * i, 6), [0, 0, 0, 0]) for i in range(5)]
    truth = {(1, round(0.1 * i, 6)): np.zeros(4) for i in range(5)}
    with pytest.raises(TooFewSamplesError) as raised:
        estimation_consistency(few, truth, {1: 1})
    assert (raised.value.phase, raised.value.samples) == ("all", 5)

    with pytest.raises(ValueError) as raised:
        estimation_consistency(few, {}, {1: 1})
    assert not isinstance(raised.value, TooFewSamplesError), "different runs: not a count"
