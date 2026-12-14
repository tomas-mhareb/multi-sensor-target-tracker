"""The SYS-011 fusion study's own arithmetic, on hand-built data with known answers."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from mstt.analysis.fusion_study import (
    last_estimate_per_instant,
    line_of_sight_errors,
    mean_and_standard_error,
    parse_seeds,
    run_scenario,
    score_pair,
)
from mstt.io.track_jsonl import TrackEstimate

TRACKER = Path(__file__).resolve().parents[2] / "build" / "apps" / "tracker"


def row(t_s, x, y, track_id=1, kind="update", covariance=None):
    return TrackEstimate(
        kind=kind,
        status="confirmed",
        t_s=t_s,
        track_id=track_id,
        meas_id=0,
        sensor_id="radar_0",
        state=np.array([x, y, 0.0, 0.0]),
        covariance=np.eye(4) if covariance is None else covariance,
        nis=1.0,
    )


def test_the_last_row_at_an_instant_is_the_one_kept():
    final = last_estimate_per_instant(
        [row(1.0, 10.0, 0.0), row(1.0, 11.0, 0.0), row(2.0, 12.0, 0.0)], {1: 7}
    )
    assert final[(7, 1.0)].state[0] == 11.0  # after every sensor at t = 1
    assert set(final) == {(7, 1.0), (7, 2.0)}


def test_delete_rows_and_unscored_tracks_are_skipped():
    final = last_estimate_per_instant(
        [row(1.0, 10.0, 0.0), row(1.0, 99.0, 0.0, kind="delete"), row(1.0, 5.0, 5.0, track_id=2)],
        {1: 7},
    )
    assert final[(7, 1.0)].state[0] == 10.0
    assert len(final) == 1


def test_an_error_splits_along_and_across_the_line_of_sight():
    # Sensor at the origin, target due North-East at (100, 100). An estimate 3 m
    # further out and 4 m to the left (counter-clockwise) of the line of sight.
    unit = np.array([1.0, 1.0]) / math.sqrt(2.0)
    left = np.array([-unit[1], unit[0]])
    estimate_xy = np.array([100.0, 100.0]) + 3.0 * unit + 4.0 * left
    covariance = np.eye(4)
    covariance[:2, :2] = 9.0 * np.outer(unit, unit) + 0.25 * np.outer(left, left)
    final = {(1, 0.0): row(0.0, *estimate_xy, covariance=covariance)}
    truth = {(1, 0.0): np.array([100.0, 100.0, 0.0, 0.0])}

    errors = line_of_sight_errors(final, truth, (0.0, 0.0), [(1, 0.0)])

    assert errors.along_rmse_m == pytest.approx(3.0)
    assert errors.across_rmse_m == pytest.approx(4.0)
    assert errors.position_rmse_m == pytest.approx(5.0)
    assert errors.along_claimed_m == pytest.approx(3.0)
    assert errors.across_claimed_m == pytest.approx(0.5)


def test_the_axes_follow_the_sensor_not_the_origin():
    # The same error seen from a sensor due East of the target swaps the components.
    final = {(1, 0.0): row(0.0, 103.0, 0.0)}
    truth = {(1, 0.0): np.array([100.0, 0.0, 0.0, 0.0])}
    from_west = line_of_sight_errors(final, truth, (0.0, 0.0), [(1, 0.0)])
    from_south = line_of_sight_errors(final, truth, (100.0, -50.0), [(1, 0.0)])
    assert (from_west.along_rmse_m, from_west.across_rmse_m) == pytest.approx((3.0, 0.0))
    assert (from_south.along_rmse_m, from_south.across_rmse_m) == pytest.approx((0.0, 3.0))


def test_standard_error_uses_the_sample_deviation():
    mean, se = mean_and_standard_error([1.0, 2.0, 3.0, 4.0])
    assert mean == 2.5
    assert se == pytest.approx(math.sqrt(5.0 / 3.0) / 2.0)  # s = sqrt(5/3), n = 4
    with pytest.raises(ValueError):
        mean_and_standard_error([1.0])


def test_seed_lists_parse_both_ways():
    assert parse_seeds("3-6") == [3, 4, 5, 6]
    assert parse_seeds("2,9,11") == [2, 9, 11]


@pytest.mark.skipif(not TRACKER.is_file(), reason="C++ tracker not built")
def test_a_pair_is_scored_on_shared_instants_and_the_camera_helps_across_its_sight(tmp_path):
    g = run_scenario("G_single_clean", 5, tmp_path, TRACKER)
    i = run_scenario("I_radar_camera", 5, tmp_path, TRACKER)
    positions = {"radar_0": (0.0, 0.0), "camera_0": (-500.0, -50.0)}

    result = score_pair(g, i, 5, positions)

    assert result.confirmed_tracks == (1, 1)
    assert result.fused["camera_0"].samples == result.radar_only["camera_0"].samples > 500
    # A regression guard, not the measurement: docs/test-results.md records that,
    # over forty seeds. Here only that the camera's direction improves markedly.
    ratio = result.fused["camera_0"].across_rmse_m / result.radar_only["camera_0"].across_rmse_m
    assert ratio < 0.7
