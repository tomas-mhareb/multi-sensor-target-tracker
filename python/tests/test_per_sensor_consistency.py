"""SYS-006 with more than one kind of sensor (V0.9).

A radar's NIS has two degrees of freedom and a camera's one. Pooling them was measured
on I_radar_camera at 1.4833 against a 2-dof expectation of 1.9862 -- a SYS-006 failure
produced entirely by the averaging, from a filter whose radar and camera NIS were each
on target.
"""

from __future__ import annotations

import dataclasses
import json
import math
from pathlib import Path
from statistics import NormalDist

import numpy as np
import pytest

from mstt.analysis.metrics import consistency_metrics, evaluate_run, measurement_dimensions
from mstt.io.track_jsonl import TrackEstimate
from mstt.sim.generate import generate_run, summary_as_dict
from mstt.sim.scenario import Scenario
from mstt.tracking.kalman import (
    chi_squared_interval,
    chi_squared_one_dof_truncated_moments,
    chi_squared_quantile,
)

SCENARIOS = Path(__file__).resolve().parents[2] / "config" / "scenarios"


# --- One degree of freedom ----------------------------------------------------------


@pytest.mark.parametrize("probability", [0.025, 0.5, 0.95, 0.99, 0.999, 0.9999])
def test_the_one_dof_quantile_agrees_with_an_independent_normal_inverse(probability):
    # chi-squared(1) is Z^2, so its quantile is the square of a two-sided normal one.
    # NormalDist is a separate implementation (an inverse-CDF rational approximation),
    # not the erf bisection under test.
    reference = NormalDist().inv_cdf((1.0 + probability) / 2.0) ** 2
    assert chi_squared_quantile(probability, 1) == pytest.approx(reference, rel=1e-12)


def test_three_degrees_of_freedom_are_still_refused():
    with pytest.raises(ValueError, match="1 or positive and even"):
        chi_squared_quantile(0.95, 3)


def test_the_one_dof_interval_holds_its_mass():
    lower, upper = chi_squared_interval(1, 0.95)
    assert math.erf(math.sqrt(upper / 2)) - math.erf(math.sqrt(lower / 2)) == pytest.approx(0.95)


@pytest.mark.parametrize(
    ("probability", "mean", "variance"),
    [  # numerical quadrature of the truncated density, 2,000,001 points
        (0.99, 0.924755899, 1.419857397),
        (0.999, 0.988292508, 1.861391796),
        (0.9999, 0.998396365, 1.974120051),
    ],
)
def test_one_dof_truncated_moments_match_quadrature(probability, mean, variance):
    got_mean, got_variance = chi_squared_one_dof_truncated_moments(probability)
    assert got_mean == pytest.approx(mean, abs=2e-9)
    assert got_variance == pytest.approx(variance, abs=2e-9)


def test_one_dof_truncated_moments_tend_to_the_ungated_ones():
    mean, variance = chi_squared_one_dof_truncated_moments(1.0 - 1e-12)
    assert mean == pytest.approx(1.0, abs=1e-9)
    assert variance == pytest.approx(2.0, abs=1e-8)


# --- Scoring per sensor -------------------------------------------------------------


def _update(sensor_id: str, nis: float) -> TrackEstimate:
    return TrackEstimate(
        kind="update",
        status="confirmed",
        t_s=0.0,
        track_id=1,
        meas_id=0,
        sensor_id=sensor_id,
        state=np.zeros(4),
        covariance=np.eye(4),
        nis=nis,
    )


def test_a_sensor_filter_scores_only_that_sensor():
    estimates = [_update("radar_0", 2.0), _update("camera_0", 1.0), _update("camera_0", 1.0)]
    camera = consistency_metrics(estimates, degrees_of_freedom=1, sensor_ids={"camera_0"})
    assert camera.samples == 2
    assert camera.mean_nis == 1.0
    assert camera.expected_mean_nis == 1.0
    assert camera.degrees_of_freedom == 1


def test_a_camera_block_is_judged_against_one_degree_of_freedom():
    camera = consistency_metrics(
        [_update("camera_0", 1.0)] * 50,
        gate_probability=0.999,
        degrees_of_freedom=1,
        sensor_ids={"camera_0"},
    )
    assert camera.expected_mean_nis == pytest.approx(0.988292508, abs=2e-9)
    assert camera.interval == pytest.approx(chi_squared_interval(1, 0.95))


@pytest.fixture(scope="module")
def scenario_i(tmp_path_factory):
    """Scenario I run through the C++ tracker, or skipped if the tracker is not built."""
    tracker = Path(__file__).resolve().parents[2] / "build" / "apps" / "tracker"
    if not tracker.is_file():
        pytest.skip("C++ tracker not built")
    import subprocess

    run = tmp_path_factory.mktemp("I")
    summary = generate_run(Scenario.from_yaml(SCENARIOS / "I_radar_camera.yaml"), run)
    (run / "run_summary.json").write_text(json.dumps(summary_as_dict(summary)))
    subprocess.run([str(tracker), "--run", str(run)], check=True, capture_output=True)
    return run


def test_measurement_dimensions_come_from_the_rows(scenario_i):
    assert measurement_dimensions(scenario_i) == {"radar_0": 2, "camera_0": 1}


def test_scenario_i_is_scored_per_sensor_and_passes(scenario_i):
    metrics = evaluate_run(scenario_i)
    assert set(metrics.consistency_by_sensor) == {"radar_0", "camera_0"}
    assert metrics.consistency_by_sensor["camera_0"].degrees_of_freedom == 1
    # The radar block is exactly what `consistency` has always reported.
    assert metrics.consistency_by_sensor["radar_0"] == metrics.consistency
    for block in metrics.consistency_by_sensor.values():
        assert abs(block.mean_nis_deviation_se) < 3.0, block
    assert metrics.meets_sys_006


def test_one_failing_sensor_fails_sys_006(scenario_i):
    metrics = evaluate_run(scenario_i)
    failing = dataclasses.replace(
        metrics.consistency_by_sensor["camera_0"], fraction_inside_interval=0.5
    )
    broken = dataclasses.replace(
        metrics,
        consistency_by_sensor={**metrics.consistency_by_sensor, "camera_0": failing},
    )
    assert metrics.consistency.meets_sys_006  # the radar alone still passes
    assert not broken.meets_sys_006


def test_the_track_plot_draws_a_camera_run(scenario_i, tmp_path):
    # It crashed on the first camera run with KeyError 'range_m', as plot_run had.
    from mstt.viz.plot_tracks import plot_tracks  # noqa: PLC0415  (matplotlib is slow)

    output = plot_tracks(scenario_i, tmp_path / "tracks.png")
    assert output.stat().st_size > 10_000
