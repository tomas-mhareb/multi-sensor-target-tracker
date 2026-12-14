"""Tests for the bearing-only measurement model and the extended update (V0.9).

Checked against geometry and hand-derived posteriors, not against the module's own
output. The derivation used throughout: with an isotropic position prior of variance
``sigma^2`` and no position/velocity correlation, a bearing of variance ``s_theta^2``
from range ``r`` is a position measurement of variance ``(r s_theta)^2`` across the
line of sight and of infinite variance along it. Combining two independent estimates
gives a cross-range posterior variance of ``sigma^2 c^2 / (sigma^2 + c^2)``, with
``c = r s_theta``, and leaves the along-range variance at ``sigma^2``.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from mstt.sim.motion import IDX_VX, IDX_VY, IDX_X, IDX_Y, STATE_DIM
from mstt.tracking.bearing_model import (
    MIN_BEARING_RANGE_M,
    bearing_innovation_rad,
    bearing_jacobian,
    predicted_bearing_rad,
    update_with_bearing,
)
from mstt.tracking.kalman import KalmanFilter
from mstt.tracking.radar_model import POSITION_MEASUREMENT_MATRIX

SENSOR = np.array([100.0, -50.0])


def _state(x_m: float, y_m: float, vx_mps: float = 0.0, vy_mps: float = 0.0) -> np.ndarray:
    return np.array([x_m, y_m, vx_mps, vy_mps])


def _isotropic_filter(state: np.ndarray, position_variance_m2: float) -> KalmanFilter:
    covariance = np.diag([position_variance_m2, position_variance_m2, 25.0, 25.0])
    return KalmanFilter(state, covariance, 0.0)


# --- h(x) -----------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("offset", "expected_rad"),
    [
        ((300.0, 0.0), 0.0),
        ((0.0, 300.0), math.pi / 2),
        ((-300.0, 0.0), math.pi),
        ((0.0, -300.0), -math.pi / 2),
        ((300.0, 300.0), math.pi / 4),
        ((-300.0, -300.0), -3 * math.pi / 4),
    ],
)
def test_predicted_bearing_is_measured_from_the_sensor_not_the_origin(offset, expected_rad):
    # The sensor is deliberately off the origin: a model that assumed it sat at (0, 0)
    # would pass every one of these cases with SENSOR = 0 and fail them all here.
    state = _state(SENSOR[0] + offset[0], SENSOR[1] + offset[1])
    assert predicted_bearing_rad(state, SENSOR) == pytest.approx(expected_rad, abs=1e-15)


# --- The Jacobian -----------------------------------------------------------------------


@pytest.mark.parametrize(
    "position",
    [(500.0, 200.0), (-400.0, 10.0), (-400.0, -10.0), (120.0, 900.0), (101.0, -49.0)],
)
def test_jacobian_matches_central_finite_differences(position):
    # (-400, +/-10) sit either side of due West from the sensor, where h jumps by 2 pi:
    # the differences are wrapped, as the filter's innovation is.
    state = _state(*position, 3.0, -2.0)
    step = 1e-4
    numeric = np.zeros(STATE_DIM)
    for index in range(STATE_DIM):
        ahead = state.copy()
        behind = state.copy()
        ahead[index] += step
        behind[index] -= step
        difference = predicted_bearing_rad(ahead, SENSOR) - predicted_bearing_rad(behind, SENSOR)
        numeric[index] = math.remainder(difference, 2 * math.pi) / (2 * step)

    analytic = bearing_jacobian(state, SENSOR)
    assert analytic.shape == (1, STATE_DIM)
    np.testing.assert_allclose(analytic[0], numeric, rtol=1e-6, atol=1e-12)


def test_jacobian_is_perpendicular_to_the_line_of_sight_with_size_one_over_range():
    state = _state(400.0, 350.0)
    line_of_sight = state[[IDX_X, IDX_Y]] - SENSOR
    range_m = float(np.linalg.norm(line_of_sight))
    row = bearing_jacobian(state, SENSOR)[0, [IDX_X, IDX_Y]]

    assert row @ line_of_sight == pytest.approx(0.0, abs=1e-15)
    assert np.linalg.norm(row) == pytest.approx(1.0 / range_m, rel=1e-14)
    assert bearing_jacobian(state, SENSOR)[0, IDX_VX] == 0.0
    assert bearing_jacobian(state, SENSOR)[0, IDX_VY] == 0.0


# --- The innovation ---------------------------------------------------------------------


def test_innovation_is_wrapped_across_due_west():
    # Predicted just south of due West, measured just north of it: 0.002 rad apart,
    # but -2 pi + 0.002 apart if subtracted without wrapping.
    state = _state(SENSOR[0] - 1000.0, SENSOR[1] - 1000.0 * math.tan(0.001))
    predicted = predicted_bearing_rad(state, SENSOR)
    assert predicted == pytest.approx(-math.pi + 0.001, abs=1e-12)

    innovation = bearing_innovation_rad(math.pi - 0.001, state, SENSOR)
    assert innovation == pytest.approx(-0.002, abs=1e-12)


# --- The update -------------------------------------------------------------------------


def test_linear_update_is_the_shared_update_with_nu_equal_to_z_minus_hx():
    # ADR-004 asks that the extended filter be checked against the linear one. They
    # share one update, so with a linear model the result must be identical to the
    # last bit, not merely close.
    state = _state(250.0, -80.0, 4.0, 1.0)
    covariance = np.array(
        [
            [9.0, 1.5, 2.0, 0.1],
            [1.5, 7.0, 0.2, 1.8],
            [2.0, 0.2, 4.0, 0.3],
            [0.1, 1.8, 0.3, 3.0],
        ]
    )
    measurement = np.array([253.1, -77.4])
    noise = np.array([[4.0, 0.6], [0.6, 2.5]])

    linear = KalmanFilter(state, covariance, 0.0)
    shared = KalmanFilter(state, covariance, 0.0)
    linear_report = linear.update(measurement, POSITION_MEASUREMENT_MATRIX, noise)
    shared_report = shared.update_with_innovation(
        measurement - POSITION_MEASUREMENT_MATRIX @ state, POSITION_MEASUREMENT_MATRIX, noise
    )

    assert np.array_equal(linear.state, shared.state)
    assert np.array_equal(linear.covariance, shared.covariance)
    assert linear_report.nis == shared_report.nis


def test_bearing_update_shrinks_uncertainty_across_the_line_of_sight_only():
    range_m = 400.0
    sigma_sq_m2 = 100.0
    bearing_sigma_rad = 0.002
    # Target due North-East of the sensor, so neither axis is the line of sight and
    # a model that confused x with y would show it.
    direction = np.array([1.0, 1.0]) / math.sqrt(2.0)
    across = np.array([-1.0, 1.0]) / math.sqrt(2.0)
    state = _state(*(SENSOR + range_m * direction))
    kalman = _isotropic_filter(state, sigma_sq_m2)

    update_with_bearing(kalman, predicted_bearing_rad(state, SENSOR), bearing_sigma_rad**2, SENSOR)

    position = kalman.covariance[np.ix_([IDX_X, IDX_Y], [IDX_X, IDX_Y])]
    cross_range_sq_m2 = (range_m * bearing_sigma_rad) ** 2
    expected_across = sigma_sq_m2 * cross_range_sq_m2 / (sigma_sq_m2 + cross_range_sq_m2)
    assert across @ position @ across == pytest.approx(expected_across, rel=1e-12)
    assert direction @ position @ direction == pytest.approx(sigma_sq_m2, rel=1e-12)


def test_bearing_update_moves_the_estimate_across_the_line_of_sight_by_the_derived_amount():
    range_m = 400.0
    sigma_sq_m2 = 100.0
    bearing_sigma_rad = 0.002
    innovation_rad = 0.01
    state = _state(SENSOR[0] + range_m, SENSOR[1])  # due East of the sensor
    kalman = _isotropic_filter(state, sigma_sq_m2)

    report = update_with_bearing(kalman, innovation_rad, bearing_sigma_rad**2, SENSOR)

    # A counter-clockwise surprise seen due East moves the estimate North, and only North.
    expected_m = (
        range_m * innovation_rad * sigma_sq_m2 / (sigma_sq_m2 + (range_m * bearing_sigma_rad) ** 2)
    )
    moved = kalman.state - state
    assert moved[IDX_X] == pytest.approx(0.0, abs=1e-12)
    assert moved[IDX_Y] == pytest.approx(expected_m, rel=1e-12)
    # With no position/velocity correlation in the prior, velocity cannot move.
    assert moved[IDX_VX] == 0.0
    assert moved[IDX_VY] == 0.0
    assert report.innovation.shape == (1,)
    expected_s = sigma_sq_m2 / range_m**2 + bearing_sigma_rad**2
    assert report.innovation_covariance[0, 0] == pytest.approx(expected_s, rel=1e-12)
    assert report.nis == pytest.approx(innovation_rad**2 / expected_s, rel=1e-12)


def test_bearing_nis_has_mean_one_when_the_filter_is_honest():
    # One degree of freedom, so the mean is 1, not the radar's 2. Truth is drawn from
    # the prior and the measurement from the stated noise; any error in h, H, the wrap
    # or the gain shows up as a mean away from 1. Range 400 m against a 10 m prior keeps
    # the linearization error far below the sampling error.
    rng = np.random.default_rng(20261213)
    prior_sigma_m = 10.0
    bearing_sigma_rad = 0.003
    estimate = _state(SENSOR[0] - 300.0, SENSOR[1] + 265.0)  # near due North-West
    samples = 4000
    nis_values = np.empty(samples)
    for index in range(samples):
        truth = estimate.copy()
        truth[[IDX_X, IDX_Y]] += rng.normal(0.0, prior_sigma_m, 2)
        measured = predicted_bearing_rad(truth, SENSOR) + rng.normal(0.0, bearing_sigma_rad)
        kalman = _isotropic_filter(estimate, prior_sigma_m**2)
        nis_values[index] = update_with_bearing(kalman, measured, bearing_sigma_rad**2, SENSOR).nis

    standard_error = math.sqrt(2.0 / samples)
    assert abs(nis_values.mean() - 1.0) < 3.0 * standard_error


# --- Refusals ---------------------------------------------------------------------------


def test_a_target_predicted_on_the_sensor_has_no_bearing():
    on_top = _state(SENSOR[0], SENSOR[1] + 0.5 * MIN_BEARING_RANGE_M)
    with pytest.raises(ValueError, match="undefined"):
        predicted_bearing_rad(on_top, SENSOR)
    with pytest.raises(ValueError, match="undefined"):
        bearing_jacobian(on_top, SENSOR)
    kalman = _isotropic_filter(on_top, 100.0)
    before = kalman.state
    with pytest.raises(ValueError, match="undefined"):
        update_with_bearing(kalman, 0.0, 1e-6, SENSOR)
    assert np.array_equal(kalman.state, before)


@pytest.mark.parametrize("variance", [0.0, -1e-6, math.nan])
def test_a_non_positive_bearing_variance_is_refused(variance):
    kalman = _isotropic_filter(_state(500.0, 500.0), 100.0)
    with pytest.raises(ValueError, match="positive"):
        update_with_bearing(kalman, 0.5, variance, SENSOR)


def test_shapes_are_checked():
    with pytest.raises(ValueError, match="state"):
        predicted_bearing_rad(np.zeros(3), SENSOR)
    with pytest.raises(ValueError, match="sensor_position_m"):
        predicted_bearing_rad(_state(1.0, 1.0), np.zeros(3))
    kalman = _isotropic_filter(_state(500.0, 500.0), 100.0)
    with pytest.raises(ValueError, match="innovation"):
        kalman.update_with_innovation(np.zeros(2), np.zeros((1, STATE_DIM)), np.eye(1))
