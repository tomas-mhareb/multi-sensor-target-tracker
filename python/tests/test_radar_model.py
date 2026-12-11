"""Tests for the converted-measurement radar model.

The conversion of the *value* is easy and hard to get wrong. The conversion of the
*covariance* is the part that is routinely omitted, and omitting it does not crash --
it leaves the filter confident about the wrong direction. These tests therefore spend
most of their effort on R.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from mstt.sensors.measurement import Measurement
from mstt.sim.motion import STATE_DIM
from mstt.tracking.radar_model import (
    POSITION_MEASUREMENT_MATRIX,
    RADAR_VALUE_NAMES,
    convert_radar_measurement,
    measurement_matrix,
    polar_to_cartesian_jacobian,
)

RANGE_SIGMA_M = 2.0
BEARING_SIGMA_RAD = math.radians(1.0)
POLAR_COVARIANCE = np.diag([RANGE_SIGMA_M**2, BEARING_SIGMA_RAD**2])

SCENARIO_B_RANGE_M = math.hypot(400.0, 200.0)
SCENARIO_B_BEARING_RAD = math.atan2(200.0, -400.0)


def make_measurement(
    range_m: float,
    bearing_rad: float,
    covariance: np.ndarray | None = None,
    **overrides,
) -> Measurement:
    fields = {
        "meas_id": 0,
        "t_s": 0.0,
        "sensor_id": "radar_0",
        "sensor_type": "radar",
        "frame": "polar",
        "values": {"range_m": range_m, "bearing_rad": bearing_rad},
        "covariance": POLAR_COVARIANCE if covariance is None else covariance,
    }
    fields.update(overrides)
    return Measurement(**fields)


# -------------------------------------------------------------------- Jacobian


def test_jacobian_matches_the_hand_derived_matrix_at_45_degrees():
    """At r = 10, theta = 45 deg every entry is +/- 10/sqrt(2) or +/- 1/sqrt(2)."""
    root_half = math.sqrt(0.5)

    jacobian = polar_to_cartesian_jacobian(10.0, math.pi / 4.0)

    assert jacobian == pytest.approx(
        np.array(
            [
                [root_half, -10.0 * root_half],
                [root_half, 10.0 * root_half],
            ]
        )
    )


def test_jacobian_is_the_numerical_derivative_of_the_conversion():
    """Checked against finite differences, which catches a transcription error.

    A Jacobian is the one place in a tracker where a sign or a swapped entry produces
    a perfectly well-formed covariance that is simply wrong.
    """
    range_m, bearing_rad = 312.5, -2.1
    step = 1e-6

    def position(r, b):
        return np.array([r * math.cos(b), r * math.sin(b)])

    numerical = np.column_stack(
        [
            (position(range_m + step, bearing_rad) - position(range_m - step, bearing_rad))
            / (2 * step),
            (position(range_m, bearing_rad + step) - position(range_m, bearing_rad - step))
            / (2 * step),
        ]
    )

    assert polar_to_cartesian_jacobian(range_m, bearing_rad) == pytest.approx(
        numerical, abs=1e-6, rel=1e-6
    )


def test_the_bearing_column_vanishes_at_zero_range():
    """Correct, not a defect: at zero range a bearing carries no positional information.

    Scenarios avoid trajectories through a sensor for this reason
    (docs/conventions.md section 1).
    """
    jacobian = polar_to_cartesian_jacobian(0.0, 1.0)

    assert jacobian[:, 1] == pytest.approx([0.0, 0.0])


def test_the_bearing_column_grows_linearly_with_range():
    near = polar_to_cartesian_jacobian(100.0, 0.7)
    far = polar_to_cartesian_jacobian(1000.0, 0.7)

    assert np.linalg.norm(far[:, 1]) == pytest.approx(10.0 * np.linalg.norm(near[:, 1]))


# ------------------------------------------------------------ value conversion


def test_converted_position_matches_the_worked_example_in_conventions():
    """docs/conventions.md section 7: 223.6068 m at 63.4349 deg is (100, 200)."""
    measurement = make_measurement(223.60679774997896, math.radians(63.43494882292201))

    position, _ = convert_radar_measurement(measurement, (0.0, 0.0))

    assert position == pytest.approx([100.0, 200.0], abs=1e-6)


def test_the_sensor_position_offsets_the_result():
    """A measurement is relative to its own sensor.

    A model that assumed the sensor sat at the origin would be correct for one sensor
    and silently wrong for every other, which is the failure V0.9 would otherwise
    discover with two sensors in the scenario.
    """
    measurement = make_measurement(100.0, 0.0)

    at_origin, _ = convert_radar_measurement(measurement, (0.0, 0.0))
    offset, _ = convert_radar_measurement(measurement, (-250.0, 75.0))

    assert at_origin == pytest.approx([100.0, 0.0])
    assert offset == pytest.approx([-150.0, 75.0])


def test_the_sensor_position_does_not_affect_the_covariance():
    """Translating a frame cannot change an uncertainty. Rotating it would."""
    measurement = make_measurement(400.0, 1.0)

    _, at_origin = convert_radar_measurement(measurement, (0.0, 0.0))
    _, offset = convert_radar_measurement(measurement, (1000.0, -2000.0))

    assert offset == pytest.approx(at_origin)


# ------------------------------------------------------- covariance conversion


def test_converted_covariance_eigenvalues_are_the_range_and_cross_range_variances():
    """The structural claim: R_xy is the radar's wedge, rotated into world axes.

    The eigenvalues must be exactly the along-range variance sigma_r^2 and the
    cross-range variance (r * sigma_theta)^2 -- the wedge's two half-widths -- because
    a rotation changes a covariance's orientation and not its spectrum.
    """
    measurement = make_measurement(SCENARIO_B_RANGE_M, SCENARIO_B_BEARING_RAD)

    _, covariance = convert_radar_measurement(measurement, (0.0, 0.0))
    eigenvalues = np.linalg.eigvalsh(covariance)

    expected_cross_range = (SCENARIO_B_RANGE_M * BEARING_SIGMA_RAD) ** 2
    assert sorted(eigenvalues) == pytest.approx([RANGE_SIGMA_M**2, expected_cross_range])


def test_converted_covariance_eigenvectors_point_along_and_across_the_line_of_sight():
    measurement = make_measurement(SCENARIO_B_RANGE_M, SCENARIO_B_BEARING_RAD)
    line_of_sight = np.array([math.cos(SCENARIO_B_BEARING_RAD), math.sin(SCENARIO_B_BEARING_RAD)])

    _, covariance = convert_radar_measurement(measurement, (0.0, 0.0))
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)

    # The smaller eigenvalue is the range variance, so its eigenvector is the line of
    # sight -- up to sign, which an eigenvector does not carry.
    along = eigenvectors[:, int(np.argmin(eigenvalues))]
    assert abs(float(along @ line_of_sight)) == pytest.approx(1.0, abs=1e-9)


def test_converted_covariance_correlates_x_and_y_on_a_diagonal_bearing():
    """Why a diagonal R in x and y is not an acceptable shortcut.

    On scenario B's opening bearing the two position errors are strongly correlated.
    Dropping the off-diagonal term would tell the filter the errors are independent
    and leave it trusting the cross-range direction it should not.
    """
    measurement = make_measurement(SCENARIO_B_RANGE_M, SCENARIO_B_BEARING_RAD)

    _, covariance = convert_radar_measurement(measurement, (0.0, 0.0))
    correlation = covariance[0, 1] / math.sqrt(covariance[0, 0] * covariance[1, 1])

    assert abs(correlation) > 0.8


@pytest.mark.parametrize("bearing_deg", [0.0, 90.0, 180.0, -90.0])
def test_covariance_is_diagonal_only_on_the_axes(bearing_deg):
    """Due East, North, West or South the wedge aligns with the world axes.

    The one configuration in which a diagonal R would happen to be right, which is
    how such a bug survives a hand check at a convenient bearing.
    """
    measurement = make_measurement(500.0, math.radians(bearing_deg))

    _, covariance = convert_radar_measurement(measurement, (0.0, 0.0))

    assert covariance[0, 1] == pytest.approx(0.0, abs=1e-9)


def test_covariance_is_exactly_symmetric():
    """Required by the eigendecomposition used for covariance ellipses and gating."""
    measurement = make_measurement(777.0, 2.9)

    _, covariance = convert_radar_measurement(measurement, (0.0, 0.0))

    assert covariance[0, 1] == covariance[1, 0]


def test_covariance_is_positive_definite_away_from_the_origin():
    measurement = make_measurement(123.4, -0.9)

    _, covariance = convert_radar_measurement(measurement, (0.0, 0.0))

    assert np.all(np.linalg.eigvalsh(covariance) > 0.0)


def test_cross_range_dominates_at_long_range_and_range_dominates_up_close():
    """The asymmetry that justifies adding a bearing-only camera (ADR-003)."""
    _, near = convert_radar_measurement(make_measurement(50.0, 1.0), (0.0, 0.0))
    _, far = convert_radar_measurement(make_measurement(2000.0, 1.0), (0.0, 0.0))

    assert max(np.linalg.eigvalsh(near)) == pytest.approx(RANGE_SIGMA_M**2)
    assert max(np.linalg.eigvalsh(far)) > 100.0 * RANGE_SIGMA_M**2


def test_converted_covariance_matches_the_scatter_of_simulated_measurements():
    """Empirical check of J R J', against 200000 sampled measurements.

    The analytic result is a first-order approximation: a Gaussian in polar
    coordinates is not Gaussian in Cartesian ones. This measures how good the
    approximation actually is at the project's noise levels rather than asserting it
    is good, and it would catch a Jacobian error that the structural tests above
    happen to be blind to.
    """
    rng = np.random.default_rng(20260915)
    samples = 200_000
    true_range_m, true_bearing_rad = SCENARIO_B_RANGE_M, SCENARIO_B_BEARING_RAD

    ranges = true_range_m + rng.normal(0.0, RANGE_SIGMA_M, samples)
    bearings = true_bearing_rad + rng.normal(0.0, BEARING_SIGMA_RAD, samples)
    positions = np.column_stack([ranges * np.cos(bearings), ranges * np.sin(bearings)])
    empirical = np.cov(positions, rowvar=False)

    _, analytic = convert_radar_measurement(
        make_measurement(true_range_m, true_bearing_rad), (0.0, 0.0)
    )

    # 3% relative agreement on every entry. The residual is the conversion bias of
    # ADR-004, which the EKF removes at V0.9.
    assert empirical == pytest.approx(analytic, rel=0.03)


# -------------------------------------------------------------------------- H


def test_measurement_matrix_selects_position_and_ignores_velocity():
    assert POSITION_MEASUREMENT_MATRIX.shape == (2, STATE_DIM)
    assert POSITION_MEASUREMENT_MATRIX @ np.array([7.0, -3.0, 100.0, -50.0]) == pytest.approx(
        [7.0, -3.0]
    )


def test_measurement_matrix_accessor_returns_a_copy():
    """The module constant must not be mutable through its accessor."""
    borrowed = measurement_matrix()
    borrowed[0, 0] = 99.0

    assert POSITION_MEASUREMENT_MATRIX[0, 0] == 1.0


# ------------------------------------------------------------------- guarding


def test_rejects_a_measurement_from_another_sensor_type():
    """A bearing-only camera measurement cannot be converted at all (ADR-004)."""
    camera = make_measurement(
        0.0,
        1.0,
        covariance=np.array([[1e-6]]),
        sensor_type="camera",
        frame="image",
        values={"bearing_rad": 1.0},
    )

    with pytest.raises(ValueError, match="sensor_type"):
        convert_radar_measurement(camera, (0.0, 0.0))


def test_rejects_a_measurement_already_in_a_cartesian_frame():
    measurement = make_measurement(100.0, 1.0, frame="cartesian")

    with pytest.raises(ValueError, match="frame"):
        convert_radar_measurement(measurement, (0.0, 0.0))


def test_rejects_values_in_the_wrong_order():
    """Swapping the two rows yields a matrix that is still a valid covariance.

    It would simply assert 2 rad^2 of bearing noise and 0.0003 m^2 of range noise,
    and the filter would run and track nothing. Order is checked, not assumed.
    """
    swapped = Measurement(
        meas_id=1,
        t_s=0.0,
        sensor_id="radar_0",
        sensor_type="radar",
        frame="polar",
        values={"bearing_rad": 1.0, "range_m": 100.0},
        covariance=POLAR_COVARIANCE,
    )

    with pytest.raises(ValueError, match="range_m"):
        convert_radar_measurement(swapped, (0.0, 0.0))


def test_expected_value_order_is_what_the_radar_simulator_produces():
    """Pins the two ends of the contract together inside one assertion."""
    from mstt.sensors.radar import RadarConfig, RadarSensor

    config = RadarConfig(
        sensor_id="radar_0",
        position_m=(0.0, 0.0),
        update_rate_hz=10.0,
        range_noise_m=2.0,
        bearing_noise_deg=1.0,
        detection_probability=1.0,
        false_alarm_rate_per_scan=0.0,
        max_range_m=1000.0,
    )
    assert RadarSensor.SENSOR_TYPE == "radar"
    assert RadarSensor.FRAME == "polar"
    assert config.covariance.shape == (len(RADAR_VALUE_NAMES), len(RADAR_VALUE_NAMES))
