"""Tests for the pinhole camera model and the image-column update (V0.9).

Hand-derived throughout. The key relation: near a column ``u`` at ``alpha`` off the
boresight, a column noise ``s_u`` is a bearing noise of ``s_u cos^2(alpha) / f_x``,
because ``du/dalpha = -f_x / cos^2(alpha)``. So with an isotropic position prior the
cross-range posterior variance is ``sigma^2 c^2 / (sigma^2 + c^2)`` with
``c = r s_u cos^2(alpha) / f_x``, and the along-range variance is unchanged.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from mstt.sim.motion import IDX_X, IDX_Y, STATE_DIM
from mstt.tracking.bearing_model import bearing_jacobian, predicted_bearing_rad
from mstt.tracking.camera_model import (
    PinholeCamera,
    column_jacobian,
    off_boresight_rad,
    predicted_column_px,
    update_with_column,
)
from mstt.tracking.kalman import KalmanFilter

FOCAL_PX = 800.0
CENTRE_PX = 640.0
WIDTH_PX = 1280.0
HALF_FIELD_OF_VIEW_RAD = math.atan2(CENTRE_PX, FOCAL_PX)  # 38.66 deg
EAST_CAMERA = PinholeCamera((100.0, -50.0), 0.0, FOCAL_PX, CENTRE_PX, WIDTH_PX)


def _camera(boresight_rad: float) -> PinholeCamera:
    return PinholeCamera((100.0, -50.0), boresight_rad, FOCAL_PX, CENTRE_PX, WIDTH_PX)


def _at(camera: PinholeCamera, bearing_rad: float, range_m: float) -> np.ndarray:
    """A stationary state at a bearing and range from the camera."""
    x_m = camera.position_m[0] + range_m * math.cos(bearing_rad)
    y_m = camera.position_m[1] + range_m * math.sin(bearing_rad)
    return np.array([x_m, y_m, 0.0, 0.0])


def _isotropic_filter(state: np.ndarray, position_variance_m2: float) -> KalmanFilter:
    covariance = np.diag([position_variance_m2, position_variance_m2, 25.0, 25.0])
    return KalmanFilter(state, covariance, 0.0)


# --- h(x) -----------------------------------------------------------------------------


def test_a_target_on_the_boresight_is_at_the_principal_point():
    assert predicted_column_px(_at(EAST_CAMERA, 0.0, 400.0), EAST_CAMERA) == pytest.approx(
        CENTRE_PX, abs=1e-12
    )


def test_a_target_to_the_left_of_the_boresight_is_left_of_centre():
    # Camera faces East; 5 degrees counter-clockwise is to its left, so u < c_x.
    state = _at(EAST_CAMERA, math.radians(5.0), 400.0)
    expected = CENTRE_PX - FOCAL_PX * math.tan(math.radians(5.0))  # 570.0093...
    assert predicted_column_px(state, EAST_CAMERA) == pytest.approx(expected, abs=1e-9)
    assert expected < CENTRE_PX


@pytest.mark.parametrize(
    ("bearing_deg", "left_of_centre"),
    [(-179.0, True), (179.0, False)],
)
def test_a_west_facing_camera_sees_south_on_its_left_and_north_on_its_right(
    bearing_deg, left_of_centre
):
    # Facing West, the camera's left is South. The two targets straddle the +/-pi
    # discontinuity in bearing, which is exactly where an off-boresight angle formed
    # by careless subtraction would go wrong.
    camera = _camera(math.pi)
    column = predicted_column_px(_at(camera, math.radians(bearing_deg), 300.0), camera)
    assert (column < CENTRE_PX) is left_of_centre
    assert abs(column - CENTRE_PX) == pytest.approx(FOCAL_PX * math.tan(math.radians(1.0)))


@pytest.mark.parametrize("boresight_deg", [0.0, 37.0, 180.0, -100.0])
@pytest.mark.parametrize("offset_deg", [-30.0, -2.0, 0.0, 11.0, 38.0])
def test_adr_003_inversion_recovers_the_bearing_from_the_column(boresight_deg, offset_deg):
    camera = _camera(math.radians(boresight_deg))
    state = _at(camera, math.radians(boresight_deg + offset_deg), 250.0)
    column = predicted_column_px(state, camera)
    # ADR-003: theta_cam = atan2(u - c_x, f_x), measured clockwise from the boresight.
    recovered = camera.boresight_rad - math.atan2(column - CENTRE_PX, FOCAL_PX)
    assert math.remainder(
        recovered - predicted_bearing_rad(state, camera.position), 2 * math.pi
    ) == (pytest.approx(0.0, abs=1e-12))


# --- The Jacobian -----------------------------------------------------------------------


@pytest.mark.parametrize(
    ("boresight_deg", "bearing_deg"),
    [(0.0, 0.0), (0.0, 25.0), (90.0, 60.0), (180.0, -175.0), (180.0, 175.0), (-45.0, -80.0)],
)
def test_jacobian_matches_central_finite_differences(boresight_deg, bearing_deg):
    camera = _camera(math.radians(boresight_deg))
    state = _at(camera, math.radians(bearing_deg), 350.0)
    state[2:] = [4.0, -3.0]
    step = 1e-4
    numeric = np.zeros(STATE_DIM)
    for index in range(STATE_DIM):
        ahead = state.copy()
        behind = state.copy()
        ahead[index] += step
        behind[index] -= step
        numeric[index] = (
            predicted_column_px(ahead, camera) - predicted_column_px(behind, camera)
        ) / (2 * step)

    np.testing.assert_allclose(column_jacobian(state, camera)[0], numeric, rtol=1e-6, atol=1e-9)


def test_jacobian_is_the_bearing_jacobian_scaled_by_the_column_rate():
    alpha = math.radians(20.0)
    state = _at(EAST_CAMERA, alpha, 300.0)
    expected = -FOCAL_PX / math.cos(alpha) ** 2 * bearing_jacobian(state, EAST_CAMERA.position)
    np.testing.assert_allclose(column_jacobian(state, EAST_CAMERA), expected, rtol=1e-14)


# --- The update -------------------------------------------------------------------------


@pytest.mark.parametrize("alpha_deg", [0.0, 20.0, -35.0])
def test_column_update_shrinks_uncertainty_across_the_line_of_sight_only(alpha_deg):
    alpha = math.radians(alpha_deg)
    range_m = 400.0
    sigma_sq_m2 = 100.0
    column_sigma_px = 1.5
    state = _at(EAST_CAMERA, alpha, range_m)
    kalman = _isotropic_filter(state, sigma_sq_m2)

    update_with_column(
        kalman, predicted_column_px(state, EAST_CAMERA), column_sigma_px**2, EAST_CAMERA
    )

    along = np.array([math.cos(alpha), math.sin(alpha)])
    across = np.array([-math.sin(alpha), math.cos(alpha)])
    position = kalman.covariance[np.ix_([IDX_X, IDX_Y], [IDX_X, IDX_Y])]
    cross_range_sq_m2 = (range_m * column_sigma_px * math.cos(alpha) ** 2 / FOCAL_PX) ** 2
    expected_across = sigma_sq_m2 * cross_range_sq_m2 / (sigma_sq_m2 + cross_range_sq_m2)
    assert across @ position @ across == pytest.approx(expected_across, rel=1e-12)
    assert along @ position @ along == pytest.approx(sigma_sq_m2, rel=1e-12)


def test_a_detection_right_of_the_prediction_moves_the_estimate_clockwise():
    # Facing East, a target seen 4 px right of where it was expected is a little
    # clockwise of the prediction -- South -- by 4/f_x rad, weighted by the gain.
    range_m = 400.0
    sigma_sq_m2 = 100.0
    column_sigma_px = 1.0
    state = _at(EAST_CAMERA, 0.0, range_m)
    kalman = _isotropic_filter(state, sigma_sq_m2)

    report = update_with_column(kalman, CENTRE_PX + 4.0, column_sigma_px**2, EAST_CAMERA)

    cross_range_sq_m2 = (range_m * column_sigma_px / FOCAL_PX) ** 2
    expected_south_m = (range_m * 4.0 / FOCAL_PX) * sigma_sq_m2 / (sigma_sq_m2 + cross_range_sq_m2)
    moved = kalman.state - state
    assert moved[IDX_X] == pytest.approx(0.0, abs=1e-12)
    assert moved[IDX_Y] == pytest.approx(-expected_south_m, rel=1e-12)
    assert report.innovation[0] == pytest.approx(4.0, abs=1e-12)


def test_column_nis_has_mean_one_when_the_filter_is_honest():
    rng = np.random.default_rng(20261214)
    camera = _camera(math.radians(30.0))
    estimate = _at(camera, math.radians(45.0), 350.0)  # 15 deg off the boresight
    prior_sigma_m = 8.0
    column_sigma_px = 1.5
    samples = 4000
    nis_values = np.empty(samples)
    for index in range(samples):
        truth = estimate.copy()
        truth[[IDX_X, IDX_Y]] += rng.normal(0.0, prior_sigma_m, 2)
        measured = predicted_column_px(truth, camera) + rng.normal(0.0, column_sigma_px)
        kalman = _isotropic_filter(estimate, prior_sigma_m**2)
        nis_values[index] = update_with_column(kalman, measured, column_sigma_px**2, camera).nis

    assert abs(nis_values.mean() - 1.0) < 3.0 * math.sqrt(2.0 / samples)


# --- Refusals ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("bearing_deg", "reason"),
    [
        (90.5, "behind the camera"),
        (135.0, "behind the camera"),
        (180.0, "behind the camera"),
        (-91.0, "behind the camera"),
        (39.0, "field of view"),
        (-39.0, "field of view"),
        (85.0, "field of view"),
        (89.9999, "field of view"),
    ],
)
def test_a_target_the_camera_cannot_image_has_no_column(bearing_deg, reason):
    # Behind: tan would return a column mirrored through the centre. Beside: toward
    # 90 deg the NIS of any detection tends to zero, so a track there would gate
    # against detections it cannot have produced. Both are refused, and refusing
    # leaves the filter untouched.
    state = _at(EAST_CAMERA, math.radians(bearing_deg), 300.0)
    with pytest.raises(ValueError, match=reason):
        predicted_column_px(state, EAST_CAMERA)
    with pytest.raises(ValueError, match=reason):
        column_jacobian(state, EAST_CAMERA)
    kalman = _isotropic_filter(state, 100.0)
    before = kalman.state
    with pytest.raises(ValueError, match=reason):
        update_with_column(kalman, CENTRE_PX, 1.0, EAST_CAMERA)
    assert np.array_equal(kalman.state, before)


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_the_field_of_view_ends_at_the_edge_of_the_image(sign):
    just_inside = _at(EAST_CAMERA, sign * (HALF_FIELD_OF_VIEW_RAD - 1e-9), 300.0)
    just_outside = _at(EAST_CAMERA, sign * (HALF_FIELD_OF_VIEW_RAD + 1e-9), 300.0)
    edge_px = 0.0 if sign > 0 else WIDTH_PX
    assert predicted_column_px(just_inside, EAST_CAMERA) == pytest.approx(edge_px, abs=1e-5)
    with pytest.raises(ValueError, match="field of view"):
        predicted_column_px(just_outside, EAST_CAMERA)


def test_off_boresight_angle_is_reported_wrapped():
    camera = _camera(math.pi)
    assert off_boresight_rad(_at(camera, math.radians(-179.0), 300.0), camera) == pytest.approx(
        math.radians(1.0), abs=1e-12
    )


@pytest.mark.parametrize("variance", [0.0, -1.0, math.nan])
def test_a_non_positive_column_variance_is_refused(variance):
    kalman = _isotropic_filter(_at(EAST_CAMERA, 0.0, 300.0), 100.0)
    with pytest.raises(ValueError, match="positive"):
        update_with_column(kalman, CENTRE_PX, variance, EAST_CAMERA)


@pytest.mark.parametrize(
    ("focal", "centre", "width", "boresight", "match"),
    [
        (0.0, 640.0, 1280.0, 0.0, "focal_length_px"),
        (-800.0, 640.0, 1280.0, 0.0, "focal_length_px"),
        (800.0, math.inf, 1280.0, 0.0, "principal_point_px"),
        (800.0, 1300.0, 1280.0, 0.0, "principal_point_px"),
        (800.0, 640.0, 0.0, 0.0, "image_width_px"),
        (800.0, 640.0, math.inf, 0.0, "image_width_px"),
        (800.0, 640.0, 1280.0, math.nan, "boresight_rad"),
    ],
)
def test_an_impossible_camera_is_refused(focal, centre, width, boresight, match):
    with pytest.raises(ValueError, match=match):
        PinholeCamera((0.0, 0.0), boresight, focal, centre, width)
