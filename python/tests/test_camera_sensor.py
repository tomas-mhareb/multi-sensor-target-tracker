"""Tests for the simulated camera (V0.9).

The projection is checked against the tracker's camera model, which was derived a
different way (through the angle off boresight rather than forward/left distances).
Agreement between two independent derivations is the point; see the module docstring.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from mstt.sensors.camera import CameraConfig, CameraSensor
from mstt.sensors.radar import FALSE_ALARM_TARGET_ID
from mstt.sim.target import Target
from mstt.sim.world import WorldState
from mstt.tracking.camera_model import PinholeCamera, predicted_column_px


def make_config(**overrides) -> CameraConfig:
    params = {
        "sensor_id": "camera_0",
        "position_m": (100.0, -50.0),
        "boresight_deg": 30.0,
        "focal_length_px": 800.0,
        "principal_point_px": 640.0,
        "image_width_px": 1280.0,
        "update_rate_hz": 10.0,
        "column_noise_px": 1.5,
        "detection_probability": 1.0,
        "false_alarm_rate_per_scan": 0.0,
        "max_range_m": 1000.0,
    }
    params.update(overrides)
    return CameraConfig(**params)


def make_state(positions, t_s=0.0) -> WorldState:
    targets = tuple(
        Target.from_position_velocity(i, pos, (0.0, 0.0)) for i, pos in enumerate(positions, 1)
    )
    return WorldState(t_s=t_s, targets=targets)


def point_at(config: CameraConfig, alpha_deg: float, range_m: float) -> tuple[float, float]:
    """A point alpha_deg left of the boresight, range_m from the camera."""
    bearing = config.boresight_rad + math.radians(alpha_deg)
    return (
        config.position_m[0] + range_m * math.cos(bearing),
        config.position_m[1] + range_m * math.sin(bearing),
    )


def tracker_camera(config: CameraConfig) -> PinholeCamera:
    return PinholeCamera(
        position_m=config.position_m,
        boresight_rad=config.boresight_rad,
        focal_length_px=config.focal_length_px,
        principal_point_px=config.principal_point_px,
        image_width_px=config.image_width_px,
    )


# --- Projection ---------------------------------------------------------------------


@pytest.mark.parametrize("boresight_deg", [0.0, 30.0, 90.0, 180.0, -135.0])
@pytest.mark.parametrize("alpha_deg", [-38.0, -20.0, -1.0, 0.0, 5.0, 25.0, 38.0])
def test_projection_agrees_with_the_tracker_model(boresight_deg, alpha_deg):
    config = make_config(boresight_deg=boresight_deg)
    x, y = point_at(config, alpha_deg, 400.0)
    simulated = CameraSensor(config, np.random.default_rng(0)).true_column_px(x, y)
    modelled = predicted_column_px(np.array([x, y, 0.0, 0.0]), tracker_camera(config))
    assert simulated == pytest.approx(modelled, rel=1e-12, abs=1e-9)


def test_a_point_on_the_boresight_projects_to_the_principal_point():
    config = make_config(principal_point_px=500.0)
    x, y = point_at(config, 0.0, 300.0)
    assert CameraSensor(config, np.random.default_rng(0)).true_column_px(x, y) == pytest.approx(
        500.0
    )


def test_a_point_to_the_left_has_a_smaller_column():
    config = make_config()
    sensor = CameraSensor(config, np.random.default_rng(0))
    assert sensor.true_column_px(*point_at(config, 10.0, 300.0)) < 640.0
    assert sensor.true_column_px(*point_at(config, -10.0, 300.0)) > 640.0


@pytest.mark.parametrize(
    ("alpha_deg", "range_m"),
    [(39.0, 300.0), (-39.0, 300.0), (90.0, 300.0), (135.0, 300.0), (180.0, 300.0), (0.0, 1001.0)],
)
def test_points_it_cannot_image_have_no_column(alpha_deg, range_m):
    config = make_config()
    sensor = CameraSensor(config, np.random.default_rng(0))
    assert sensor.true_column_px(*point_at(config, alpha_deg, range_m)) is None


# --- Scans --------------------------------------------------------------------------


def test_a_scan_writes_one_pixel_column_per_visible_target():
    config = make_config()
    state = make_state([point_at(config, 5.0, 300.0), point_at(config, 120.0, 300.0)], t_s=2.5)
    result = CameraSensor(config, np.random.default_rng(1)).scan(state, first_meas_id=7)

    assert len(result.measurements) == 1
    (measurement,) = result.measurements
    assert result.truth_target_ids == (1,)
    assert measurement.meas_id == 7
    assert measurement.t_s == 2.5
    assert measurement.sensor_type == "camera"
    assert measurement.frame == "image"
    assert measurement.value_names == ("u_px",)
    np.testing.assert_array_equal(measurement.covariance, [[1.5**2]])


def test_column_noise_has_the_configured_spread():
    config = make_config(column_noise_px=2.0)
    point = point_at(config, 3.0, 300.0)
    sensor = CameraSensor(config, np.random.default_rng(2))
    truth = sensor.true_column_px(*point)
    errors = np.array(
        [
            sensor.scan(make_state([point]), 0).measurements[0].values["u_px"] - truth
            for _ in range(4000)
        ]
    )
    # Standard error of the mean is 2 / sqrt(4000) = 0.032 px; of the std, about 0.022.
    assert abs(errors.mean()) < 0.13
    assert errors.std() == pytest.approx(2.0, abs=0.09)


def test_detection_probability_is_honoured():
    config = make_config(detection_probability=0.7)
    sensor = CameraSensor(config, np.random.default_rng(3))
    state = make_state([point_at(config, 0.0, 300.0)])
    detected = sum(len(sensor.scan(state, 0).measurements) for _ in range(5000))
    # Binomial(5000, 0.7): standard deviation 32, so +/- 4.5 sigma is 145.
    assert abs(detected - 3500) < 145


def test_false_alarms_are_spread_across_the_image_and_labelled():
    config = make_config(false_alarm_rate_per_scan=3.0)
    sensor = CameraSensor(config, np.random.default_rng(4))
    columns = []
    for _ in range(2000):
        result = sensor.scan(make_state([]), 0)
        assert set(result.truth_target_ids) <= {FALSE_ALARM_TARGET_ID}
        columns.extend(m.values["u_px"] for m in result.measurements)
    # Poisson(3) over 2000 frames: mean count 6000, standard deviation 77.
    assert abs(len(columns) - 6000) < 350
    assert min(columns) >= 0.0 and max(columns) <= 1280.0
    assert np.mean(columns) == pytest.approx(640.0, abs=15.0)


def test_a_noisy_column_off_the_image_is_not_reported():
    # A target 0.01 px inside the right edge, with 50 px of noise, lands off the image
    # about half the time. Those detections must vanish, not be reported past the edge.
    config = make_config(column_noise_px=50.0)
    sensor = CameraSensor(config, np.random.default_rng(5))
    edge_alpha = -math.degrees(math.atan((1280.0 - 0.01 - 640.0) / 800.0))
    state = make_state([point_at(config, edge_alpha, 300.0)])
    reported = [m.values["u_px"] for _ in range(1000) for m in sensor.scan(state, 0).measurements]
    assert 350 < len(reported) < 650
    assert max(reported) <= 1280.0


def test_detection_opportunities_count_only_visible_targets():
    config = make_config()
    state = make_state(
        [point_at(config, 0.0, 300.0), point_at(config, 60.0, 300.0), point_at(config, 0.0, 2000.0)]
    )
    assert CameraSensor(config, np.random.default_rng(0)).detection_opportunities(state) == 1


def test_scan_order_does_not_reveal_which_detections_are_false():
    config = make_config(false_alarm_rate_per_scan=2.0)
    sensor = CameraSensor(config, np.random.default_rng(6))
    state = make_state([point_at(config, 0.0, 300.0)])
    first_is_real = [
        r.truth_target_ids[0] != FALSE_ALARM_TARGET_ID
        for r in (sensor.scan(state, 0) for _ in range(3000))
        if len(r.truth_target_ids) >= 2
    ]
    # Unshuffled, the real detection would always come first.
    assert 0.25 < np.mean(first_is_real) < 0.6


# --- Configuration ------------------------------------------------------------------


@pytest.mark.parametrize(
    "overrides",
    [
        {"focal_length_px": 0.0},
        {"image_width_px": 0.0},
        {"principal_point_px": 1300.0},
        {"principal_point_px": -1.0},
        {"principal_point_px": float("nan")},
        {"boresight_deg": float("inf")},
        {"column_noise_px": 0.0},
        {"detection_probability": 1.1},
        {"false_alarm_rate_per_scan": -1.0},
        {"max_range_m": 0.0},
        {"update_rate_hz": 0.0},
    ],
)
def test_an_impossible_camera_is_refused(overrides):
    with pytest.raises(ValueError):
        make_config(**overrides)


def test_frame_rate_must_divide_the_simulation_rate():
    sensor = CameraSensor(make_config(update_rate_hz=3.0), np.random.default_rng(0))
    with pytest.raises(ValueError, match="whole number"):
        sensor.scan_step_interval(0.1)
    assert (
        CameraSensor(make_config(update_rate_hz=5.0), np.random.default_rng(0)).scan_step_interval(
            0.1
        )
        == 2
    )


def test_the_run_summary_entry_is_what_the_tracker_needs():
    entry = make_config(boresight_deg=90.0).as_run_summary_entry()
    assert entry == {
        "position_m": [100.0, -50.0],
        "boresight_rad": pytest.approx(math.pi / 2),
        "focal_length_px": 800.0,
        "principal_point_px": 640.0,
        "image_width_px": 1280.0,
    }
