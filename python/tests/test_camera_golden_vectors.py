"""Verify the committed camera golden vectors still match the Python reference (V0.9).

The Python half of ADR-008 for the first nonlinear measurement: the C++ tests assert
the engine reproduces these files, and this asserts the reference still does. The
files are replayed -- inputs from their columns, outputs compared -- not regenerated,
so the generator's random draws are not part of what is verified.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path

import numpy as np
import pytest

from mstt.sensors.measurement import Measurement
from mstt.sim.motion import STATE_DIM
from mstt.tracking.bearing_model import bearing_jacobian, predicted_bearing_rad
from mstt.tracking.camera_model import (
    PinholeCamera,
    column_jacobian,
    predicted_column_px,
    update_with_column,
)
from mstt.tracking.kalman import KalmanFilter, initial_covariance
from mstt.tracking.radar_model import POSITION_MEASUREMENT_MATRIX, convert_radar_measurement

GOLDEN_DIR = Path(__file__).resolve().parents[2] / "tests" / "data" / "golden"
MODEL_PATH = GOLDEN_DIR / "camera_model.csv"
FUSION_PATH = GOLDEN_DIR / "fusion.csv"
FUSION_CONFIG_PATH = GOLDEN_DIR / "fusion_config.csv"

TOLERANCE = 1e-12
"""Equal to kCrossLanguageTolerance on the C++ side, as for every golden file."""

COVARIANCE_INDICES = [(i, j) for i in range(STATE_DIM) for j in range(i, STATE_DIM)]


def _rows(path: Path) -> list[dict[str, str]]:
    """Read a golden file, refusing a row of the wrong width.

    csv.DictReader fills a short row with None and carries on; the C++ reader rejects
    it. The first camera file had exactly that defect and only the C++ side noticed,
    so the Python side now applies the same rule.
    """
    assert path.is_file(), f"golden file missing at {path}"
    with path.open() as handle:
        rows = list(csv.DictReader(handle, restkey="_extra", restval=None))
    for row in rows:
        assert "_extra" not in row and None not in row.values(), f"ragged row in {path}: {row}"
    return rows


def _camera(row: dict[str, str]) -> PinholeCamera:
    return PinholeCamera(
        (float(row["sensor_x_m"]), float(row["sensor_y_m"])),
        float(row["boresight_rad"]),
        float(row["focal_length_px"]),
        float(row["principal_point_px"]),
        float(row["image_width_px"]),
    )


def _state(row: dict[str, str]) -> np.ndarray:
    return np.array([float(row[k]) for k in ("x_m", "y_m", "vx_mps", "vy_mps")])


def _close(actual: float, expected: str) -> bool:
    return actual == pytest.approx(float(expected), rel=TOLERANCE, abs=TOLERANCE)


# --- Point cases --------------------------------------------------------------------


def test_the_point_file_covers_every_outcome_and_every_camera():
    rows = _rows(MODEL_PATH)
    outcomes = {row["outcome"] for row in rows}
    assert outcomes == {"ok", "behind", "outside", "on_sensor"}
    for camera in {row["camera"] for row in rows}:
        mine = [row["outcome"] for row in rows if row["camera"] == camera]
        assert mine.count("ok") >= 5, camera
        assert "behind" in mine, camera
        assert "outside" in mine, camera


@pytest.mark.parametrize("row", _rows(MODEL_PATH), ids=lambda row: row["case"])
def test_the_reference_reproduces_every_point_case(row):
    camera = _camera(row)
    state = _state(row)
    outcome = row["outcome"]

    if outcome == "on_sensor":
        with pytest.raises(ValueError, match="undefined"):
            predicted_bearing_rad(state, camera.position)
        return

    assert _close(predicted_bearing_rad(state, camera.position), row["bearing_rad"])
    bearing_row = bearing_jacobian(state, camera.position)[0]
    assert _close(bearing_row[0], row["bearing_h0"])
    assert _close(bearing_row[1], row["bearing_h1"])

    if outcome == "ok":
        assert _close(predicted_column_px(state, camera), row["column_px"])
        column_row = column_jacobian(state, camera)[0]
        assert _close(column_row[0], row["column_h0"])
        assert _close(column_row[1], row["column_h1"])
        assert column_row[2] == 0.0
        assert column_row[3] == 0.0
    else:
        reason = "behind the camera" if outcome == "behind" else "field of view"
        with pytest.raises(ValueError, match=reason):
            predicted_column_px(state, camera)


# --- The fused sequence -------------------------------------------------------------


def _replay() -> list[tuple[dict[str, str], np.ndarray, np.ndarray, float]]:
    with FUSION_CONFIG_PATH.open() as handle:
        config = {row["key"]: float(row["value"]) for row in csv.DictReader(handle)}
    radar_position = (config["radar_x_m"], config["radar_y_m"])
    polar_covariance = np.diag(
        [config["range_noise_m"] ** 2, math.radians(config["bearing_noise_deg"]) ** 2]
    )
    camera = PinholeCamera(
        (config["camera_x_m"], config["camera_y_m"]),
        config["boresight_rad"],
        config["focal_length_px"],
        config["principal_point_px"],
        config["image_width_px"],
    )
    column_variance = config["column_noise_px"] ** 2

    results = []
    kalman: KalmanFilter | None = None
    for row in _rows(FUSION_PATH):
        nis = 0.0
        if row["kind"] in ("init", "radar"):
            measurement = Measurement(
                meas_id=0,
                t_s=float(row["t_s"]),
                sensor_id="radar_0",
                sensor_type="radar",
                frame="polar",
                values={"range_m": float(row["range_m"]), "bearing_rad": float(row["bearing_rad"])},
                covariance=polar_covariance,
            )
            position, position_covariance = convert_radar_measurement(measurement, radar_position)
        if row["kind"] == "init":
            kalman = KalmanFilter(
                np.array([position[0], position[1], 0.0, 0.0]),
                initial_covariance(position_covariance, config["initial_velocity_sigma_mps"]),
                config["process_noise_intensity_mps3"],
            )
        else:
            assert kalman is not None
            kalman.predict(float(row["dt_s"]))
            if row["kind"] == "radar":
                report = kalman.update(position, POSITION_MEASUREMENT_MATRIX, position_covariance)
            else:
                report = update_with_column(
                    kalman, float(row["column_px"]), column_variance, camera
                )
            nis = report.nis
        results.append((row, kalman.state, kalman.covariance, nis))
    return results


def test_the_fused_sequence_interleaves_both_sensors_after_a_radar_start():
    kinds = [row["kind"] for row in _rows(FUSION_PATH)]
    assert kinds[0] == "init"
    assert kinds.count("radar") >= 50
    assert kinds.count("camera") >= 50
    # Every camera update must follow a predict, and some must follow a camera update
    # (a missed radar scan), so consecutive extended updates are exercised too.
    assert any(a == "camera" and b == "camera" for a, b in zip(kinds, kinds[1:], strict=False))


def test_the_reference_reproduces_every_fused_step():
    for row, state, covariance, nis in _replay():
        expected_state = [float(row[k]) for k in ("x_m", "y_m", "vx_mps", "vy_mps")]
        assert state == pytest.approx(expected_state, rel=TOLERANCE, abs=TOLERANCE), row["t_s"]
        for i, j in COVARIANCE_INDICES:
            assert _close(covariance[i, j], row[f"p{i}{j}"]), (row["t_s"], i, j)
        assert _close(nis, row["nis"]), row["t_s"]


def test_camera_updates_shrink_the_cross_range_variance_the_radar_leaves():
    # The physical claim of ADR-003, on the fused sequence itself: after a camera
    # update, variance across the camera's line of sight is smaller than before it.
    replay = _replay()
    with FUSION_CONFIG_PATH.open() as handle:
        config = {row["key"]: float(row["value"]) for row in csv.DictReader(handle)}
    camera_position = np.array([config["camera_x_m"], config["camera_y_m"]])
    shrunk = 0
    for (_, before_state, before_cov, _), (row, _, after_cov, _) in zip(
        replay, replay[1:], strict=False
    ):
        if row["kind"] != "camera":
            continue
        line = before_state[:2] - camera_position
        across = np.array([-line[1], line[0]]) / np.linalg.norm(line)
        # Compare after the predict that preceded the update: re-predict "before".
        kalman = KalmanFilter(before_state, before_cov, config["process_noise_intensity_mps3"])
        kalman.predict(float(row["dt_s"]))
        predicted = kalman.covariance[:2, :2]
        if across @ after_cov[:2, :2] @ across < across @ predicted @ across:
            shrunk += 1
    assert shrunk == sum(1 for row, *_ in replay if row["kind"] == "camera")
