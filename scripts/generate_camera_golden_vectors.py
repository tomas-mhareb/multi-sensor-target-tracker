#!/usr/bin/env python3
"""Generate golden vectors pinning the C++ camera model and fused filter (V0.9).

ADR-008's contract, extended to the first nonlinear measurement. Two files:

  tests/data/golden/camera_model.csv   point by point: for a camera and a state, the
                                       bearing and its Jacobian, the image column and
                                       its Jacobian -- or which refusal applies
  tests/data/golden/fusion.csv         a sequence: one target, a radar that starts the
                                       track and updates it, and a camera whose column
                                       updates are interleaved between radar scans
  tests/data/golden/fusion_config.csv  the sequence's sensor and filter parameters

The point-by-point file says *which function* disagrees when one does. The sequence
says whether the whole extended update agrees after seventy-odd mixed updates, where a
wrong Jacobian or a misplaced transpose compounds into a visible difference.

The point cases cover cameras facing each quadrant, including due West where the
bearing wraps, states near both edges of the image, and every refusal: behind the
camera, beside the image, and on top of the camera. A C++ port that refused a state
the reference models, or modelled one it refuses, fails on that row.

Regenerate with:
    python scripts/generate_camera_golden_vectors.py

Regenerating is a deliberate act; see generate_kalman_golden_vectors.py.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path

import numpy as np

from mstt.sim.motion import STATE_DIM, constant_velocity_transition
from mstt.tracking.bearing_model import bearing_jacobian, predicted_bearing_rad
from mstt.tracking.camera_model import (
    PinholeCamera,
    column_jacobian,
    predicted_column_px,
    update_with_column,
)
from mstt.tracking.kalman import KalmanFilter, initial_covariance
from mstt.tracking.radar_model import POSITION_MEASUREMENT_MATRIX

REPO_ROOT = Path(__file__).resolve().parents[1]
GOLDEN_DIR = REPO_ROOT / "tests" / "data" / "golden"
MODEL_PATH = GOLDEN_DIR / "camera_model.csv"
FUSION_PATH = GOLDEN_DIR / "fusion.csv"
FUSION_CONFIG_PATH = GOLDEN_DIR / "fusion_config.csv"

FULL_PRECISION = "{:.17g}"
"""17 significant digits round-trips an IEEE-754 double exactly."""

# --- Point cases --------------------------------------------------------------------

FOCAL_PX = 800.0
CENTRE_PX = 640.0
WIDTH_PX = 1280.0
HALF_FIELD_OF_VIEW_RAD = math.atan2(CENTRE_PX, FOCAL_PX)

CAMERAS = {
    "east": PinholeCamera((100.0, -50.0), 0.0, FOCAL_PX, CENTRE_PX, WIDTH_PX),
    "north_east": PinholeCamera((-600.0, -150.0), 1.0, FOCAL_PX, CENTRE_PX, WIDTH_PX),
    "west": PinholeCamera((250.0, 40.0), math.pi, FOCAL_PX, CENTRE_PX, WIDTH_PX),
    "south_offcentre": PinholeCamera((0.0, 0.0), -math.pi / 2, 1200.0, 500.0, 1920.0),
}

MODEL_COLUMNS = [
    "case",
    "camera",
    "sensor_x_m",
    "sensor_y_m",
    "boresight_rad",
    "focal_length_px",
    "principal_point_px",
    "image_width_px",
    "x_m",
    "y_m",
    "vx_mps",
    "vy_mps",
    "outcome",
    "bearing_rad",
    "bearing_h0",
    "bearing_h1",
    "column_px",
    "column_h0",
    "column_h1",
]
"""Velocity columns of both Jacobians are zero and are checked as such, not stored."""

OUTCOME_OK = "ok"
OUTCOME_BEHIND = "behind"
OUTCOME_OUTSIDE = "outside"
OUTCOME_ON_SENSOR = "on_sensor"


def _point_cases() -> list[tuple[str, str, np.ndarray]]:
    """``(case, camera name, state)`` for every point row."""
    cases: list[tuple[str, str, np.ndarray]] = []
    rng = np.random.default_rng(20261214)
    for name, camera in CAMERAS.items():
        half_fov = math.atan2(
            max(camera.principal_point_px, camera.image_width_px - camera.principal_point_px),
            camera.focal_length_px,
        )
        offsets_deg = [0.0, 1.0, -1.0, 12.5, -27.0]
        offsets = [math.radians(d) for d in offsets_deg]
        # Just inside and just outside both edges, and well beyond.
        left_edge = math.atan2(camera.principal_point_px, camera.focal_length_px)
        right_edge = -math.atan2(
            camera.image_width_px - camera.principal_point_px, camera.focal_length_px
        )
        offsets += [left_edge - 1e-6, left_edge + 1e-6, right_edge + 1e-6, right_edge - 1e-6]
        offsets += [math.radians(85.0), math.radians(120.0), math.pi, math.radians(-95.0)]
        offsets += list(rng.uniform(-half_fov, half_fov, 4))
        for index, offset in enumerate(offsets):
            bearing = camera.boresight_rad + offset
            range_m = float(rng.uniform(50.0, 900.0))
            state = np.array(
                [
                    camera.position_m[0] + range_m * math.cos(bearing),
                    camera.position_m[1] + range_m * math.sin(bearing),
                    float(rng.uniform(-20.0, 20.0)),
                    float(rng.uniform(-20.0, 20.0)),
                ]
            )
            cases.append((f"{name}_{index:02d}", name, state))
        on_top = np.array([camera.position_m[0], camera.position_m[1] + 1e-9, 1.0, 1.0])
        cases.append((f"{name}_on_sensor", name, on_top))
    return cases


def _outcome(state: np.ndarray, camera: PinholeCamera) -> str:
    try:
        predicted_column_px(state, camera)
    except ValueError as error:
        message = str(error)
        if "behind the camera" in message:
            return OUTCOME_BEHIND
        if "field of view" in message:
            return OUTCOME_OUTSIDE
        if "undefined" in message:
            return OUTCOME_ON_SENSOR
        raise
    return OUTCOME_OK


def write_point_cases() -> int:
    with MODEL_PATH.open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(MODEL_COLUMNS)
        cases = _point_cases()
        for case, name, state in cases:
            camera = CAMERAS[name]
            outcome = _outcome(state, camera)
            row = [
                case,
                name,
                *(FULL_PRECISION.format(v) for v in camera.position_m),
                FULL_PRECISION.format(camera.boresight_rad),
                FULL_PRECISION.format(camera.focal_length_px),
                FULL_PRECISION.format(camera.principal_point_px),
                FULL_PRECISION.format(camera.image_width_px),
                *(FULL_PRECISION.format(v) for v in state),
                outcome,
            ]
            if outcome == OUTCOME_ON_SENSOR:
                row += [""] * 6  # no bearing, so neither bearing nor column fields
            else:
                bearing = predicted_bearing_rad(state, camera.position)
                bearing_row = bearing_jacobian(state, camera.position)[0]
                row += [FULL_PRECISION.format(v) for v in (bearing, *bearing_row[:2])]
            if outcome == OUTCOME_OK:
                column = predicted_column_px(state, camera)
                column_row = column_jacobian(state, camera)[0]
                row += [FULL_PRECISION.format(v) for v in (column, *column_row[:2])]
            elif outcome != OUTCOME_ON_SENSOR:
                row += [""] * 3
            writer.writerow(row)
    return len(cases)


# --- The fused sequence -------------------------------------------------------------

# Scenario G's target and radar, with a camera to the south-west looking at it.
INITIAL_TRUTH = np.array([-400.0, 200.0, 8.0, 4.0])
RADAR_POSITION_M = (0.0, 0.0)
RANGE_NOISE_M = 2.0
BEARING_NOISE_DEG = 1.0
FUSION_CAMERA = PinholeCamera((-600.0, -150.0), 1.0, FOCAL_PX, CENTRE_PX, WIDTH_PX)
COLUMN_NOISE_PX = 1.5
SCAN_DT_S = 0.1
CAMERA_OFFSET_S = 0.05
"""Camera frames fall between radar scans, so every update follows a fresh predict."""
OPPORTUNITIES = 80
DETECTION_PROBABILITY = 0.85
PROCESS_NOISE_INTENSITY_MPS3 = 0.5
INITIAL_VELOCITY_SIGMA_MPS = 20.0
SEED = 20261215

COVARIANCE_INDICES = [(i, j) for i in range(STATE_DIM) for j in range(i, STATE_DIM)]
FUSION_COLUMNS = (
    ["kind", "t_s", "dt_s", "range_m", "bearing_rad", "column_px", "x_m", "y_m"]
    + ["vx_mps", "vy_mps"]
    + [f"p{i}{j}" for i, j in COVARIANCE_INDICES]
    + ["nis"]
)


def build_fused_sequence() -> list[tuple[str, float, tuple[float, ...]]]:
    """``(sensor, t_s, values)`` in time order; radar values are (range, bearing)."""
    rng = np.random.default_rng(SEED)
    bearing_noise_rad = math.radians(BEARING_NOISE_DEG)
    sequence: list[tuple[str, float, tuple[float, ...]]] = []
    for step in range(OPPORTUNITIES):
        t_s = step * SCAN_DT_S
        truth = np.linalg.matrix_power(constant_velocity_transition(SCAN_DT_S), step) @ (
            INITIAL_TRUTH
        )
        if rng.random() < DETECTION_PROBABILITY:
            dx = truth[0] - RADAR_POSITION_M[0]
            dy = truth[1] - RADAR_POSITION_M[1]
            sequence.append(
                (
                    "radar",
                    t_s,
                    (
                        math.hypot(dx, dy) + rng.normal(0.0, RANGE_NOISE_M),
                        math.atan2(dy, dx) + rng.normal(0.0, bearing_noise_rad),
                    ),
                )
            )
        camera_t_s = t_s + CAMERA_OFFSET_S
        camera_truth = constant_velocity_transition(CAMERA_OFFSET_S) @ truth
        if rng.random() < DETECTION_PROBABILITY:
            column = predicted_column_px(camera_truth, FUSION_CAMERA)
            sequence.append(("camera", camera_t_s, (column + rng.normal(0.0, COLUMN_NOISE_PX),)))
    while sequence and sequence[0][0] != "radar":
        sequence.pop(0)  # only a radar can start a track
    return sequence


def write_fusion_config() -> None:
    rows = [
        ("radar_x_m", RADAR_POSITION_M[0]),
        ("radar_y_m", RADAR_POSITION_M[1]),
        ("range_noise_m", RANGE_NOISE_M),
        ("bearing_noise_deg", BEARING_NOISE_DEG),
        ("camera_x_m", FUSION_CAMERA.position_m[0]),
        ("camera_y_m", FUSION_CAMERA.position_m[1]),
        ("boresight_rad", FUSION_CAMERA.boresight_rad),
        ("focal_length_px", FUSION_CAMERA.focal_length_px),
        ("principal_point_px", FUSION_CAMERA.principal_point_px),
        ("image_width_px", FUSION_CAMERA.image_width_px),
        ("column_noise_px", COLUMN_NOISE_PX),
        ("process_noise_intensity_mps3", PROCESS_NOISE_INTENSITY_MPS3),
        ("initial_velocity_sigma_mps", INITIAL_VELOCITY_SIGMA_MPS),
    ]
    with FUSION_CONFIG_PATH.open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(("key", "value"))
        for key, value in rows:
            writer.writerow([key, FULL_PRECISION.format(float(value))])


def write_fused_sequence() -> tuple[int, int]:
    from mstt.sensors.measurement import Measurement
    from mstt.tracking.radar_model import convert_radar_measurement

    polar_covariance = np.diag([RANGE_NOISE_M**2, math.radians(BEARING_NOISE_DEG) ** 2])
    sequence = build_fused_sequence()
    counts = {"radar": 0, "camera": 0}
    with FUSION_PATH.open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(FUSION_COLUMNS)
        kalman: KalmanFilter | None = None
        previous_t_s = 0.0
        for index, (sensor, t_s, values) in enumerate(sequence):
            counts[sensor] += 1
            range_m = bearing_rad = column_px = ""
            if sensor == "radar":
                range_m, bearing_rad = (FULL_PRECISION.format(v) for v in values)
                measurement = Measurement(
                    meas_id=index,
                    t_s=t_s,
                    sensor_id="radar_0",
                    sensor_type="radar",
                    frame="polar",
                    values={"range_m": values[0], "bearing_rad": values[1]},
                    covariance=polar_covariance,
                )
                position, position_covariance = convert_radar_measurement(
                    measurement, RADAR_POSITION_M
                )
            else:
                column_px = FULL_PRECISION.format(values[0])

            if kalman is None:
                state = np.array([position[0], position[1], 0.0, 0.0])
                kalman = KalmanFilter(
                    state,
                    initial_covariance(position_covariance, INITIAL_VELOCITY_SIGMA_MPS),
                    PROCESS_NOISE_INTENSITY_MPS3,
                )
                kind, dt_s, nis = "init", 0.0, 0.0
            else:
                dt_s = t_s - previous_t_s
                kalman.predict(dt_s)
                if sensor == "radar":
                    report = kalman.update(
                        position, POSITION_MEASUREMENT_MATRIX, position_covariance
                    )
                else:
                    report = update_with_column(
                        kalman, values[0], COLUMN_NOISE_PX**2, FUSION_CAMERA
                    )
                kind, nis = sensor, report.nis

            previous_t_s = t_s
            covariance = kalman.covariance
            writer.writerow(
                [kind, FULL_PRECISION.format(t_s), FULL_PRECISION.format(dt_s)]
                + [range_m, bearing_rad, column_px]
                + [FULL_PRECISION.format(v) for v in kalman.state]
                + [FULL_PRECISION.format(covariance[i, j]) for i, j in COVARIANCE_INDICES]
                + [FULL_PRECISION.format(nis)]
            )
    return counts["radar"], counts["camera"]


def main() -> int:
    GOLDEN_DIR.mkdir(parents=True, exist_ok=True)
    points = write_point_cases()
    write_fusion_config()
    radar, camera = write_fused_sequence()
    print(f"wrote {points} camera model cases to {MODEL_PATH.relative_to(REPO_ROOT)}")
    print(
        f"wrote {radar + camera} fused steps ({radar} radar, {camera} camera) "
        f"to {FUSION_PATH.relative_to(REPO_ROOT)}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
