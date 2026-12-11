#!/usr/bin/env python3
"""Generate golden vectors pinning the C++ Kalman filter to the Python reference.

ADR-008 requires the cross-language contract to be verified in both directions. This
script writes the reference filter's output on a fixed measurement sequence; the C++
unit tests assert the engine reproduces it, and `test_kalman_golden_vectors.py`
asserts the Python reference still does.

Why a filter needs golden vectors more than a geometry function does. A Kalman filter
has no closed-form answer to check against: its output depends on the whole history of
measurements, each of the four matrix products, and the exact form of the covariance
update. A transposed index, a dropped `Q`, or the short-form covariance update in place
of the Joseph form all produce output that is smooth, plausible, and wrong. Agreeing to
1e-12 with an independently written implementation over seventy sequential updates is a
much stronger statement than any single hand-checked value.

The sequence is generated here rather than read from `data/runs/`, deliberately. Run
directories are build products and are git-ignored, so a test that depended on one
would fail on a fresh clone. These vectors are committed and self-contained.

Two files are written:

  tests/data/golden/kalman_config.csv  the filter and sensor parameters, as data
  tests/data/golden/kalman.csv         the measurement sequence and the expected output

The configuration is a file rather than a pair of constants duplicated in the Python
and C++ test sources, because two copies of a number are two numbers.

Regenerate with:
    python scripts/generate_kalman_golden_vectors.py

Regenerating is a deliberate act. If a change to the reference filter makes these files
differ, the C++ tests will fail, and that failure is the point.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path

import numpy as np

from mstt.sensors.geometry import cartesian_to_polar
from mstt.sim.motion import STATE_DIM, constant_velocity_transition
from mstt.tracking.kalman import KalmanFilter, initial_covariance
from mstt.tracking.radar_model import POSITION_MEASUREMENT_MATRIX

REPO_ROOT = Path(__file__).resolve().parents[1]
GOLDEN_DIR = REPO_ROOT / "tests" / "data" / "golden"
STEPS_PATH = GOLDEN_DIR / "kalman.csv"
CONFIG_PATH = GOLDEN_DIR / "kalman_config.csv"

FULL_PRECISION = "{:.17g}"
"""17 significant digits round-trips an IEEE-754 double exactly."""

# Scenario G's target and radar. Matched deliberately, so the vectors exercise the
# geometry the project actually evaluates rather than an arbitrary test case.
INITIAL_TRUTH = np.array([-400.0, 200.0, 8.0, 4.0])
SENSOR_POSITION_M = (0.0, 0.0)
RANGE_NOISE_M = 2.0
BEARING_NOISE_DEG = 1.0
SIMULATION_DT_S = 0.1
OPPORTUNITIES = 80
DETECTION_PROBABILITY = 0.9
"""Lower than scenario G's 0.95, to force more gaps.

Gaps are the point of this sequence: they make the prediction interval vary between
0.1 s and several tenths of a second, which is what exercises the time dependence of F
and Q. A sequence with a perfectly regular cadence would pass even if both were wrong
about dt in the same way.
"""

PROCESS_NOISE_INTENSITY_MPS3 = 0.5
INITIAL_VELOCITY_SIGMA_MPS = 20.0

SEED = 20260915

# Unique entries of the symmetric 4x4 covariance, in row-major upper-triangular order.
COVARIANCE_INDICES = [(i, j) for i in range(STATE_DIM) for j in range(i, STATE_DIM)]
COVARIANCE_COLUMNS = [f"p{i}{j}" for i, j in COVARIANCE_INDICES]

STEP_COLUMNS = (
    ["kind", "t_s", "dt_s", "range_m", "bearing_rad", "x_m", "y_m", "vx_mps", "vy_mps"]
    + COVARIANCE_COLUMNS
    + ["nis"]
)


def build_measurement_sequence() -> list[tuple[float, float, float]]:
    """Simulate truth and a noisy radar, returning ``(t_s, range_m, bearing_rad)``.

    Written here rather than driven through :mod:`mstt.sim` on purpose. The golden
    vectors must pin the *filter*, so their input is held fixed by this script and does
    not move if the simulator's internal ordering of random draws ever changes. The
    radar's statistical behaviour is verified separately, in ``test_radar.py``.
    """
    rng = np.random.default_rng(SEED)
    bearing_noise_rad = math.radians(BEARING_NOISE_DEG)
    transition = constant_velocity_transition(SIMULATION_DT_S)

    truth = INITIAL_TRUTH.copy()
    sequence: list[tuple[float, float, float]] = []

    for step in range(OPPORTUNITIES):
        t_s = step * SIMULATION_DT_S
        if step > 0:
            truth = transition @ truth

        if rng.random() >= DETECTION_PROBABILITY:
            continue

        true_range_m, true_bearing_rad = cartesian_to_polar(
            truth[0] - SENSOR_POSITION_M[0],
            truth[1] - SENSOR_POSITION_M[1],
        )
        sequence.append(
            (
                t_s,
                float(true_range_m) + rng.normal(0.0, RANGE_NOISE_M),
                float(true_bearing_rad) + rng.normal(0.0, bearing_noise_rad),
            )
        )

    return sequence


def write_config() -> None:
    rows = [
        ("sensor_x_m", SENSOR_POSITION_M[0]),
        ("sensor_y_m", SENSOR_POSITION_M[1]),
        ("range_noise_m", RANGE_NOISE_M),
        ("bearing_noise_deg", BEARING_NOISE_DEG),
        ("process_noise_intensity_mps3", PROCESS_NOISE_INTENSITY_MPS3),
        ("initial_velocity_sigma_mps", INITIAL_VELOCITY_SIGMA_MPS),
    ]
    with CONFIG_PATH.open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(("key", "value"))
        for key, value in rows:
            writer.writerow([key, FULL_PRECISION.format(float(value))])


def main() -> int:
    GOLDEN_DIR.mkdir(parents=True, exist_ok=True)
    write_config()

    # Local imports of the conversion keep the dependency explicit in the one place
    # the script actually converts a measurement.
    from mstt.sensors.measurement import Measurement
    from mstt.tracking.radar_model import convert_radar_measurement

    polar_covariance = np.diag([RANGE_NOISE_M**2, math.radians(BEARING_NOISE_DEG) ** 2])
    sequence = build_measurement_sequence()
    if not sequence:
        raise RuntimeError("the generated measurement sequence is empty")

    with STEPS_PATH.open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(STEP_COLUMNS)

        kalman: KalmanFilter | None = None
        previous_t_s = 0.0

        for index, (t_s, range_m, bearing_rad) in enumerate(sequence):
            measurement = Measurement(
                meas_id=index,
                t_s=t_s,
                sensor_id="radar_0",
                sensor_type="radar",
                frame="polar",
                values={"range_m": range_m, "bearing_rad": bearing_rad},
                covariance=polar_covariance,
            )
            position, position_covariance = convert_radar_measurement(
                measurement, SENSOR_POSITION_M
            )

            if kalman is None:
                # Track initiation: position from the measurement, velocity unknown.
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
                report = kalman.update(position, POSITION_MEASUREMENT_MATRIX, position_covariance)
                kind, nis = "update", report.nis

            previous_t_s = t_s
            covariance = kalman.covariance
            writer.writerow(
                [kind]
                + [
                    FULL_PRECISION.format(v)
                    for v in (t_s, dt_s, range_m, bearing_rad, *kalman.state)
                ]
                + [FULL_PRECISION.format(covariance[i, j]) for i, j in COVARIANCE_INDICES]
                + [FULL_PRECISION.format(nis)]
            )

    print(f"wrote {len(sequence)} golden filter steps to {STEPS_PATH.relative_to(REPO_ROOT)}")
    print(f"wrote the filter configuration to {CONFIG_PATH.relative_to(REPO_ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
