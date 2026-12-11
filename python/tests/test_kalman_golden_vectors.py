"""Verify the committed Kalman golden vectors still match the Python reference.

One half of the ADR-008 contract. The C++ tests assert the engine reproduces these
vectors; this asserts the reference still does. Both halves together give
``golden == Python`` and ``C++ == golden``, and therefore ``C++ == Python``.

Checking only the C++ half leaves a hole: change the reference filter without
regenerating, and the C++ test still passes because C++ still matches the old file,
while Python now disagrees with both.

The file is replayed rather than regenerated. Its measurement columns are the input
and its state columns are the expected output, so this test needs none of the
generator's random draws -- which also means a change to how the generator simulates
its input sequence cannot quietly change what is being verified.
"""

from __future__ import annotations

import csv
import math
from pathlib import Path

import numpy as np
import pytest

from mstt.sensors.measurement import Measurement
from mstt.sim.motion import STATE_DIM
from mstt.tracking.kalman import KalmanFilter, initial_covariance
from mstt.tracking.radar_model import POSITION_MEASUREMENT_MATRIX, convert_radar_measurement

REPO_ROOT = Path(__file__).resolve().parents[2]
GOLDEN_DIR = REPO_ROOT / "tests" / "data" / "golden"
STEPS_PATH = GOLDEN_DIR / "kalman.csv"
CONFIG_PATH = GOLDEN_DIR / "kalman_config.csv"

TOLERANCE = 1e-12
"""Matches kCrossLanguageTolerance in tests/unit/test_kalman_filter.cpp.

The two must stay equal. A tighter tolerance here would reject differences the C++
side accepts; a looser one would let a real divergence through on one side only. The
value is roughly ten orders of magnitude above a unit-in-the-last-place difference
between C library implementations, and ten orders below any error of substance.
"""

COVARIANCE_INDICES = [(i, j) for i in range(STATE_DIM) for j in range(i, STATE_DIM)]


def load_config() -> dict[str, float]:
    assert CONFIG_PATH.is_file(), f"golden filter configuration missing at {CONFIG_PATH}"
    with CONFIG_PATH.open() as handle:
        return {row["key"]: float(row["value"]) for row in csv.DictReader(handle)}


def load_steps() -> list[dict[str, str]]:
    assert STEPS_PATH.is_file(), f"golden filter vectors missing at {STEPS_PATH}"
    with STEPS_PATH.open() as handle:
        return list(csv.DictReader(handle))


def expected_covariance(row: dict[str, str]) -> np.ndarray:
    """Rebuild the full symmetric matrix from its upper triangle."""
    covariance = np.zeros((STATE_DIM, STATE_DIM))
    for i, j in COVARIANCE_INDICES:
        covariance[i, j] = covariance[j, i] = float(row[f"p{i}{j}"])
    return covariance


def replay() -> list[tuple[dict[str, str], np.ndarray, np.ndarray, float]]:
    """Run the reference filter over the file's measurements.

    Returns one entry per row: the row, the resulting state, covariance, and NIS.
    """
    config = load_config()
    sensor_position_m = (config["sensor_x_m"], config["sensor_y_m"])
    polar_covariance = np.diag(
        [
            config["range_noise_m"] ** 2,
            math.radians(config["bearing_noise_deg"]) ** 2,
        ]
    )

    results = []
    kalman: KalmanFilter | None = None

    for index, row in enumerate(load_steps()):
        measurement = Measurement(
            meas_id=index,
            t_s=float(row["t_s"]),
            sensor_id="radar_0",
            sensor_type="radar",
            frame="polar",
            values={
                "range_m": float(row["range_m"]),
                "bearing_rad": float(row["bearing_rad"]),
            },
            covariance=polar_covariance,
        )
        position, position_covariance = convert_radar_measurement(measurement, sensor_position_m)

        if row["kind"] == "init":
            assert kalman is None, "the file must contain exactly one init row, first"
            kalman = KalmanFilter(
                np.array([position[0], position[1], 0.0, 0.0]),
                initial_covariance(position_covariance, config["initial_velocity_sigma_mps"]),
                config["process_noise_intensity_mps3"],
            )
            nis = 0.0
        else:
            assert kalman is not None, "an update row appeared before the init row"
            kalman.predict(float(row["dt_s"]))
            nis = kalman.update(position, POSITION_MEASUREMENT_MATRIX, position_covariance).nis

        results.append((row, kalman.state, kalman.covariance, nis))

    return results


def test_the_golden_files_are_present_and_substantial():
    """A truncated file would make every check below vacuously pass."""
    steps = load_steps()
    config = load_config()

    assert len(steps) > 50
    assert steps[0]["kind"] == "init"
    assert sum(1 for row in steps if row["kind"] == "init") == 1
    assert config.keys() >= {
        "sensor_x_m",
        "sensor_y_m",
        "range_noise_m",
        "bearing_noise_deg",
        "process_noise_intensity_mps3",
        "initial_velocity_sigma_mps",
    }


def test_the_reference_filter_still_reproduces_every_state():
    checked = 0
    for row, state, _, _ in replay():
        expected = np.array(
            [float(row["x_m"]), float(row["y_m"]), float(row["vx_mps"]), float(row["vy_mps"])]
        )
        assert state == pytest.approx(expected, rel=TOLERANCE, abs=TOLERANCE), (
            f"state at t = {row['t_s']}"
        )
        checked += 1

    assert checked > 50


def test_the_reference_filter_still_reproduces_every_covariance():
    checked = 0
    for row, _, covariance, _ in replay():
        assert covariance == pytest.approx(
            expected_covariance(row), rel=TOLERANCE, abs=TOLERANCE
        ), f"covariance at t = {row['t_s']}"
        checked += 1

    assert checked > 50


def test_the_reference_filter_still_reproduces_every_nis():
    checked = 0
    for row, _, _, nis in replay():
        if row["kind"] == "init":
            continue
        assert nis == pytest.approx(float(row["nis"]), rel=TOLERANCE, abs=TOLERANCE), (
            f"NIS at t = {row['t_s']}"
        )
        checked += 1

    assert checked > 50


def test_the_sequence_contains_gaps_so_the_dt_dependence_is_exercised():
    """The property that makes this sequence worth more than a regular cadence.

    F and Q both depend on dt. A sequence of identical intervals would pass even if
    both were wrong about dt in the same way.
    """
    intervals = {float(row["dt_s"]) for row in load_steps() if row["kind"] == "update"}

    assert len(intervals) > 1, "every interval is identical; dt is not being exercised"
    assert max(intervals) > 1.5 * min(intervals)


def test_the_filter_converges_over_the_sequence():
    """The vectors are only meaningful if they record a filter that works.

    A file full of divergent numbers would be reproduced faithfully by a C++
    implementation that was equally wrong.
    """
    results = replay()
    first_covariance = results[0][2]
    final_state, final_covariance = results[-1][1], results[-1][2]

    assert np.trace(final_covariance) < 0.05 * np.trace(first_covariance)
    # Truth is (8.0, 4.0) m/s. The filter is told nothing about velocity at
    # initiation; a velocity sigma of 20 m/s says it could be anything.
    assert final_state[2] == pytest.approx(8.0, abs=1.0)
    assert final_state[3] == pytest.approx(4.0, abs=1.0)


def test_every_recorded_covariance_is_a_valid_covariance():
    for row, _, covariance, _ in replay():
        assert covariance == pytest.approx(covariance.T, abs=0.0), f"asymmetric at {row['t_s']}"
        assert np.all(np.linalg.eigvalsh(covariance) > 0.0), f"not PSD at t = {row['t_s']}"


def test_recorded_nis_values_are_consistent_with_the_chi_squared_expectation():
    """A sanity check on the vectors themselves, not on the filter's tuning.

    The sequence is only seventy samples long, so this is deliberately loose -- it
    would catch a file generated by a grossly mistuned filter, and nothing finer.
    SYS-006 is verified over a full scenario run instead.
    """
    samples = [float(row["nis"]) for row in load_steps() if row["kind"] == "update"]

    assert 0.5 < float(np.mean(samples)) < 6.0, f"mean NIS {np.mean(samples):.3f}"
