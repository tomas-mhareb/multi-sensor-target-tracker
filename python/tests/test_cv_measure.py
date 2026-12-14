"""Detections written as camera rows: the simulator's schema, read back unchanged."""

from __future__ import annotations

import numpy as np
import pytest

from mstt.cv.detector import Detection
from mstt.cv.measure import MEASURED_SIGMA_U_PX, rows
from mstt.io.measurement_jsonl import read_measurements_jsonl, write_measurements_jsonl


def detection(u: float) -> Detection:
    return Detection(u_px=u, v_px=100.0, area_px=20, peak_contrast=40.0, clutter=1.0)


def test_rows_carry_a_column_its_variance_and_the_frame_time(tmp_path):
    frames = [[detection(100.25)], [], [detection(50.0), detection(600.5)]]
    path = tmp_path / "measurements.jsonl"
    write_measurements_jsonl(path, rows(frames, fps=30.0))

    back = list(read_measurements_jsonl(path))
    assert [m.meas_id for m in back] == [0, 1, 2]
    # t_s is stored to the microsecond (conventions.md section 4); 2/30 s is not one.
    assert [m.t_s for m in back] == pytest.approx([0.0, 2 / 30, 2 / 30], abs=5e-7)
    assert [m.values for m in back] == [{"u_px": 100.25}, {"u_px": 50.0}, {"u_px": 600.5}]
    assert {(m.sensor_id, m.sensor_type, m.frame) for m in back} == {
        ("camera_0", "camera", "image")
    }
    assert all(np.allclose(m.covariance, [[MEASURED_SIGMA_U_PX**2]]) for m in back)


def test_the_simulated_camera_writes_the_same_shape_of_row(tmp_path):
    """Field for field, the recorded rows must look like scenario I's camera rows."""
    import json
    from pathlib import Path

    from mstt.sim.generate import generate_run
    from mstt.sim.scenario import Scenario

    scenarios = Path(__file__).resolve().parents[2] / "config" / "scenarios"
    generate_run(Scenario.from_yaml(scenarios / "I_radar_camera.yaml"), tmp_path / "sim")
    simulated = next(
        json.loads(line)
        for line in (tmp_path / "sim" / "measurements.jsonl").read_text().splitlines()
        if '"camera"' in line
    )
    write_measurements_jsonl(tmp_path / "rec.jsonl", rows([[detection(10.0)]], fps=30.0))
    recorded = json.loads((tmp_path / "rec.jsonl").read_text())
    assert list(recorded) == list(simulated)
    assert list(recorded["values"]) == list(simulated["values"])
    assert (recorded["sensor_type"], recorded["frame"]) == (
        simulated["sensor_type"],
        simulated["frame"],
    )


@pytest.mark.parametrize("fps, sigma", [(0.0, 0.28), (30.0, 0.0)])
def test_an_unusable_rate_or_noise_is_refused(fps, sigma):
    with pytest.raises(ValueError):
        list(rows([[detection(1.0)]], fps=fps, sigma_u_px=sigma))
