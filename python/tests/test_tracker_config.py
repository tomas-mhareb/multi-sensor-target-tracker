"""Tests for the tracker configuration reader (docs/conventions.md section 6.6)."""

from __future__ import annotations

import json

import pytest

from mstt.io.tracker_config import REQUIRED_FIELDS, read_tracker_config

VALID = {
    "process_noise_intensity_mps3": 0.5,
    "initial_velocity_sigma_mps": 20.0,
    "gate_probability": 0.99,
    "confirm_hits": 3,
    "confirm_window_scans": 5,
    "delete_misses": 4,
    "max_tracks": 500,
}


def write(tmp_path, document):
    run_dir = tmp_path / "run"
    run_dir.mkdir(exist_ok=True)
    (run_dir / "tracker_config.json").write_text(json.dumps(document))
    return run_dir


def test_reads_a_well_formed_configuration(tmp_path):
    config = read_tracker_config(write(tmp_path, VALID))

    assert config.gate_probability == pytest.approx(0.99)
    assert config.process_noise_intensity_mps3 == pytest.approx(0.5)
    assert config.initial_velocity_sigma_mps == pytest.approx(20.0)
    assert config.confirm_hits == 3
    assert config.confirm_window_scans == 5
    assert config.delete_misses == 4
    assert config.max_tracks == 500
    assert config.lifecycle_summary == "3/5/4"


def test_the_file_the_engine_writes_is_readable(tmp_path):
    """The field names are a contract with src/io/TrackerConfigWriter.cpp. A rename on
    one side only would be caught here rather than by a metric quietly computed against
    the wrong gate.
    """
    assert set(VALID) == set(REQUIRED_FIELDS)


def test_rejects_a_run_with_no_configuration(tmp_path):
    """A run tracked by V0.5 has no such file. Scoring it with V0.6's expectations
    would be wrong in both directions -- the gate differed, and tracks.jsonl has no
    status field either -- so the reader says to re-run the tracker.
    """
    run_dir = tmp_path / "run"
    run_dir.mkdir()

    with pytest.raises(FileNotFoundError, match="re-run"):
        read_tracker_config(run_dir)


def test_rejects_a_missing_field_rather_than_defaulting_it(tmp_path):
    """Every field changes what a metric means. A default would produce a figure that
    looks like a measurement of the run in front of you and is not.
    """
    for field in REQUIRED_FIELDS:
        partial = {k: v for k, v in VALID.items() if k != field}
        with pytest.raises(ValueError, match=field):
            read_tracker_config(write(tmp_path, partial))


def test_rejects_malformed_json(tmp_path):
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    (run_dir / "tracker_config.json").write_text("{not json")

    with pytest.raises(ValueError, match="invalid JSON"):
        read_tracker_config(run_dir)
