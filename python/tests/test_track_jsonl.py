"""Tests for the track stream reader (docs/conventions.md section 6.4)."""

from __future__ import annotations

import json

import numpy as np
import pytest

from mstt.io.track_jsonl import NO_MEAS_ID, read_tracks_jsonl

VALID = {
    "kind": "update",
    "status": "confirmed",
    "t_s": 1.2,
    "track_id": 1,
    "meas_id": 42,
    "sensor_id": "radar_0",
    "state": {"x_m": -392.4, "y_m": 204.8, "vx_mps": 7.93, "vy_mps": 4.09},
    "covariance": [
        [2.1, 0.3, 0.9, 0.1],
        [0.3, 1.8, 0.1, 0.8],
        [0.9, 0.1, 1.2, 0.0],
        [0.1, 0.8, 0.0, 1.1],
    ],
    "nis": 1.874,
}


def write(tmp_path, *records, name="tracks.jsonl"):
    path = tmp_path / name
    path.write_text("".join(json.dumps(r) + "\n" for r in records))
    return path


def test_reads_a_well_formed_record(tmp_path):
    (estimate,) = read_tracks_jsonl(write(tmp_path, VALID))

    assert estimate.kind == "update"
    assert estimate.is_update
    assert estimate.status == "confirmed"
    assert estimate.is_confirmed
    assert not estimate.is_delete
    assert estimate.track_id == 1
    assert estimate.meas_id == 42
    assert estimate.state == pytest.approx([-392.4, 204.8, 7.93, 4.09])
    assert estimate.position_m == pytest.approx([-392.4, 204.8])
    assert estimate.velocity_mps == pytest.approx([7.93, 4.09])
    assert estimate.covariance.shape == (4, 4)
    assert estimate.nis == pytest.approx(1.874)


def test_state_is_read_by_name_not_by_position(tmp_path):
    """A JSON object's key order is not a contract, and reading it as one is how a
    position/velocity swap gets in. The fields are written in schema order, so a
    reader that iterated the dict would pass this file and fail a reordered one.
    """
    reordered = dict(VALID)
    reordered["state"] = {"vy_mps": 4.09, "x_m": -392.4, "vx_mps": 7.93, "y_m": 204.8}

    (estimate,) = read_tracks_jsonl(write(tmp_path, reordered))

    assert estimate.state == pytest.approx([-392.4, 204.8, 7.93, 4.09])


def test_an_init_record_is_not_an_update(tmp_path):
    """Init rows must be distinguishable: their NIS is not a chi-squared sample."""
    init = dict(VALID, kind="init", nis=0.0)

    (estimate,) = read_tracks_jsonl(write(tmp_path, init))

    assert not estimate.is_update


def test_streams_every_record(tmp_path):
    path = write(tmp_path, dict(VALID, kind="init"), VALID, dict(VALID, t_s=1.3))

    assert len(list(read_tracks_jsonl(path))) == 3


def test_skips_blank_lines(tmp_path):
    path = tmp_path / "tracks.jsonl"
    path.write_text(json.dumps(VALID) + "\n\n" + json.dumps(VALID) + "\n")

    assert len(list(read_tracks_jsonl(path))) == 2


def test_rejects_malformed_json(tmp_path):
    path = tmp_path / "tracks.jsonl"
    path.write_text('{"kind": "update",\n')

    with pytest.raises(ValueError, match="invalid JSON"):
        list(read_tracks_jsonl(path))


def test_rejects_a_missing_field(tmp_path):
    incomplete = {k: v for k, v in VALID.items() if k != "nis"}

    with pytest.raises(ValueError, match="nis"):
        list(read_tracks_jsonl(write(tmp_path, incomplete)))


def test_rejects_a_missing_state_component(tmp_path):
    broken = dict(VALID, state={"x_m": 1.0, "y_m": 2.0, "vx_mps": 3.0})

    with pytest.raises(ValueError, match="vy_mps"):
        list(read_tracks_jsonl(write(tmp_path, broken)))


def test_rejects_a_misshaped_covariance(tmp_path):
    """A 2x2 covariance would be silently usable by anything indexing the top-left."""
    broken = dict(VALID, covariance=[[1.0, 0.0], [0.0, 1.0]])

    with pytest.raises(ValueError, match=r"\(4, 4\)"):
        list(read_tracks_jsonl(write(tmp_path, broken)))


def test_covariance_round_trips_exactly(tmp_path):
    (estimate,) = read_tracks_jsonl(write(tmp_path, VALID))

    assert estimate.covariance == pytest.approx(np.array(VALID["covariance"]))


def test_a_delete_record_carries_no_measurement(tmp_path):
    """V0.6. A delete row marks the scan on which the tracker ended the track, so a
    track it decided to end can be told apart from one whose records merely stop
    because the run did -- which is the difference SYS-012's continuity metric is made
    of.
    """
    deleted = dict(VALID, kind="delete", status="deleted", meas_id=NO_MEAS_ID, nis=0.0)

    (estimate,) = read_tracks_jsonl(write(tmp_path, deleted))

    assert estimate.is_delete
    assert not estimate.is_update
    assert not estimate.is_confirmed
    assert estimate.meas_id == NO_MEAS_ID


def test_a_tentative_record_is_not_confirmed(tmp_path):
    """The predicate every accuracy figure is filtered by. On a cluttered scenario the
    great majority of tentative tracks are clutter, and averaging the filter's
    performance together with the performance of tracking nothing would describe
    neither.
    """
    (estimate,) = read_tracks_jsonl(write(tmp_path, dict(VALID, status="tentative")))

    assert estimate.is_update
    assert not estimate.is_confirmed


def test_rejects_a_record_with_no_status(tmp_path):
    """Required, not defaulted. A V0.5 tracks.jsonl has no status field, and scoring it
    as though every track were confirmed would report figures for clutter alongside
    figures for targets. Refusing names the problem; a default would hide it.
    """
    without_status = {k: v for k, v in VALID.items() if k != "status"}

    with pytest.raises(ValueError, match="status"):
        list(read_tracks_jsonl(write(tmp_path, without_status)))
