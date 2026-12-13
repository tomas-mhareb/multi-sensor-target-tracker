"""Tests for track continuity and false-track count (V0.8, SYS-012).

Every case is a hand-built run small enough to check by reading: a few tracks, a few
detections, an evaluation key. Each pins one definition from the module docstring, and
the last block checks the definitions against facts about ``F_false_alarms`` that were
established by hand at V0.6, before this module existed.
"""

from __future__ import annotations

import random

import numpy as np
import pytest

from mstt.analysis.continuity import NO_TRACK, continuity_metrics
from mstt.io.measurement_jsonl import (
    FALSE_ALARM_TARGET_ID,
    read_measurement_truth_csv,
    write_measurement_truth_csv,
)
from mstt.io.track_jsonl import (
    CONFIRMED_STATUS,
    DELETE_KIND,
    DELETED_STATUS,
    INIT_KIND,
    NO_MEAS_ID,
    TENTATIVE_STATUS,
    UPDATE_KIND,
    TrackEstimate,
)

CLUTTER = FALSE_ALARM_TARGET_ID


def row(kind: str, status: str, t_s: float, track_id: int, meas_id: int) -> TrackEstimate:
    return TrackEstimate(
        kind=kind,
        status=status,
        t_s=t_s,
        track_id=track_id,
        meas_id=meas_id,
        sensor_id="radar_0",
        state=np.zeros(4),
        covariance=np.eye(4),
        nis=0.0,
    )


def follow(track_id: int, consumed: list[tuple[float, int]], tentative: int = 2) -> list:
    """A track consuming ``(t_s, meas_id)`` in order: an init, then updates, with the
    first ``tentative`` rows tentative and the rest confirmed -- the shape the
    lifecycle produces with M = 3."""
    rows = []
    for index, (t_s, meas_id) in enumerate(consumed):
        kind = INIT_KIND if index == 0 else UPDATE_KIND
        status = TENTATIVE_STATUS if index < tentative else CONFIRMED_STATUS
        rows.append(row(kind, status, t_s, track_id, meas_id))
    return rows


def scans(first: int, count: int, start_t: float = 0.0) -> list[tuple[float, int]]:
    """``count`` consecutive detections, meas_ids from ``first``, 0.1 s apart."""
    return [(round(start_t + 0.1 * i, 1), first + i) for i in range(count)]


# ------------------------------------------------------------ one target, one track


def test_one_track_following_one_target_throughout_has_no_switches():
    key = {meas_id: 1 for meas_id in range(10)}

    metrics = continuity_metrics(follow(7, scans(0, 10)), key)

    (target,) = metrics.targets
    assert target.identity_switches == 0
    assert target.longest_track_id == 7
    assert metrics.false_tracks == 0
    assert metrics.redundant_tracks == 0


def test_detections_taken_while_tentative_count_as_uncovered():
    """Initiation lag is real and is reported, not hidden: with M = 3 the first two
    detections are consumed before the track is confirmed."""
    key = {meas_id: 1 for meas_id in range(10)}

    (target,) = continuity_metrics(follow(7, scans(0, 10)), key).targets

    assert target.detections == 10
    assert target.covered == 8
    assert target.coverage == pytest.approx(0.8)
    assert target.continuity == pytest.approx(0.8)


def test_a_detection_no_track_consumed_is_uncovered_rather_than_an_error():
    """The tracker caps its track count, so a measurement can go unconsumed."""
    key = {meas_id: 1 for meas_id in range(11)}

    (target,) = continuity_metrics(follow(7, scans(0, 10)), key).targets

    assert target.detections == 11
    assert target.covered == 8


def test_a_target_no_confirmed_track_ever_followed_has_zero_continuity():
    key = {0: 1, 1: 1, 2: 2, 3: 2, 4: 2, 5: 2, 6: 2}
    estimates = follow(3, [(0.0, 0), (0.1, 1)]) + follow(4, scans(2, 5))

    by_target = {t.target_id: t for t in continuity_metrics(estimates, key).targets}

    assert by_target[1].longest_track_id == NO_TRACK
    assert by_target[1].continuity == 0.0
    assert by_target[1].coverage == 0.0


# -------------------------------------------------------------------- handovers


def test_a_handover_is_one_switch_and_leaves_the_shorter_track_redundant():
    """ADR-017's failure in miniature: track 7 holds the target, then track 9 takes it
    and keeps it. One switch; track 7 followed the target for longer, so track 9 is the
    redundant fragment."""
    key = {meas_id: 1 for meas_id in range(20)}
    estimates = follow(7, scans(0, 12)) + follow(9, scans(12, 8, start_t=1.2), tentative=0)

    metrics = continuity_metrics(estimates, key)

    (target,) = metrics.targets
    assert target.identity_switches == 1
    assert target.longest_track_id == 7
    assert target.continuity == pytest.approx(10 / 20)
    assert {t.track_id: t.redundant for t in metrics.tracks} == {7: False, 9: True}
    assert metrics.false_tracks == 0


def test_a_swap_and_a_swap_back_is_two_switches():
    """F_false_alarms at the shipped gate does exactly this: track 2170 takes two of
    the target's detections and track 7 takes it back."""
    key = {meas_id: 1 for meas_id in range(12)}
    estimates = (
        follow(7, scans(0, 6))
        + follow(5, [(0.6, 6), (0.7, 7)], tentative=0)
        + [row(UPDATE_KIND, CONFIRMED_STATUS, round(0.1 * i, 1), 7, i) for i in range(8, 12)]
    )

    (target,) = continuity_metrics(estimates, key).targets

    assert target.identity_switches == 2


def test_two_tracks_exchanging_two_targets_switch_each_once_and_neither_is_false():
    """The crossing failure, and the case that fixed the false-track definition.

    Each track follows one target for half its life and the other for the rest, so
    neither has a majority target. An earlier rule -- credited only with a strict
    majority -- called both of them false tracks. They are not: neither was ever fed
    clutter. They swapped identities, which the switch count already records, and
    counting it again as two false tracks would report one failure twice.
    """
    key = {**{i: 1 for i in range(0, 6)}, **{i: 2 for i in range(6, 12)}}
    # Track 7 takes target 1 then target 2; track 8 the reverse. Detections at the
    # same instants, one per target per scan.
    estimates = follow(
        7, [(0.0, 0), (0.1, 1), (0.2, 2), (0.3, 9), (0.4, 10), (0.5, 11)], tentative=0
    ) + follow(8, [(0.0, 6), (0.1, 7), (0.2, 8), (0.3, 3), (0.4, 4), (0.5, 5)], tentative=0)

    metrics = continuity_metrics(estimates, key)

    assert [t.identity_switches for t in metrics.targets] == [1, 1]
    assert metrics.false_tracks == 0
    assert all(t.label in (1, 2) for t in metrics.tracks)


# ------------------------------------------------------------------ false tracks


def test_a_confirmed_track_built_from_clutter_is_false():
    key = {**{i: 1 for i in range(10)}, 100: CLUTTER, 101: CLUTTER, 102: CLUTTER}
    estimates = follow(7, scans(0, 10)) + follow(50, [(2.0, 100), (2.1, 101), (2.2, 102)])

    metrics = continuity_metrics(estimates, key)

    assert metrics.false_tracks == 1
    (false,) = [t for t in metrics.tracks if t.is_false]
    assert false.track_id == 50
    assert false.purity == 1.0
    assert not false.redundant


def test_half_clutter_counts_as_false():
    """Ties go to false: a track is never credited with a target it did not mostly
    follow."""
    key = {**{i: 1 for i in range(10)}, 100: CLUTTER, 101: CLUTTER, 20: 1, 21: 1}
    estimates = follow(7, scans(0, 10)) + follow(50, [(2.0, 100), (2.1, 101), (2.2, 20), (2.3, 21)])

    (track,) = [t for t in continuity_metrics(estimates, key).tracks if t.track_id == 50]

    assert track.is_false


def test_a_track_mostly_fed_by_a_target_is_credited_despite_some_clutter():
    """F_false_alarms' track 2170: one clutter return and three of the target's
    detections. Not false -- it reports a real target, a second time."""
    key = {**{i: 1 for i in range(10)}, 100: CLUTTER, 20: 1, 21: 1, 22: 1}
    estimates = follow(7, scans(0, 10)) + follow(50, [(2.0, 100), (2.1, 20), (2.2, 21), (2.3, 22)])

    (track,) = [t for t in continuity_metrics(estimates, key).tracks if t.track_id == 50]

    assert not track.is_false
    assert track.label == 1
    assert track.purity == pytest.approx(0.75)
    assert track.redundant


def test_a_track_that_never_confirmed_is_not_classified_at_all():
    """SYS-012's false-track count is about tracks the tracker committed to. On
    F_false_alarms 2368 tentative tracks die unconfirmed; counting them would measure
    the clutter, not the tracker."""
    key = {**{i: 1 for i in range(10)}, 100: CLUTTER}
    estimates = (
        follow(7, scans(0, 10))
        + [row(INIT_KIND, TENTATIVE_STATUS, 0.5, 50, 100)]
        + [row(DELETE_KIND, DELETED_STATUS, 0.9, 50, NO_MEAS_ID)]
    )

    metrics = continuity_metrics(estimates, key)

    assert [t.track_id for t in metrics.tracks] == [7]
    assert metrics.false_tracks == 0


# --------------------------------------------------------------- robustness


def test_the_result_does_not_depend_on_row_order():
    key = {meas_id: 1 for meas_id in range(20)}
    estimates = follow(7, scans(0, 12)) + follow(9, scans(12, 8, start_t=1.2), tentative=0)
    shuffled = list(estimates)
    random.Random(20260915).shuffle(shuffled)

    assert continuity_metrics(shuffled, key) == continuity_metrics(estimates, key)


def test_the_result_does_not_depend_on_the_order_of_the_keys_rows():
    """Switches are counted in time order, never in the order the key was written.

    docs/conventions.md 6.2 promises that meas_id increases with time, and this case
    keeps that promise; nothing promises the key file lists its rows in meas_id order.
    Added after mutation testing: with the time sort removed, every other case still
    passed, because each one happened to build its key in time order. Here the rows
    are interleaved, and counting in row order would see four switches where the
    tracker made two.
    """
    # In time order the consuming tracks are 7, 7, 8, 8, 7, 7: two switches.
    estimates = follow(7, [(0.0, 0), (0.1, 1)], tentative=0) + follow(
        8, [(0.2, 2), (0.3, 3)], tentative=0
    )
    estimates += [row(UPDATE_KIND, CONFIRMED_STATUS, 0.4, 7, 4)]
    estimates += [row(UPDATE_KIND, CONFIRMED_STATUS, 0.5, 7, 5)]
    key = {meas_id: 1 for meas_id in (0, 2, 4, 1, 3, 5)}

    (target,) = continuity_metrics(estimates, key).targets

    assert target.identity_switches == 2


def test_a_measurement_missing_from_the_key_means_the_files_do_not_match():
    with pytest.raises(ValueError, match="different runs"):
        continuity_metrics(follow(7, scans(0, 3)), {0: 1, 1: 1})


def test_a_measurement_consumed_twice_is_a_tracker_defect():
    estimates = follow(7, scans(0, 3)) + follow(8, [(0.2, 2)])

    with pytest.raises(ValueError, match="one-to-one"):
        continuity_metrics(estimates, {0: 1, 1: 1, 2: 1})


def test_a_key_with_no_target_leaves_continuity_undefined_rather_than_perfect():
    with pytest.raises(ValueError, match="no measurement to any target"):
        continuity_metrics(follow(7, scans(0, 3)), {0: CLUTTER, 1: CLUTTER, 2: CLUTTER})


def test_the_summary_aggregates_over_targets():
    key = {**{i: 1 for i in range(10)}, **{i: 2 for i in range(10, 20)}}
    estimates = follow(7, scans(0, 10)) + follow(8, scans(10, 10), tentative=4)

    metrics = continuity_metrics(estimates, key)

    assert metrics.min_continuity == pytest.approx(0.6)
    assert metrics.mean_continuity == pytest.approx(0.7)
    assert metrics.min_coverage == pytest.approx(0.6)
    summary = metrics.as_dict()
    assert summary["identity_switches"] == 0
    assert len(summary["targets"]) == 2


# --------------------------------------------------------------- the key reader


def test_the_key_reads_back_what_the_simulator_wrote(tmp_path):
    path = tmp_path / "measurement_truth.csv"
    write_measurement_truth_csv(path, [(0, 1), (1, CLUTTER), (2, 3)])

    assert read_measurement_truth_csv(path) == {0: 1, 1: CLUTTER, 2: 3}


def test_a_duplicate_meas_id_in_the_key_is_rejected(tmp_path):
    path = tmp_path / "measurement_truth.csv"
    write_measurement_truth_csv(path, [(0, 1), (0, 2)])

    with pytest.raises(ValueError, match="appears twice"):
        read_measurement_truth_csv(path)


def test_a_missing_key_names_the_cause(tmp_path):
    with pytest.raises(FileNotFoundError, match="re-run the simulator"):
        read_measurement_truth_csv(tmp_path / "measurement_truth.csv")
