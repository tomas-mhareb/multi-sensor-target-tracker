"""Tracking latency, missed targets and association rates (V1.0, section 17).

Hand-built runs, small enough to check by reading. Each pins one definition from
``mstt.analysis.association``.
"""

from __future__ import annotations

import numpy as np
import pytest

from mstt.analysis.association import association_metrics
from mstt.analysis.continuity import continuity_metrics
from mstt.io.measurement_jsonl import FALSE_ALARM_TARGET_ID
from mstt.io.track_jsonl import (
    CONFIRMED_STATUS,
    INIT_KIND,
    TENTATIVE_STATUS,
    UPDATE_KIND,
    TrackEstimate,
)

CLUTTER = FALSE_ALARM_TARGET_ID


def follow(track_id: int, consumed: list[tuple[float, int]], tentative: int = 2) -> list:
    """A track consuming ``(t_s, meas_id)`` in order; the first ``tentative`` rows
    tentative, the rest confirmed -- the lifecycle's shape with M = 3."""
    return [
        TrackEstimate(
            kind=INIT_KIND if i == 0 else UPDATE_KIND,
            status=TENTATIVE_STATUS if i < tentative else CONFIRMED_STATUS,
            t_s=t_s,
            track_id=track_id,
            meas_id=meas_id,
            sensor_id="radar_0",
            state=np.zeros(4),
            covariance=np.eye(4),
            nis=0.0,
        )
        for i, (t_s, meas_id) in enumerate(consumed)
    ]


def scans(first: int, count: int, start_t: float = 0.0) -> list[tuple[float, int]]:
    """``count`` detections one second apart, meas_ids from ``first``."""
    return [(start_t + i, first + i) for i in range(count)]


def score(estimates, key, times):
    return association_metrics(estimates, key, times, continuity_metrics(estimates, key))


def run_of(target_scans: dict[int, list[tuple[float, int]]], clutter=()):
    key = {m: target for target, rows in target_scans.items() for _, m in rows}
    key |= {m: CLUTTER for _, m in clutter}
    times = {m: t for rows in target_scans.values() for t, m in rows} | {m: t for t, m in clutter}
    return key, times


def test_the_confirmation_rule_is_the_latency_of_a_clean_track():
    detections = scans(0, 10)
    key, times = run_of({7: detections})
    result = score(follow(1, detections), key, times)

    (target,) = result.targets
    assert (target.first_detection_s, target.first_confirmed_s) == (0.0, 2.0)
    assert target.time_to_confirm_s == 2.0, "M = 3: confirmed on the third detection"
    assert result.missed_targets == 0
    assert result.associated_fraction == result.correctly_associated_fraction == 0.8


def test_latency_counts_from_the_targets_own_first_detection():
    detections = scans(0, 6, start_t=40.0)
    key, times = run_of({7: detections})
    assert score(follow(1, detections), key, times).targets[0].time_to_confirm_s == 2.0


def test_a_target_never_confirmed_is_missed_and_has_no_latency():
    detections = scans(0, 5)
    key, times = run_of({7: detections})
    result = score(follow(1, detections[:2]), key, times)  # deleted while tentative
    assert result.missed_targets == 1
    assert result.targets[0].time_to_confirm_s is None
    assert result.mean_time_to_confirm_s is None and result.max_time_to_confirm_s is None
    assert result.associated == 0


def test_a_detection_taken_by_another_targets_track_is_associated_but_not_correctly():
    a, b = scans(0, 8), scans(10, 6, start_t=3.0)
    key, times = run_of({1: a, 2: b})
    # B's first detection, at t = 3, is taken by A's confirmed track; B's own track
    # starts on the next and confirms on its third, at t = 6.
    estimates = follow(1, sorted(a + b[:1])) + follow(2, b[1:])
    result = score(estimates, key, times)

    by_target = {t.target_id: t for t in result.targets}
    assert by_target[2].first_detection_s == 3.0
    assert by_target[2].time_to_confirm_s == 3.0, "not 0: that detection went to A's track"
    assert result.associated == 6 + 1 + 3  # A from its 3rd; B's stray; B from its 3rd
    assert result.correctly_associated == 6 + 3


def test_false_alarms_taken_by_a_confirmed_track_are_counted():
    detections = scans(0, 6)
    clutter = [(3.5, 100), (4.5, 101), (5.5, 102)]
    key, times = run_of({7: detections}, clutter)
    estimates = follow(1, sorted(detections + clutter[:1]))
    result = score(estimates, key, times)
    assert (result.false_alarms, result.false_alarms_associated) == (3, 1)
    assert result.false_alarms_associated_fraction == pytest.approx(1 / 3)


def test_with_no_false_alarms_the_fraction_is_absent_not_zero():
    detections = scans(0, 4)
    key, times = run_of({7: detections})
    assert score(follow(1, detections), key, times).false_alarms_associated_fraction is None


def test_mean_and_max_latency_are_over_the_confirmed_targets_only():
    a, b, c = scans(0, 6), scans(10, 8), scans(20, 2)
    key, times = run_of({1: a, 2: b, 3: c})
    estimates = follow(1, a) + follow(2, b, tentative=4) + follow(3, c)
    result = score(estimates, key, times)
    assert [t.time_to_confirm_s for t in result.targets] == [2.0, 4.0, None]
    assert (result.mean_time_to_confirm_s, result.max_time_to_confirm_s) == (3.0, 4.0)
    assert result.missed_targets == 1


def test_a_key_measurement_with_no_time_means_the_files_disagree():
    detections = scans(0, 4)
    key, times = run_of({7: detections})
    del times[2]
    with pytest.raises(ValueError, match="different runs"):
        score(follow(1, detections), key, times)
