"""Detection rate, false alarms, the operating-point rule, and the column series.

On hand-built records, so every count can be checked by hand.
"""

from __future__ import annotations

import pytest

from mstt.cv.detector import DetectorConfig
from mstt.cv.score import (
    FrameRecord,
    Hit,
    choose_operating_point,
    column_series,
    load,
    operating_point,
    run_clip,
    save,
)


def hit(u: float, clutter: float, on_drone: bool) -> Hit:
    return Hit(u_px=u, v_px=10.0, clutter=clutter, on_drone=on_drone)


RECORDS = {
    "V_DRONE_001": [
        FrameRecord(True, (hit(100.0, 1.0, True), hit(400.0, 1.0, False))),  # hit + sky FA
        FrameRecord(True, (hit(101.0, 5.0, True),)),  # drone against trees
        FrameRecord(True, ()),  # missed
        FrameRecord(False, (hit(300.0, 9.0, False),)),  # no drone; ground FA
    ],
}


def test_without_a_limit_every_detection_counts():
    point = operating_point(RECORDS, None)
    assert point["labelled_frames"] == 3 and point["frames"] == 4
    assert point["detection_rate"] == pytest.approx(2 / 3)
    assert point["false_alarms_per_frame"] == pytest.approx(2 / 4)


def test_a_clutter_limit_removes_drones_and_false_alarms_alike():
    point = operating_point(RECORDS, 2.0)
    assert point["detection_rate"] == pytest.approx(1 / 3)
    assert point["false_alarms_per_frame"] == pytest.approx(1 / 4)


def test_the_limit_is_inclusive():
    assert operating_point(RECORDS, 5.0)["detection_rate"] == pytest.approx(2 / 3)


def test_the_rule_takes_the_best_detection_within_the_false_alarm_budget():
    curve = [
        {"max_clutter": 1.0, "detection_rate": 0.5, "false_alarms_per_frame": 0.2},
        {"max_clutter": 3.0, "detection_rate": 0.7, "false_alarms_per_frame": 1.0},
        {"max_clutter": 6.0, "detection_rate": 0.8, "false_alarms_per_frame": 3.0},
    ]
    assert choose_operating_point(curve) == 3.0


def test_the_rule_refuses_when_nothing_is_within_budget():
    with pytest.raises(ValueError, match="budget"):
        choose_operating_point(
            [{"max_clutter": 1.0, "detection_rate": 1.0, "false_alarms_per_frame": 2.0}]
        )


def test_the_column_series_takes_one_on_drone_detection_or_none():
    two_on_drone = {"c": [FrameRecord(True, (hit(1.0, 0.0, True), hit(2.0, 0.0, True)))]}
    assert column_series(RECORDS, None) == [[100.0, 101.0, None, None]]
    assert column_series(RECORDS, 2.0) == [[100.0, None, None, None]]
    assert column_series(two_on_drone, None) == [[None]], "ambiguous: which is the drone?"


def test_records_survive_the_cache(tmp_path):
    path = tmp_path / "detections.json"
    save(RECORDS, path)
    assert load(path) == RECORDS


def test_a_run_with_a_limit_already_applied_is_refused(tmp_path):
    with pytest.raises(ValueError, match="max_clutter=None"):
        run_clip(tmp_path / "clip.mp4", [], DetectorConfig(max_clutter=3.0))
