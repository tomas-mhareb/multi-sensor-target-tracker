"""The detector curve renders from the JSON mstt.cv.score writes."""

from __future__ import annotations

import json

import pytest

pytest.importorskip("matplotlib")

from mstt.viz.plot_detector_curve import main  # noqa: E402


def _result(rate: float) -> dict:
    curve = [
        {"max_clutter": limit, "detection_rate": rate * k, "false_alarms_per_frame": fa}
        for k, (limit, fa) in enumerate([(0.5, 0.0), (2.5, 0.6), (None, 12.0)], start=1)
    ]
    return {
        "max_clutter": 2.5,
        "curve": [dict(p, detection_rate=min(p["detection_rate"], 1.0)) for p in curve],
    }


def test_the_curve_is_drawn_even_with_a_point_at_zero_false_alarms(tmp_path):
    dev, test = tmp_path / "dev.json", tmp_path / "test.json"
    dev.write_text(json.dumps(_result(0.3)))
    test.write_text(json.dumps(_result(0.32)))
    out = tmp_path / "curve.png"
    assert main(["--dev", str(dev), "--test", str(test), "--out", str(out)]) == 0
    assert out.stat().st_size > 10_000
