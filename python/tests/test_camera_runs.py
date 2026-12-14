"""Every reader of a run directory copes with camera rows (V0.9).

Adding camera rows to measurements.jsonl broke the run plot, which assumed every row
had a range and a bearing, and would have broken the measurement baseline the same
way. Both now handle polar rows only, deliberately: a pixel column is a line of
sight with no range, so it is neither a point on a map nor a position with an error.
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from mstt.analysis.metrics import measurement_baseline
from mstt.sim.generate import generate_run, summary_as_dict
from mstt.sim.scenario import Scenario
from mstt.viz.plot_run import plot_run

SCENARIOS = Path(__file__).resolve().parents[2] / "config" / "scenarios"


@pytest.fixture(scope="module")
def runs(tmp_path_factory):
    root = tmp_path_factory.mktemp("runs")
    for name in ("G_single_clean", "I_radar_camera"):
        summary = generate_run(Scenario.from_yaml(SCENARIOS / f"{name}.yaml"), root / name)
        # plot_run reads run_summary.json, which the CLI (not generate_run) writes.
        (root / name / "run_summary.json").write_text(json.dumps(summary_as_dict(summary)))
    return root


def test_the_run_plot_draws_a_camera_run(runs, tmp_path):
    output = plot_run(runs / "I_radar_camera", tmp_path / "plot.png")
    assert output.stat().st_size > 10_000


def test_the_measurement_baseline_scores_only_radar_rows(runs):
    # Scenario I is G plus a camera, with G's radar draws, so its radar-only baseline
    # must be G's to the last bit.
    assert measurement_baseline(runs / "I_radar_camera") == measurement_baseline(
        runs / "G_single_clean"
    )
