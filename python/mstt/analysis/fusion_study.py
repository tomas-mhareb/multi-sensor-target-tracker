"""SYS-011 measured: what the camera adds, over many paired seeds (V0.9).

SYS-011 asks only that two sensor types with different measurement models are fused
into one track state, and the tracker's tests show that it is. This module asks the
question that makes the requirement worth having: **is the fused track better, and
where?**

**Paired seeds.** For each seed, scenario G (radar only) and scenario I (the same
radar plus a camera) are generated and tracked. ``SeedSequence.spawn`` gives the
radar the identical random stream in both, so within a seed the radar's detections,
misses and noise are the same draws and the camera is the only difference. Comparing
the two runs seed by seed removes most of the run-to-run scatter that two independent
samples would carry.

**Like for like.** I records two estimates at most instants -- after the radar scan
and after the camera frame -- and G one. Each run is reduced to its *last* estimate
at each instant, and only instants present in both are scored, after the settling
time. The evaluator's whole-run figures do not do this, which is why they are not
the comparison.

**Along and across each sensor's line of sight.** A radar measures range well and
direction poorly: in G, 2 m of range noise against about 6 to 8 m across the line of
sight from 1 degree of bearing noise. A camera measures direction only. So the error
is split into the component along the line from a sensor to the target and the
component across it, and the filter's own claimed standard deviation is split the
same way -- once on the radar's axes and once on the camera's.

**The expectation stated before measuring was wrong, and the camera's axes are why.**
It was "a large gain across the radar's line of sight, little along it". On three
seeds the gain along the radar's line of sight (0.79) was nearly that across it
(0.72). The camera adds information across *its own* line of sight, and its line of
sight meets the radar's at 39.5 to 86 degrees in scenario I, so on the radar's axes
that information lands partly in both directions; at 90 degrees it would lie wholly
*along* the radar's. On the camera's axes the effect is where the model says: the
error across the camera's line of sight falls to about 40%, and along it -- the one
direction a camera cannot see -- much less.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import subprocess
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from mstt.analysis.metrics import (
    DEFAULT_SETTLING_S,
    TIME_DECIMALS,
    assign_tracks_to_targets,
    evaluate_run,
    load_truth,
)
from mstt.io.track_jsonl import TrackEstimate, read_tracks_jsonl
from mstt.sim.generate import generate_run, summary_as_dict
from mstt.sim.scenario import Scenario

REPO_ROOT = Path(__file__).resolve().parents[3]
SCENARIOS = REPO_ROOT / "config" / "scenarios"
RADAR_ONLY = "G_single_clean"
FUSED = "I_radar_camera"


@dataclass(frozen=True)
class LineOfSightErrors:
    """Position error and claimed uncertainty, along and across a sensor's line of sight.

    All four are root-mean-square over the scored instants, in metres. The claimed
    figures are ``sqrt(mean(u' P u))``, so each is directly comparable with the RMSE
    beside it: a consistent filter has the two about equal.
    """

    samples: int
    along_rmse_m: float
    across_rmse_m: float
    along_claimed_m: float
    across_claimed_m: float

    @property
    def position_rmse_m(self) -> float:
        return math.hypot(self.along_rmse_m, self.across_rmse_m)


def last_estimate_per_instant(
    estimates: Sequence[TrackEstimate], assignment: dict[int, int]
) -> dict[tuple[int, float], TrackEstimate]:
    """The final estimate of each scored track at each instant.

    Keyed by ``(target_id, rounded t_s)``. tracks.jsonl is in time order and, within an
    instant, in processing order, so the last row seen at a key is the estimate after
    every sensor reporting at that instant. Delete rows repeat the previous estimate
    and are skipped, as in :func:`~mstt.analysis.metrics.error_metrics`.
    """
    final: dict[tuple[int, float], TrackEstimate] = {}
    for estimate in estimates:
        if estimate.is_delete or estimate.track_id not in assignment:
            continue
        final[(assignment[estimate.track_id], round(estimate.t_s, TIME_DECIMALS))] = estimate
    return final


def line_of_sight_errors(
    final: dict[tuple[int, float], TrackEstimate],
    truth: dict[tuple[int, float], np.ndarray],
    sensor_position_m: tuple[float, float],
    keys: Sequence[tuple[int, float]],
) -> LineOfSightErrors:
    """Split error and claimed covariance along and across the sensor's line of sight.

    The line of sight is taken to the *true* position, so both runs of a pair are
    projected on exactly the same axes at each instant.
    """
    if not keys:
        raise ValueError("no instants to score")
    along, across, claimed_along, claimed_across = [], [], [], []
    sensor = np.asarray(sensor_position_m, dtype=np.float64)
    for key in keys:
        estimate = final[key]
        true_state = truth[key]
        offset = true_state[:2] - sensor
        unit = offset / np.linalg.norm(offset)
        normal = np.array([-unit[1], unit[0]])
        error = estimate.state[:2] - true_state[:2]
        position_covariance = estimate.covariance[:2, :2]
        along.append(float(error @ unit))
        across.append(float(error @ normal))
        claimed_along.append(float(unit @ position_covariance @ unit))
        claimed_across.append(float(normal @ position_covariance @ normal))

    def rms(values: list[float]) -> float:
        return math.sqrt(float(np.mean(np.square(values))))

    return LineOfSightErrors(
        samples=len(keys),
        along_rmse_m=rms(along),
        across_rmse_m=rms(across),
        along_claimed_m=math.sqrt(float(np.mean(claimed_along))),
        across_claimed_m=math.sqrt(float(np.mean(claimed_across))),
    )


@dataclass(frozen=True)
class PairResult:
    """One seed: G and I scored on the same instants, on each sensor's axes."""

    seed: int
    radar_only: dict[str, LineOfSightErrors]
    """Keyed by the sensor whose line of sight defines the axes."""
    fused: dict[str, LineOfSightErrors]
    radar_mean_nis_se: float
    """Radar NIS in I, deviation of its mean from the truncated expectation, in s.e."""
    camera_mean_nis_se: float
    radar_inside_95: float
    camera_inside_95: float
    radar_only_nis_se: float
    """The radar's mean NIS deviation in G, for comparison with radar_mean_nis_se."""
    radar_only_nees: float
    """Mean NEES over the whole run after settling, in G and in I. Expected 4.0."""
    fused_nees: float
    confirmed_tracks: tuple[int, int]
    """Confirmed tracks in G and in I. One each is the correct answer."""


def run_scenario(name: str, seed: int, out_dir: Path, tracker: Path) -> Path:
    """Generate one scenario at one seed and track it with the C++ engine."""
    scenario = dataclasses.replace(Scenario.from_yaml(SCENARIOS / f"{name}.yaml"), seed=seed)
    run_dir = out_dir / f"{name}_seed{seed}"
    summary = generate_run(scenario, run_dir)
    (run_dir / "run_summary.json").write_text(json.dumps(summary_as_dict(summary)))
    subprocess.run(
        [str(tracker), "--run", str(run_dir)], check=True, capture_output=True, text=True
    )
    return run_dir


def score_pair(
    radar_only_dir: Path,
    fused_dir: Path,
    seed: int,
    sensor_positions_m: dict[str, tuple[float, float]],
    settling_s: float = DEFAULT_SETTLING_S,
) -> PairResult:
    """Score G and I on the instants both have, after settling."""
    truth = load_truth(radar_only_dir / "truth.csv")
    if truth.keys() != load_truth(fused_dir / "truth.csv").keys():
        raise ValueError(f"seed {seed}: G and I do not share a truth timeline")
    target_ids = {target_id for target_id, _ in truth}

    finals = []
    confirmed = []
    for run_dir in (radar_only_dir, fused_dir):
        estimates = list(read_tracks_jsonl(run_dir / "tracks.jsonl"))
        assignment = assign_tracks_to_targets(estimates, target_ids, truth)
        finals.append(last_estimate_per_instant(estimates, assignment))
        confirmed.append(len({e.track_id for e in estimates if e.is_confirmed}))

    keys = sorted(k for k in finals[0].keys() & finals[1].keys() if k[1] >= settling_s)
    radar_only_metrics = evaluate_run(radar_only_dir, settling_s=settling_s)
    fused_metrics = evaluate_run(fused_dir, settling_s=settling_s)
    consistency = fused_metrics.consistency_by_sensor
    radar, camera = consistency["radar_0"], consistency["camera_0"]
    return PairResult(
        seed=seed,
        radar_only={
            sensor: line_of_sight_errors(finals[0], truth, position, keys)
            for sensor, position in sensor_positions_m.items()
        },
        fused={
            sensor: line_of_sight_errors(finals[1], truth, position, keys)
            for sensor, position in sensor_positions_m.items()
        },
        radar_mean_nis_se=radar.mean_nis_deviation_se,
        camera_mean_nis_se=camera.mean_nis_deviation_se,
        radar_inside_95=radar.fraction_inside_interval,
        camera_inside_95=camera.fraction_inside_interval,
        radar_only_nis_se=radar_only_metrics.consistency.mean_nis_deviation_se,
        radar_only_nees=radar_only_metrics.estimation[0].mean_nees,
        fused_nees=fused_metrics.estimation[0].mean_nees,
        confirmed_tracks=(confirmed[0], confirmed[1]),
    )


def mean_and_standard_error(values: Sequence[float]) -> tuple[float, float]:
    """Sample mean and its standard error, ``s / sqrt(n)`` with the n - 1 estimator."""
    array = np.asarray(values, dtype=np.float64)
    if array.size < 2:
        raise ValueError("a standard error needs at least two values")
    return float(array.mean()), float(array.std(ddof=1) / math.sqrt(array.size))


def summarise(results: Sequence[PairResult]) -> dict:
    """Across seeds: each metric's mean and s.e., and the paired fused/radar-only ratio.

    The ratio is taken per seed and then averaged, so each seed's comparison is made
    on its own radar draws before anything is pooled.
    """

    def compare(g: list[float], i: list[float]) -> dict:
        return {
            "radar_only": mean_and_standard_error(g),
            "fused": mean_and_standard_error(i),
            "ratio": mean_and_standard_error([b / a for a, b in zip(g, i, strict=True)]),
            "fused_better_on": sum(b < a for a, b in zip(g, i, strict=True)),
        }

    summary: dict = {"seeds": [r.seed for r in results], "axes": {}}
    for sensor in results[0].fused:
        axes: dict = {}
        for field in ("along_rmse_m", "across_rmse_m", "along_claimed_m", "across_claimed_m"):
            axes[field] = compare(
                [getattr(r.radar_only[sensor], field) for r in results],
                [getattr(r.fused[sensor], field) for r in results],
            )
        summary["axes"][sensor] = axes
    # Position RMSE does not depend on the axes; any sensor's gives the same value.
    first = next(iter(results[0].fused))
    summary["position_rmse_m"] = compare(
        [r.radar_only[first].position_rmse_m for r in results],
        [r.fused[first].position_rmse_m for r in results],
    )
    for field in (
        "radar_mean_nis_se",
        "camera_mean_nis_se",
        "radar_inside_95",
        "camera_inside_95",
        "radar_only_nis_se",
        "radar_only_nees",
        "fused_nees",
    ):
        summary[field] = mean_and_standard_error([getattr(r, field) for r in results])
    summary["confirmed_tracks"] = sorted({r.confirmed_tracks for r in results})
    summary["samples_per_seed"] = sorted({r.fused[first].samples for r in results})
    return summary


def format_summary(summary: dict) -> str:
    def cell(pair: tuple[float, float], digits: int = 3) -> str:
        return f"{pair[0]:.{digits}f} ± {pair[1]:.{digits}f}"

    seeds = summary["seeds"]
    lines = [
        f"SYS-011 fusion study: {RADAR_ONLY} against {FUSED}, seeds {seeds[0]}-{seeds[-1]} "
        f"({len(seeds)} pairs), mean ± s.e. over seeds",
        "",
        f"{'':28}{'radar only':>18}{'radar+camera':>18}{'ratio':>16}{'better on':>11}",
    ]

    def row(label: str, data: dict) -> str:
        return (
            f"{label:28}{cell(data['radar_only']):>18}{cell(data['fused']):>18}"
            f"{cell(data['ratio']):>16}{data['fused_better_on']:>6} / {len(seeds)}"
        )

    lines.append(row("position RMSE (m)", summary["position_rmse_m"]))
    for sensor, axes in summary["axes"].items():
        lines.append(f"on {sensor}'s line of sight")
        for field, label in (
            ("along_rmse_m", "  RMSE along (m)"),
            ("across_rmse_m", "  RMSE across (m)"),
            ("along_claimed_m", "  claimed σ along (m)"),
            ("across_claimed_m", "  claimed σ across (m)"),
        ):
            lines.append(row(label, axes[field]))
    lines += [
        "",
        "consistency in the fused runs (mean NIS deviation from its truncated expectation)",
        f"  radar  : {cell(summary['radar_mean_nis_se'], 2)} s.e., "
        f"{cell(summary['radar_inside_95'], 4)} inside the 95% interval",
        f"  camera : {cell(summary['camera_mean_nis_se'], 2)} s.e., "
        f"{cell(summary['camera_inside_95'], 4)} inside the 95% interval",
        f"  radar in G, for comparison : {cell(summary['radar_only_nis_se'], 2)} s.e.",
        f"mean NEES (expected 4.0)   : G {cell(summary['radar_only_nees'])}, "
        f"I {cell(summary['fused_nees'])}",
        f"confirmed tracks (G, I) seen across seeds: {summary['confirmed_tracks']}",
        f"instants scored per seed: {summary['samples_per_seed']}",
    ]
    return "\n".join(lines)


SERIES_COLOUR = "#257de0"  # categorical slot 1 of the reference palette
PRIMARY_INK = "#191919"
SECONDARY_INK = "#666666"
GRID = "#e7e7e7"
BASELINE = "#c2c2c2"


def plot_ratios(results: Sequence[PairResult], output: Path) -> Path:
    """One row per error component; one dot per seed at its fused / radar-only ratio.

    A single series, so one hue and no legend; the row labels name the components.
    The mean of each row is written at its right, and a dashed line marks a ratio of
    one -- no change -- so a dot left of it is a seed on which fusion helped.
    """
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = [
        ("position error", lambda r, s: getattr(r, s)["radar_0"].position_rmse_m),
        ("across the camera's line of sight", lambda r, s: getattr(r, s)["camera_0"].across_rmse_m),
        ("along the camera's line of sight", lambda r, s: getattr(r, s)["camera_0"].along_rmse_m),
        ("across the radar's line of sight", lambda r, s: getattr(r, s)["radar_0"].across_rmse_m),
        ("along the radar's line of sight", lambda r, s: getattr(r, s)["radar_0"].along_rmse_m),
    ]
    jitter = np.random.default_rng(0).uniform(-0.18, 0.18, size=len(results))

    fig, ax = plt.subplots(figsize=(9.0, 4.2))
    for index, (_label, value) in enumerate(rows):
        y = len(rows) - 1 - index
        ratios = np.array([value(r, "fused") / value(r, "radar_only") for r in results])
        ax.scatter(
            ratios,
            y + jitter,
            s=30,
            color=SERIES_COLOUR,
            edgecolors="white",
            linewidths=1.0,
            alpha=0.85,
            zorder=3,
        )
        mean, se = mean_and_standard_error(ratios)
        ax.plot([mean, mean], [y - 0.3, y + 0.3], color=PRIMARY_INK, linewidth=2.0, zorder=4)
        ax.text(
            1.13, y, f"{mean:.3f} ± {se:.3f}", va="center", ha="left", color=PRIMARY_INK, fontsize=9
        )
    ax.axvline(1.0, color=SECONDARY_INK, linestyle=(0, (6, 4)), linewidth=1.5, zorder=2)
    ax.text(
        0.99,
        len(rows) - 0.45,
        "no change",
        ha="right",
        va="bottom",
        color=SECONDARY_INK,
        fontsize=8,
    )
    ax.set_yticks(range(len(rows)), [label for label, _ in reversed(rows)], color=PRIMARY_INK)
    ax.set_xlim(0.0, 1.12)
    ax.set_ylim(-0.6, len(rows) - 0.2)
    ax.set_xlabel("RMSE with the camera ÷ RMSE radar only, same seed", color=SECONDARY_INK)
    ax.tick_params(colors=SECONDARY_INK, length=0)
    ax.grid(axis="x", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color(BASELINE)
    seeds = [r.seed for r in results]
    fig.suptitle(
        f"What the camera adds: {len(results)} paired seeds ({seeds[0]}–{seeds[-1]}), "
        "G_single_clean against I_radar_camera",
        x=0.01,
        ha="left",
        color=PRIMARY_INK,
        fontsize=11,
    )
    fig.text(
        0.01,
        0.01,
        "Each dot is one seed; the bar is the mean, written at right as mean ± s.e. "
        f"Scored on the last estimate at each instant after {DEFAULT_SETTLING_S:g} s.",
        color=SECONDARY_INK,
        fontsize=8,
    )
    fig.tight_layout(rect=(0, 0.04, 0.93, 0.95))
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)
    return output


def parse_seeds(text: str) -> list[int]:
    """``"1-40"`` or ``"3,7,9"``."""
    if "-" in text:
        first, last = (int(part) for part in text.split("-", 1))
        return list(range(first, last + 1))
    return [int(part) for part in text.split(",")]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seeds", type=parse_seeds, default=parse_seeds("1-40"))
    parser.add_argument("--tracker", type=Path, default=REPO_ROOT / "build" / "apps" / "tracker")
    parser.add_argument("--work", type=Path, default=REPO_ROOT / "data" / "runs" / "fusion_study")
    parser.add_argument("--out", type=Path, help="write the per-seed results and summary here")
    parser.add_argument("--plot", type=Path, help="write the per-seed ratio figure here")
    args = parser.parse_args(argv)

    positions = {
        sensor.sensor_id: tuple(sensor.position_m)
        for sensor in Scenario.from_yaml(SCENARIOS / f"{FUSED}.yaml").sensors
    }
    results = []
    for seed in args.seeds:
        g = run_scenario(RADAR_ONLY, seed, args.work, args.tracker)
        i = run_scenario(FUSED, seed, args.work, args.tracker)
        results.append(score_pair(g, i, seed, positions))

    summary = summarise(results)
    print(format_summary(summary))
    if args.out:
        args.out.write_text(
            json.dumps(
                {"summary": summary, "per_seed": [dataclasses.asdict(r) for r in results]},
                indent=2,
            )
            + "\n"
        )
        print(f"\nwritten: {args.out}")
    if args.plot:
        print(f"written: {plot_ratios(results, args.plot)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
