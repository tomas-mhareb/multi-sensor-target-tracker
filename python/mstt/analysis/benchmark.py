"""The V1.0 benchmark: every trackable scenario over many seeds, one table.

    python -m mstt.analysis.benchmark --seeds 1-20 --out data/runs/benchmark/benchmark.json

**Why many seeds.** One run is one draw of the noise, the misses and the clutter. Its
RMSE could be lucky; its zero false tracks could be one seed in ten. So each scenario
is generated at every seed in the list, tracked by the C++ engine, and scored, and
every figure is reported as a mean over seeds with its standard error,
``s / sqrt(n)``: how far the mean itself could plausibly move with another set of
seeds. A standard deviation would describe one run's scatter instead; that is not
what a reader comparing two numbers needs.

**What is reported.** Section 17 of the specification, per scenario: position and
velocity RMSE after settling, against the unfiltered measurements; SYS-006 consistency
(how many seeds pass); continuity, identity switches and false tracks (SYS-012); time
to confirm, missed targets and association (SYS-016); and the update-cycle time and
core share, from the tracker's own ``timing.json``.

**Timing is labelled, never pooled with the rest.** Everything except timing
reproduces exactly from a seed. Timing depends on the machine and on what else it was
doing, so the table says which platform measured it, and only DEV-1's figures are
quoted as performance (``docs/test-results.md``, Platforms).

**A broken track is shown, not averaged away.** The accuracy figures score one track
per target -- the assignment's choice, by lowest mean error (``assign_tracks_to_targets``)
-- so in a run where a target lost its track and gained a second one, the RMSE covers
only the scored track's share of the run, which can be the easier part or the harder:
in H_manoeuvring at seeds 1-20, two such runs scored only the straight leg after the
last turn and read better than the unbroken runs' mean, and one read worse.
Each scenario therefore reports how many runs had a second track on a target, and the
lowest share of scans any run had scored.

**A failed run is a result.** If the tracker refuses a run -- it exits non-zero when
no track was ever confirmed -- the seed is recorded as failed and counted in the
table, never silently dropped: dropping the seeds that fail would flatter every mean.

The markdown tables :func:`format_markdown` prints are pasted into the docs as they
are, so no figure in the README is typed by hand.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import subprocess
import sys
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path

from mstt.analysis.metrics import evaluate_run
from mstt.analysis.seeds import mean_and_standard_error, parse_seeds
from mstt.sim.generate import generate_run, summary_as_dict
from mstt.sim.scenario import Scenario

REPO_ROOT = Path(__file__).resolve().parents[3]
SCENARIO_DIR = REPO_ROOT / "config" / "scenarios"

SCENARIOS = (
    "G_single_clean",
    "H_manoeuvring",
    "D_crossing",
    "C_multi_target",
    "B_single_noisy",
    "E_missed_detections",
    "F_false_alarms",
    "I_radar_camera",
)
"""The eight scenarios end_to_end.sh tracks. A_single_cv has no sensor."""

DEFAULT_SEEDS = "1-20"


@dataclass(frozen=True)
class RunRecord:
    """One scenario at one seed, reduced to the figures the table reports."""

    scenario: str
    seed: int
    targets: int
    position_rmse_m: float
    velocity_rmse_mps: float
    measurement_rmse_m: float
    improvement: float
    meets_sys_006: bool
    mean_continuity: float
    identity_switches: int
    false_tracks: int
    redundant_tracks: int
    scored_scan_fraction: float
    missed_targets: int
    mean_time_to_confirm_s: float | None
    correctly_associated: float
    false_alarms_associated: float | None
    cycle_mean_us: float
    cycle_p95_us: float
    cycle_max_us: float
    core_share: float | None


@dataclass(frozen=True)
class FailedRun:
    scenario: str
    seed: int
    reason: str


def record_from(scenario: str, seed: int, metrics: dict, timing: dict) -> RunRecord:
    """Reduce one run's ``metrics.json`` and ``timing.json`` contents to a record."""
    association = metrics["association"]
    continuity = metrics["continuity"]
    return RunRecord(
        scenario=scenario,
        seed=seed,
        targets=len(association["targets"]),
        position_rmse_m=metrics["steady_state"]["position_rmse_m"],
        velocity_rmse_mps=metrics["steady_state"]["velocity_rmse_mps"],
        measurement_rmse_m=metrics["baseline"]["position_rmse_m"],
        improvement=metrics["improvement_factor"],
        meets_sys_006=all(
            block["meets_sys_006"] for block in metrics["consistency_by_sensor"].values()
        ),
        mean_continuity=continuity["mean_continuity"],
        identity_switches=continuity["identity_switches"],
        false_tracks=continuity["false_tracks"],
        redundant_tracks=continuity["redundant_tracks"],
        scored_scan_fraction=metrics["scored_scan_fraction"],
        missed_targets=association["missed_targets"],
        mean_time_to_confirm_s=association["mean_time_to_confirm_s"],
        correctly_associated=association["correctly_associated_fraction"],
        false_alarms_associated=association["false_alarms_associated_fraction"],
        cycle_mean_us=timing["cycle_us"]["mean"],
        cycle_p95_us=timing["cycle_us"]["p95"],
        cycle_max_us=timing["cycle_us"]["max"],
        core_share=timing["real_time_core_share"],
    )


def run_one(scenario: str, seed: int, work: Path, tracker: Path) -> RunRecord | FailedRun:
    """Generate, track and score one scenario at one seed."""
    spec = dataclasses.replace(Scenario.from_yaml(SCENARIO_DIR / f"{scenario}.yaml"), seed=seed)
    run_dir = work / f"{scenario}_seed{seed}"
    summary = generate_run(spec, run_dir)
    (run_dir / "run_summary.json").write_text(json.dumps(summary_as_dict(summary)))
    result = subprocess.run(
        [str(tracker), "--run", str(run_dir)], capture_output=True, text=True, check=False
    )
    if result.returncode != 0:
        lines = (result.stderr or result.stdout).strip().splitlines()
        return FailedRun(scenario, seed, lines[-1] if lines else f"exit {result.returncode}")
    try:
        metrics = evaluate_run(run_dir).as_dict()
    except ValueError as error:
        # Counted like a tracker failure: a run the scorer cannot read is not dropped.
        return FailedRun(scenario, seed, f"scoring: {error}")
    timing = json.loads((run_dir / "timing.json").read_text())
    return record_from(scenario, seed, metrics, timing)


def _estimate(values: Iterable[float | None]) -> dict | None:
    """Mean and standard error over the values present; ``None`` when none are."""
    present = [v for v in values if v is not None]
    if not present:
        return None
    if len(present) == 1:
        return {"mean": present[0], "se": None, "n": 1}
    mean, se = mean_and_standard_error(present)
    return {"mean": mean, "se": se, "n": len(present)}


MEASURED_FIELDS = (
    "position_rmse_m",
    "velocity_rmse_mps",
    "measurement_rmse_m",
    "improvement",
    "mean_continuity",
    "identity_switches",
    "mean_time_to_confirm_s",
    "correctly_associated",
    "false_alarms_associated",
    "cycle_mean_us",
    "cycle_p95_us",
    "core_share",
)


def summarise(records: Sequence[RunRecord], failures: Sequence[FailedRun] = ()) -> dict:
    """Per scenario, in the order of :data:`SCENARIOS`: mean and s.e. of every figure,
    and counts for the ones that are counts."""
    summary: dict = {}
    names = [s for s in SCENARIOS if any(r.scenario == s for r in records)]
    names += sorted({r.scenario for r in records} - set(names))
    for name in names:
        runs = [r for r in records if r.scenario == name]
        block = {field: _estimate(getattr(r, field) for r in runs) for field in MEASURED_FIELDS}
        block |= {
            "seeds": len(runs),
            "failed": sum(1 for f in failures if f.scenario == name),
            "targets": runs[0].targets,
            "sys_006_passed": sum(r.meets_sys_006 for r in runs),
            "false_tracks": sum(r.false_tracks for r in runs),
            "runs_with_a_second_track": sum(r.redundant_tracks > 0 for r in runs),
            "min_scored_scan_fraction": min(r.scored_scan_fraction for r in runs),
            "missed_targets": sum(r.missed_targets for r in runs),
            "target_runs": sum(r.targets for r in runs),
            # SYS-007 bounds every cycle, so its evidence is the worst one seen in any
            # run, not an average of each run's worst.
            "worst_cycle_us": max(r.cycle_max_us for r in runs),
        }
        summary[name] = block
    return summary


def _cell(estimate: dict | None, digits: int, scale: float = 1.0, unit: str = "") -> str:
    if estimate is None:
        return "—"
    mean = f"{estimate['mean'] * scale:.{digits}f}"
    if estimate["se"] is None:
        return f"{mean}{unit}"
    return f"{mean} ± {estimate['se'] * scale:.{digits}f}{unit}"


def format_markdown(summary: dict, seeds: Sequence[int], platform: str) -> str:
    """The three tables the docs quote: accuracy, tracking, timing."""
    span = f"seeds {seeds[0]}–{seeds[-1]}" if len(seeds) > 1 else f"seed {seeds[0]}"
    lines = [
        f"Mean ± standard error over {span} ({len(seeds)} per scenario).",
        "",
        "| Scenario | Targets | Measurement RMSE | Position RMSE | Improvement "
        "| Velocity RMSE | SYS-006 passed | Runs with a second track | Least scored |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for name, b in summary.items():
        lines.append(
            f"| {name} | {b['targets']} | {_cell(b['measurement_rmse_m'], 2, unit=' m')} "
            f"| {_cell(b['position_rmse_m'], 2, unit=' m')} | {_cell(b['improvement'], 2)}× "
            f"| {_cell(b['velocity_rmse_mps'], 2, unit=' m/s')} "
            f"| {b['sys_006_passed']} / {b['seeds']} "
            f"| {b['runs_with_a_second_track']} / {b['seeds']} "
            f"| {100 * b['min_scored_scan_fraction']:.0f}% |"
        )
    lines += [
        "",
        "| Scenario | Continuity | Identity switches | False tracks | Missed targets "
        "| Time to confirm | Correctly associated | False alarms associated |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for name, b in summary.items():
        lines.append(
            f"| {name} | {_cell(b['mean_continuity'], 4)} "
            f"| {_cell(b['identity_switches'], 2)} | {b['false_tracks']} in {b['seeds']} runs "
            f"| {b['missed_targets']} of {b['target_runs']} "
            f"| {_cell(b['mean_time_to_confirm_s'], 3, unit=' s')} "
            f"| {_cell(b['correctly_associated'], 2, scale=100, unit='%')} "
            f"| {_cell(b['false_alarms_associated'], 3, scale=100, unit='%')} |"
        )
    lines += [
        "",
        f"Timing, {platform}: varies from run to run, and is quoted for this platform only.",
        "",
        "| Scenario | Cycle time, mean | Cycle time, p95 | Worst cycle, any seed "
        "| Share of one core in real time |",
        "|---|---|---|---|---|",
    ]
    for name, b in summary.items():
        lines.append(
            f"| {name} | {_cell(b['cycle_mean_us'], 1, unit=' us')} "
            f"| {_cell(b['cycle_p95_us'], 1, unit=' us')} "
            f"| {b['worst_cycle_us']:.0f} us "
            f"| {_cell(b['core_share'], 3, scale=100, unit='%')} |"
        )
    failed = sum(b["failed"] for b in summary.values())
    lines += ["", f"Failed runs: {failed}."]
    return "\n".join(lines)


# The reference palette's categorical slot 1, and its inks.
SERIES_COLOUR = "#257de0"
PRIMARY_INK = "#191919"
SECONDARY_INK = "#666666"
GRID = "#e7e7e7"
BASELINE = "#c4c4c4"


def plot_improvement(records: Sequence[RunRecord], seeds: Sequence[int], output: Path) -> Path:
    """One row per scenario, one dot per seed at measurement RMSE ÷ tracker RMSE.

    Section 17 asks for graphs that show why filtering improves on the measurements;
    across every scenario and seed, this is that graph. A dot right of 1x is a run in
    which the tracker beat its own raw measurements by that factor. Runs in which a
    target gained a second track are hollow, because their accuracy covers only the
    scored track's share of the run, and drawn as open diamonds: a shape, not only a
    fill, because overlapping filled dots with their surface rings can look hollow.
    """
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    names = [s for s in SCENARIOS if any(r.scenario == s for r in records)]
    jitter = np.random.default_rng(0).uniform(-0.18, 0.18, size=len(records))
    fig, ax = plt.subplots(figsize=(9.0, 4.6))
    for index, name in enumerate(names):
        y = len(names) - 1 - index
        runs = [r for r in records if r.scenario == name]
        for run, dy in zip(runs, jitter, strict=False):
            if run.redundant_tracks > 0:
                ax.scatter(run.improvement, y + dy, s=60, marker="D", facecolors="white",
                           edgecolors=PRIMARY_INK, linewidths=1.5, zorder=5)  # fmt: skip
            else:
                ax.scatter(run.improvement, y + dy, s=30, color=SERIES_COLOUR,
                           edgecolors="white", linewidths=1.0, zorder=3)  # fmt: skip
        mean, se = mean_and_standard_error([r.improvement for r in runs])
        ax.plot([mean, mean], [y - 0.3, y + 0.3], color=PRIMARY_INK, linewidth=2.0, zorder=4)
        ax.text(
            1.01, y, f"{mean:.2f} ± {se:.2f}×", va="center", color=PRIMARY_INK, fontsize=9,
            transform=ax.get_yaxis_transform(),
        )  # fmt: skip
    ax.axvline(1.0, color=SECONDARY_INK, linestyle=(0, (6, 4)), linewidth=1.5, zorder=2)
    ax.text(1.08, -0.5, "no better than one measurement", color=SECONDARY_INK, fontsize=8)
    ax.set_yticks(range(len(names)), list(reversed(names)), color=PRIMARY_INK)
    ax.set_xlim(0.0, math.ceil(max(r.improvement for r in records)) + 0.5)
    ax.set_ylim(-0.6, len(names) - 0.2)
    ax.set_xlabel(
        "position RMSE of the raw measurements ÷ position RMSE of the tracker, same run",
        color=SECONDARY_INK,
    )
    ax.tick_params(colors=SECONDARY_INK, length=0)
    ax.grid(axis="x", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color(BASELINE)
    handles = [
        plt.Line2D([], [], marker="o", linestyle="none", markersize=6,
                   markerfacecolor=SERIES_COLOUR, markeredgecolor="white", label="one seed"),
        plt.Line2D([], [], marker="D", linestyle="none", markersize=6, markerfacecolor="white",
                   markeredgecolor=PRIMARY_INK, markeredgewidth=1.5,
                   label="target gained a second track: accuracy covers part of the run"),
        plt.Line2D([], [], color=PRIMARY_INK, linewidth=2.0, label="mean (± s.e. at right)"),
    ]  # fmt: skip
    ax.legend(
        handles=handles, loc="lower left", bbox_to_anchor=(0.0, 1.0), ncol=3, frameon=False,
        fontsize=8, labelcolor=PRIMARY_INK, handletextpad=0.3, columnspacing=1.2,
    )  # fmt: skip
    fig.suptitle(
        f"How much the tracker improves on its measurements: {len(names)} scenarios × "
        f"{len(seeds)} seeds ({seeds[0]}–{seeds[-1]})",
        x=0.01, ha="left", color=PRIMARY_INK, fontsize=11,
    )  # fmt: skip
    fig.text(
        0.01, 0.01,
        "Position RMSE after 5 s settling. Measurements converted from polar to Cartesian, "
        "false alarms excluded. Simulation, so truth is known exactly.",
        color=SECONDARY_INK, fontsize=8,
    )  # fmt: skip
    fig.tight_layout(rect=(0, 0.04, 0.9, 0.93))
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)
    return output


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seeds", type=parse_seeds, default=parse_seeds(DEFAULT_SEEDS))
    parser.add_argument("--scenarios", nargs="+", default=list(SCENARIOS), choices=SCENARIOS)
    parser.add_argument("--tracker", type=Path, default=REPO_ROOT / "build" / "apps" / "tracker")
    parser.add_argument("--work", type=Path, default=REPO_ROOT / "data" / "runs" / "benchmark")
    parser.add_argument("--platform", default="DEV-1", help="who measured the timing")
    parser.add_argument("--out", type=Path, help="write every record and the summary here")
    parser.add_argument("--plot", type=Path, help="write the improvement figure here")
    parser.add_argument(
        "--from", dest="source", type=Path, help="re-report a benchmark.json instead of running"
    )
    args = parser.parse_args(argv)

    records: list[RunRecord] = []
    failures: list[FailedRun] = []
    if args.source:
        document = json.loads(args.source.read_text())
        records = [RunRecord(**r) for r in document["runs"]]
        failures = [FailedRun(**f) for f in document["failed"]]
        args.seeds, args.platform = document["seeds"], document["platform"]
    else:
        if not args.tracker.is_file():
            parser.error(f"no tracker at {args.tracker}; build first")
        for scenario in args.scenarios:
            for seed in args.seeds:
                outcome = run_one(scenario, seed, args.work, args.tracker)
                (failures if isinstance(outcome, FailedRun) else records).append(outcome)
            print(f"  {scenario}: {len(args.seeds)} seeds", file=sys.stderr)

    summary = summarise(records, failures)
    print(format_markdown(summary, args.seeds, args.platform))
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        document = {
            "seeds": args.seeds,
            "platform": args.platform,
            "summary": summary,
            "runs": [dataclasses.asdict(r) for r in records],
            "failed": [dataclasses.asdict(f) for f in failures],
        }
        args.out.write_text(json.dumps(document, indent=2) + "\n")
        print(f"\nwritten: {args.out}")
    if args.plot:
        print(f"written: {plot_improvement(records, args.seeds, args.plot)}")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
