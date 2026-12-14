"""CLI: score a tracker run and write metrics.json.

    python -m mstt.analysis.evaluate --run data/runs/G_single_clean

Reads truth.csv and tracks.jsonl from the run directory and writes metrics.json
beside them, so every figure quoted in docs/test-results.md has a file it came from.

Exits non-zero when SYS-006 fails. A metrics script that always succeeds is a report
generator, not a check, and a filter whose uncertainties are dishonest is a defect
even when its RMSE looks acceptable.

SYS-014 (estimation consistency, NEES) is reported but does **not** fail the run by
default, because at V0.4 it is a known-open requirement: a single-model filter cannot
meet it on a manoeuvring target, and the measurement proving that is the V0.4 result.
A check that fails on every run is a check that gets ignored, which is worse than one
that is tracked. ``--require-sys-014`` enforces it, and becomes the default once a
filter exists that can pass -- the interacting-multiple-model work of a later version.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from mstt.analysis.metrics import (
    DEFAULT_SETTLING_S,
    MIN_SAMPLES_FOR_NORMAL_APPROXIMATION,
    RunMetrics,
    evaluate_run,
)


def _continuity_lines(metrics: RunMetrics) -> list[str]:
    """SYS-012's block. Worst target named, since a mean over ten targets can hide one
    that changed identity five times."""
    continuity = metrics.continuity
    worst = min(continuity.targets, key=lambda t: (t.continuity, t.target_id))
    targets = len(continuity.targets)
    plural = "target" if targets == 1 else "targets"
    return [
        "continuity (SYS-012) — from the evaluation key, so simulation only",
        f"  switches      : {continuity.identity_switches} identity switches across "
        f"{targets} {plural}",
        f"  continuity    : {worst.continuity:.4f} worst (target {worst.target_id}), "
        f"{continuity.mean_continuity:.4f} mean — share of a target's detections held "
        "by one identity",
        f"  covered       : {continuity.min_coverage:.4f} worst — share of a target's "
        "detections taken by a confirmed track",
        f"  false tracks  : {continuity.false_tracks} of {len(continuity.tracks)} "
        "confirmed, fed mostly by clutter",
        f"  redundant     : {continuity.redundant_tracks}, a second identity on a real target",
    ]


def _association_lines(metrics: RunMetrics) -> list[str]:
    """Section 17's latency, missed targets and association rates (V1.0)."""
    a = metrics.association
    if a.mean_time_to_confirm_s is None:
        latency = "none: no target was ever confirmed by its own track"
    else:
        latency = (
            f"{a.mean_time_to_confirm_s:.2f} s mean, {a.max_time_to_confirm_s:.2f} s worst "
            "— first detection to its own confirmed track"
        )
    if a.false_alarms_associated_fraction is None:
        clutter = "no false alarms in this run"
    else:
        clutter = (
            f"{a.false_alarms_associated_fraction:.2%} of {a.false_alarms} taken by a "
            "confirmed track"
        )
    return [
        "association (section 17) — from the evaluation key, so simulation only",
        f"  to confirm    : {latency}",
        f"  missed        : {a.missed_targets} of {len(a.targets)} targets never confirmed "
        "by their own track",
        f"  associated    : {a.associated_fraction:.2%} of {a.detections} target detections "
        f"by a confirmed track, {a.correctly_associated_fraction:.2%} by the right one",
        f"  false alarms  : {clutter}",
    ]


def _consistency_lines(block, label: str = "") -> list[str]:
    prefix = f"  {label}" if label else ""
    indent = "    " if label else "  "
    lines = [prefix] if label else []
    lines += [
        f"{indent}mean NIS      : {block.mean_nis:.4f} "
        f"(expected {block.expected_mean_nis:.4f}, "
        f"s.e. {block.mean_nis_standard_error:.4f}, "
        f"{block.mean_nis_deviation_se:+.2f} s.e.)",
        f"{indent}inside {block.confidence:.0%}   : "
        f"{block.fraction_inside_interval:.4f} of {block.samples} samples "
        f"({block.fraction_deviation_se:+.2f} s.e.), interval "
        f"[{block.interval[0]:.4f}, {block.interval[1]:.4f}]",
    ]
    return lines


def format_report(metrics: RunMetrics) -> str:
    # One sensor prints as every run before V0.9 did. Several print one block each,
    # because their NIS have different degrees of freedom and pooling them measures
    # nothing (see consistency_metrics).
    per_sensor = len(metrics.consistency_by_sensor) > 1
    if per_sensor:
        consistency_lines = []
        for sensor_id, block in metrics.consistency_by_sensor.items():
            consistency_lines += _consistency_lines(
                block, f"{sensor_id} ({block.degrees_of_freedom} dof)"
            )
    else:
        consistency_lines = _consistency_lines(metrics.consistency)
    lines = [
        f"scenario        : {metrics.scenario_name}",
        f"gate / M-N-K    : p = {metrics.tracker_config.gate_probability:g}, "
        f"{metrics.tracker_config.lifecycle_summary}, "
        f"q = {metrics.tracker_config.process_noise_intensity_mps3:g} m^2/s^3",
        f"estimates       : {metrics.estimate_count} ({metrics.update_count} updates)",
        "",
        "tracks (SYS-008)",
        f"  initiated     : {metrics.initiated_track_count}",
        f"  confirmed     : {metrics.confirmed_track_count}",
        f"  scored        : {metrics.track_count} assigned to a target, "
        f"{metrics.unassigned_confirmed_tracks} confirmed with none left",
        f"  coverage      : {metrics.scored_scan_fraction:.2%} of the run's scans have "
        "an estimate from a scored track",
        "",
        *_continuity_lines(metrics),
        "",
        *_association_lines(metrics),
        "",
        "accuracy (SYS-005)",
        f"  measurements  : position RMSE {metrics.baseline.position_rmse_m:.4f} m, "
        f"max {metrics.baseline.position_max_error_m:.4f} m "
        f"({metrics.baseline.samples} unfiltered from a target, "
        f"{metrics.baseline.false_alarms_skipped} false alarms skipped)",
        f"  whole run     : position RMSE {metrics.whole_run.position_rmse_m:.4f} m, "
        f"velocity RMSE {metrics.whole_run.velocity_rmse_mps:.4f} m/s "
        f"({metrics.whole_run.samples} samples)",
        f"  after {metrics.settling_s:g} s    : "
        f"position RMSE {metrics.steady_state.position_rmse_m:.4f} m, "
        f"velocity RMSE {metrics.steady_state.velocity_rmse_mps:.4f} m/s "
        f"({metrics.steady_state.samples} samples)",
        f"  max position  : {metrics.steady_state.position_max_error_m:.4f} m after settling",
        f"  position bias : ({metrics.steady_state.position_bias_m[0]:+.4f}, "
        f"{metrics.steady_state.position_bias_m[1]:+.4f}) m after settling",
        f"  improvement   : {metrics.improvement_factor:.2f}x over a single measurement",
        "",
        "consistency (SYS-006)" + (" — per sensor" if per_sensor else ""),
        *consistency_lines,
        f"  SYS-006       : {'PASS' if metrics.meets_sys_006 else 'FAIL'} "
        "(threshold 90% inside" + (", every sensor)" if per_sensor else ")"),
        "",
        "estimation consistency (SYS-014) — needs truth, so simulation only",
    ]

    for estimation in metrics.estimation:
        lower, upper = estimation.interval_on_the_mean
        lines.append(
            f"  {estimation.phase:<12}: mean NEES {estimation.mean_nees:.4f} "
            f"(expected {estimation.expected_mean_nees:.1f}, "
            f"{estimation.mean_nees_deviation_se:+.2f} s.e.) "
            f"[{lower:.3f}, {upper:.3f}]  {estimation.verdict.upper()} "
            f"({estimation.samples} samples)"
        )
    for phase, samples in metrics.unscored_phases.items():
        lines.append(
            f"  {phase:<12}: NOT SCORED — {samples} samples, "
            f"{MIN_SAMPLES_FOR_NORMAL_APPROXIMATION} needed"
        )

    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Score a tracker run.")
    parser.add_argument("--run", required=True, type=Path, help="Run directory to score.")
    parser.add_argument(
        "--settling-s",
        type=float,
        default=DEFAULT_SETTLING_S,
        help="Seconds excluded from the steady-state figures (default: %(default)s).",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=None,
        help="Where to write metrics.json (default: inside the run directory).",
    )
    parser.add_argument(
        "--require-sys-014",
        action="store_true",
        help=(
            "Also exit non-zero when the estimation-consistency check (NEES) fails. "
            "Off by default: SYS-014 is a known-open requirement at V0.4."
        ),
    )
    args = parser.parse_args(argv)

    metrics = evaluate_run(args.run, settling_s=args.settling_s)
    out_path = args.out or (args.run / "metrics.json")
    out_path.write_text(json.dumps(metrics.as_dict(), indent=2, sort_keys=True) + "\n")

    print(format_report(metrics))
    print(f"\nwritten         : {out_path}")

    failures = []
    if not metrics.meets_sys_006:
        failures.append("SYS-006")
    # A phase too short to score has not passed: it could not be checked.
    sys_014_holds = not metrics.unscored_phases and all(e.is_consistent for e in metrics.estimation)
    if args.require_sys_014 and not sys_014_holds:
        failures.append("SYS-014")

    if failures:
        print(f"\nFAILED: {', '.join(failures)}")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
