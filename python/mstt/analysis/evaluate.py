"""CLI: score a tracker run and write metrics.json.

    python -m mstt.analysis.evaluate --run data/runs/G_single_clean

Reads truth.csv and tracks.jsonl from the run directory and writes metrics.json
beside them, so every figure quoted in docs/test-results.md has a file it came from.

Exits non-zero when SYS-006 fails. A metrics script that always succeeds is a report
generator, not a check, and a filter whose uncertainties are dishonest is a defect
even when its RMSE looks acceptable.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from mstt.analysis.metrics import DEFAULT_SETTLING_S, RunMetrics, evaluate_run


def format_report(metrics: RunMetrics) -> str:
    lines = [
        f"scenario        : {metrics.scenario_name}",
        f"estimates       : {metrics.estimate_count} "
        f"({metrics.update_count} updates, {metrics.track_count} track)",
        "",
        "accuracy (SYS-005)",
        f"  measurements  : position RMSE {metrics.baseline.position_rmse_m:.4f} m, "
        f"max {metrics.baseline.position_max_error_m:.4f} m "
        f"({metrics.baseline.samples} unfiltered)",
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
        "consistency (SYS-006)",
        f"  mean NIS      : {metrics.consistency.mean_nis:.4f} "
        f"(expected {metrics.consistency.expected_mean_nis:.1f}, "
        f"s.e. {metrics.consistency.mean_nis_standard_error:.4f}, "
        f"{metrics.consistency.mean_nis_deviation_se:+.2f} s.e.)",
        f"  inside {metrics.consistency.confidence:.0%}   : "
        f"{metrics.consistency.fraction_inside_interval:.4f} of "
        f"{metrics.consistency.samples} samples "
        f"({metrics.consistency.fraction_deviation_se:+.2f} s.e.), interval "
        f"[{metrics.consistency.interval[0]:.4f}, {metrics.consistency.interval[1]:.4f}]",
        f"  SYS-006       : {'PASS' if metrics.consistency.meets_sys_006 else 'FAIL'} "
        "(threshold 90% inside)",
    ]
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
    args = parser.parse_args(argv)

    metrics = evaluate_run(args.run, settling_s=args.settling_s)
    out_path = args.out or (args.run / "metrics.json")
    out_path.write_text(json.dumps(metrics.as_dict(), indent=2, sort_keys=True) + "\n")

    print(format_report(metrics))
    print(f"\nwritten         : {out_path}")

    return 0 if metrics.consistency.meets_sys_006 else 1


if __name__ == "__main__":
    raise SystemExit(main())
