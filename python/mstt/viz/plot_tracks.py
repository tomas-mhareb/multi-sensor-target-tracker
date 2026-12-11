"""Plot a tracker run: truth, measurements, estimate, errors, and NIS.

Three panels, because the three questions are different and no single panel answers
more than one of them:

1. **Trajectory.** Did the filter follow the target? Shows the measurement scatter the
   filter had to work from, which is what makes a smooth estimate meaningful rather
   than merely pretty.
2. **Position error against time.** Is the error settling, drifting, or growing?
   Overlaid with the filter's own one-sigma prediction, so an error that leaves the
   envelope is visible rather than inferred.
3. **NIS against time**, with the 95% bounds. Is the filter honest about its own
   uncertainty, and does it stay honest for the whole run rather than on average?

This is instrumentation, not decoration. Both defects found during V0.2 -- the
degenerate zero-range geometry and the clutter scattered outside the region of
interest -- were found by looking at a plot and not by a failing test.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")

import matplotlib.pyplot as plt  # noqa: E402

from mstt.analysis.metrics import TIME_DECIMALS, load_truth  # noqa: E402
from mstt.io.measurement_jsonl import read_measurements_jsonl  # noqa: E402
from mstt.io.track_jsonl import read_tracks_jsonl  # noqa: E402
from mstt.sensors.geometry import polar_to_cartesian  # noqa: E402
from mstt.tracking.kalman import chi_squared_two_dof_interval  # noqa: E402

TRUTH_COLOUR = "#1b1b1b"
ESTIMATE_COLOUR = "#c23b22"
MEASUREMENT_COLOUR = "#7f9fc4"
BOUND_COLOUR = "#2a7f62"


def plot_tracks(run_dir: Path, output: Path | None = None) -> Path:
    """Render the three-panel diagnostic for a run directory."""
    run_dir = Path(run_dir)
    output = output or (run_dir / "tracks.png")

    estimates = list(read_tracks_jsonl(run_dir / "tracks.jsonl"))
    if not estimates:
        raise ValueError(f"{run_dir}/tracks.jsonl contains no estimates")
    truth = load_truth(run_dir / "truth.csv")

    truth_times = sorted({t_s for _, t_s in truth})
    target_ids = sorted({target_id for target_id, _ in truth})
    truth_xy = np.array([truth[(target_ids[0], t_s)][:2] for t_s in truth_times])

    measurements_xy = np.array(
        [
            polar_to_cartesian(m.values["range_m"], m.values["bearing_rad"])
            for m in read_measurements_jsonl(run_dir / "measurements.jsonl")
        ]
    )

    times = np.array([e.t_s for e in estimates])
    states = np.array([e.state for e in estimates])
    # Matched to truth at the same resolution both files are written at, so the join is
    # exact rather than approximately right.
    matched_truth = np.array([truth[(target_ids[0], round(t_s, TIME_DECIMALS))] for t_s in times])
    position_error_m = np.linalg.norm(states[:, :2] - matched_truth[:, :2], axis=1)

    # The filter's own prediction of its position error, as one sigma. Taken as the
    # trace of the position block rather than a single axis: that is the expected
    # squared distance, which is what position_error_m measures.
    predicted_sigma_m = np.array(
        [np.sqrt(e.covariance[0, 0] + e.covariance[1, 1]) for e in estimates]
    )

    update_mask = np.array([e.is_update for e in estimates])
    nis = np.array([e.nis for e in estimates])
    lower, upper = chi_squared_two_dof_interval(0.95)

    fig, axes = plt.subplots(3, 1, figsize=(10, 13), height_ratios=[2.0, 1.0, 1.0])
    fig.suptitle(f"{run_dir.name} — tracker output", fontsize=14, y=0.995)

    # ------------------------------------------------------------- trajectory
    ax = axes[0]
    if measurements_xy.size:
        ax.scatter(
            measurements_xy[:, 0],
            measurements_xy[:, 1],
            s=9,
            color=MEASUREMENT_COLOUR,
            alpha=0.55,
            label=f"radar measurements ({len(measurements_xy)})",
            zorder=1,
        )
    ax.plot(
        truth_xy[:, 0],
        truth_xy[:, 1],
        color=TRUTH_COLOUR,
        linewidth=1.6,
        label="ground truth",
        zorder=3,
    )
    ax.plot(
        states[:, 0],
        states[:, 1],
        color=ESTIMATE_COLOUR,
        linewidth=1.4,
        label="filter estimate",
        zorder=4,
    )
    ax.scatter([0.0], [0.0], marker="^", s=90, color="#333333", label="radar", zorder=5)
    ax.set_xlabel("x — East (m)")
    ax.set_ylabel("y — North (m)")
    # Equal aspect, always. On unequal axes a circular uncertainty looks elliptical and
    # a diagonal track looks like it curves, which is exactly the kind of false
    # impression a diagnostic plot must not create.
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(alpha=0.25)
    ax.legend(loc="upper left", fontsize=9)
    # The radar sits 450 m off the track, so the full view is dominated by empty space
    # and the measurement scatter collapses to a line. Keeping the sensor in frame is
    # worth it -- it is what explains the scatter's orientation -- so the detail goes
    # in an inset rather than the full view being cropped.
    _add_zoom_inset(ax, truth_xy, measurements_xy, states[:, :2])

    # ----------------------------------------------------- error against time
    ax = axes[1]
    ax.plot(times, position_error_m, color=ESTIMATE_COLOUR, linewidth=1.0, label="position error")
    ax.plot(
        times,
        predicted_sigma_m,
        color=BOUND_COLOUR,
        linewidth=1.0,
        linestyle="--",
        label="filter's own 1σ prediction",
    )
    ax.set_xlabel("simulation time (s)")
    ax.set_ylabel("position error (m)")
    ax.set_ylim(bottom=0.0)
    ax.grid(alpha=0.25)
    ax.legend(loc="upper right", fontsize=9)

    # ------------------------------------------------------- NIS against time
    ax = axes[2]
    ax.scatter(
        times[update_mask],
        nis[update_mask],
        s=7,
        color=ESTIMATE_COLOUR,
        alpha=0.7,
        label="NIS",
    )
    ax.axhline(upper, color=BOUND_COLOUR, linestyle="--", linewidth=1.0)
    ax.axhline(lower, color=BOUND_COLOUR, linestyle="--", linewidth=1.0, label="95% bounds")
    ax.axhline(2.0, color=TRUTH_COLOUR, linestyle=":", linewidth=1.0, label="expected mean (2)")
    ax.set_xlabel("simulation time (s)")
    ax.set_ylabel("NIS")
    # Log scale: the statistic spans four orders of magnitude, and on a linear axis the
    # lower bound of 0.0506 and everything near it collapse onto the axis.
    ax.set_yscale("log")
    ax.grid(alpha=0.25, which="both")
    ax.legend(loc="upper right", fontsize=9)

    fig.tight_layout()
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=140)
    plt.close(fig)
    return output


def _add_zoom_inset(ax, truth_xy, measurements_xy, estimate_xy, half_width_m: float = 35.0):
    """Inset over a short section at the midpoint of the trajectory.

    Sized so that the radar's cross-range error -- about 7.8 m one sigma at this
    range -- spans a visible fraction of the window. Any wider and the three curves
    overlap into one line, which is the impression a tracking plot must not give.
    """
    centre = truth_xy[len(truth_xy) // 2]
    inset = ax.inset_axes((0.56, 0.06, 0.42, 0.42))

    if measurements_xy.size:
        inset.scatter(
            measurements_xy[:, 0],
            measurements_xy[:, 1],
            s=14,
            color=MEASUREMENT_COLOUR,
            alpha=0.7,
            zorder=1,
        )
    inset.plot(truth_xy[:, 0], truth_xy[:, 1], color=TRUTH_COLOUR, linewidth=1.8, zorder=3)
    inset.plot(estimate_xy[:, 0], estimate_xy[:, 1], color=ESTIMATE_COLOUR, linewidth=1.6, zorder=4)

    inset.set_xlim(centre[0] - half_width_m, centre[0] + half_width_m)
    inset.set_ylim(centre[1] - half_width_m, centre[1] + half_width_m)
    inset.set_aspect("equal")
    inset.set_xticks([])
    inset.set_yticks([])
    inset.set_title(f"{2 * half_width_m:g} m detail", fontsize=8)
    ax.indicate_inset_zoom(inset, edgecolor="#555555", alpha=0.6)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Plot a tracker run: truth, measurements, estimate."
    )
    parser.add_argument("--run", required=True, type=Path, help="Run directory.")
    parser.add_argument("--out", type=Path, default=None, help="Output PNG path.")
    args = parser.parse_args(argv)

    written = plot_tracks(args.run, args.out)
    print(f"wrote {written}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
