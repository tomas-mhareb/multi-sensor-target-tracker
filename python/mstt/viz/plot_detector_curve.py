"""The sky detector's trade-off: detection rate against false alarms, per clip set.

Reads the JSON ``mstt.cv.score --out`` writes, for the development and held-out
clips, and draws one curve per set over ``max_clutter``, marking the operating point
the development clips chose.

Usage::

    python -m mstt.viz.plot_detector_curve \\
        --dev data/video/svanstrom/score_dev.json \\
        --test data/video/svanstrom/score_test.json \\
        --out docs/figures/v0.10-detector-curve.png
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

# The reference palette's categorical slots 1 and 2, in that order, and its inks.
SERIES = {"dev": "#257de0", "test": "#f47230"}
LABELS = {"dev": "development, clips 001-057", "test": "held out, clips 058-114"}
PRIMARY_INK = "#191919"
SECONDARY_INK = "#666666"
GRID = "#e7e7e7"
SURFACE = "#ffffff"


def plot(results: dict[str, dict], output: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(8.0, 5.0))
    chosen = results["dev"]["max_clutter"]
    for name, result in results.items():
        curve = result["curve"]
        x = [max(p["false_alarms_per_frame"], 1e-3) for p in curve]
        y = [100.0 * p["detection_rate"] for p in curve]
        colour = SERIES[name]
        ax.plot(x, y, color=colour, linewidth=2.0, zorder=2)
        ax.scatter(x, y, s=36, color=colour, edgecolor=SURFACE, linewidth=1.5, zorder=3)
        point = next(p for p in curve if p["max_clutter"] == chosen)
        px, py = point["false_alarms_per_frame"], 100.0 * point["detection_rate"]
        ax.scatter(
            [px], [py], s=110, facecolor="none", edgecolor=PRIMARY_INK, linewidth=1.5, zorder=4
        )
        ax.annotate(
            f"{py:.1f}%, {px:.2f} a frame",
            (px, py),
            xytext=(10, -14 if name == "dev" else 8),
            textcoords="offset points",
            color=PRIMARY_INK,
            fontsize=9,
        )
        ax.annotate(
            "held out" if name == "test" else "development",
            (x[-1], y[-1]),
            xytext=(6, 6) if name == "test" else (8, -4),
            textcoords="offset points",
            color=SECONDARY_INK,
            fontsize=9,
            ha="right" if name == "test" else "left",
        )

    ax.axvline(1.0, color=SECONDARY_INK, linewidth=1.0, linestyle="--", zorder=1)
    ax.text(
        1.06, 3, "budget: one false\nalarm a frame", color=SECONDARY_INK, fontsize=8, va="bottom"
    )
    ax.set_xscale("log")
    ax.set_xlim(5e-3, 40)
    ax.set_ylim(0, 100)
    ax.set_xlabel("false alarms per frame (log scale)", color=SECONDARY_INK)
    ax.set_ylabel("labelled frames with the drone detected, %", color=SECONDARY_INK)
    ax.grid(True, which="major", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=SECONDARY_INK)
    handles = [
        plt.Line2D([], [], color=SERIES[n], linewidth=2.0, marker="o", label=LABELS[n])
        for n in results
    ]
    handles.append(
        plt.Line2D(
            [],
            [],
            color=PRIMARY_INK,
            marker="o",
            markerfacecolor="none",
            linestyle="none",
            markersize=10,
            label=f"max_clutter = {chosen}, chosen on development clips",
        )  # fmt: skip
    )
    ax.legend(handles=handles, loc="upper left", frameon=False, fontsize=9, labelcolor=PRIMARY_INK)
    fig.suptitle(
        "Sky detector on recorded footage: each point is one max_clutter setting",
        x=0.01, ha="left", color=PRIMARY_INK, fontsize=11,
    )  # fmt: skip
    fig.text(
        0.01, 0.01,
        "Svanström Drone Detection Dataset (CC0), 112 visible-light clips. "
        "Detected: a detection inside the drone's labelled box.",
        color=SECONDARY_INK, fontsize=8,
    )  # fmt: skip
    fig.tight_layout(rect=(0, 0.04, 1, 0.95))
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=150)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--dev", type=Path, required=True)
    parser.add_argument("--test", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    results = {"dev": json.loads(args.dev.read_text()), "test": json.loads(args.test.read_text())}
    plot(results, args.out)
    print(f"written: {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
