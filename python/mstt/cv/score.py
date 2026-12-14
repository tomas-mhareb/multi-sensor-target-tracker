"""Score the sky detector on the recorded clips: detection, false alarms, column noise.

**Two sets, fixed before any scoring.** Development: clips 001-057, used to choose the
detector's settings. Test: clips 058-114, scored once with those settings frozen.
The split is by block, not alternate clips, because neighbouring clips were filmed in
the same scene and would leak it.

**Operating point, by a rule written before the test set was scored:** the loosest
``max_clutter`` at which the development clips average at most one false alarm a
frame. Every other point is still reported, as a curve.

**What counts.**

- A labelled frame is *detected* if any detection's centroid lies inside the drone's
  box. The boxes are loose, so this asks only whether the detector is on the drone.
- A *false alarm* is any detection not inside the box, in any frame.
- Clips with no box in any frame are not scored: a drone may be in view unlabelled,
  and its detections would count as false alarms.
- Column noise ``sigma_u`` comes from ``mstt.cv.noise``: from frames with exactly one
  detection inside the box, never from the box's own column.

Usage::

    python -m mstt.cv.score --set dev
    python -m mstt.cv.score --set test
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from collections.abc import Iterable
from dataclasses import asdict, dataclass
from pathlib import Path

from mstt.cv.detector import DetectorConfig, detect
from mstt.cv.labels import Box, read_labels_csv
from mstt.cv.noise import bootstrap_by_clip, difference_noise
from mstt.cv.video import iter_frames

SETS = {"dev": range(1, 58), "test": range(58, 115)}
FALSE_ALARM_BUDGET_PER_FRAME = 1.0
DEFAULT_SWEEP = (0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 15.0, None)


@dataclass(frozen=True)
class Hit:
    u_px: float
    v_px: float
    clutter: float
    on_drone: bool


@dataclass(frozen=True)
class FrameRecord:
    labelled: bool
    hits: tuple[Hit, ...]


def clip_name(number: int) -> str:
    return f"V_DRONE_{number:03d}"


def run_clip(video: Path, labels: list[Box | None], config: DetectorConfig) -> list[FrameRecord]:
    """Detect in every frame, keeping every detection with its clutter level."""
    if config.max_clutter is not None:
        raise ValueError("run with max_clutter=None; the curve applies the limit afterwards")
    records = []
    for frame, box in zip(iter_frames(video), labels, strict=True):
        hits = tuple(
            Hit(d.u_px, d.v_px, d.clutter, box is not None and box.contains(d.u_px, d.v_px))
            for d in detect(frame, config)
        )
        records.append(FrameRecord(box is not None, hits))
    return records


def run_set(
    numbers: Iterable[int], footage: Path, config: DetectorConfig
) -> dict[str, list[FrameRecord]]:
    out = {}
    for number in numbers:
        name = clip_name(number)
        labels = read_labels_csv(footage / "labels" / f"{name}.csv")
        if not any(labels):
            continue  # unscorable: see the module docstring
        out[name] = run_clip(footage / "Video_V" / f"{name}.mp4", labels, config)
    return out


def save(records: dict[str, list[FrameRecord]], path: Path) -> None:
    path.write_text(
        json.dumps({name: [asdict(r) for r in frames] for name, frames in records.items()})
    )


def load(path: Path) -> dict[str, list[FrameRecord]]:
    raw = json.loads(path.read_text())
    return {
        name: [FrameRecord(r["labelled"], tuple(Hit(**h) for h in r["hits"])) for r in frames]
        for name, frames in raw.items()
    }


def _kept(hit: Hit, max_clutter: float | None) -> bool:
    return max_clutter is None or hit.clutter <= max_clutter


def operating_point(records: dict[str, list[FrameRecord]], max_clutter: float | None) -> dict:
    frames = labelled = detected = false_alarms = 0
    for clip in records.values():
        for record in clip:
            kept = [h for h in record.hits if _kept(h, max_clutter)]
            frames += 1
            false_alarms += sum(not h.on_drone for h in kept)
            if record.labelled:
                labelled += 1
                detected += any(h.on_drone for h in kept)
    return {
        "max_clutter": max_clutter,
        "frames": frames,
        "labelled_frames": labelled,
        "detection_rate": detected / labelled,
        "false_alarms_per_frame": false_alarms / frames,
    }


def choose_operating_point(curve: list[dict]) -> float | None:
    """The loosest limit within the false-alarm budget (the rule in the docstring)."""
    within = [p for p in curve if p["false_alarms_per_frame"] <= FALSE_ALARM_BUDGET_PER_FRAME]
    if not within:
        raise ValueError("no point on the curve is within the false-alarm budget")
    return max(within, key=lambda p: p["detection_rate"])["max_clutter"]


def column_series(records: dict[str, list[FrameRecord]], max_clutter: float | None) -> list[list]:
    """Per clip, the column of the single on-drone detection per frame, else None."""
    series = []
    for clip in records.values():
        column: list[float | None] = []
        for record in clip:
            on = [h for h in record.hits if h.on_drone and _kept(h, max_clutter)]
            column.append(on[0].u_px if len(on) == 1 else None)
        series.append(column)
    return series


def column_noise(records: dict[str, list[FrameRecord]], max_clutter: float | None) -> dict:
    series = column_series(records, max_clutter)
    out = {}
    for order in (2, 3):
        estimate = difference_noise(series, order)
        _, standard_error = bootstrap_by_clip(series, order)
        out[f"order_{order}"] = {
            "sigma_px": estimate.sigma_px,
            "standard_error_px": standard_error,
            "differences": estimate.differences,
        }
    return out


def _curve(records: dict[str, list[FrameRecord]]) -> list[dict]:
    return [operating_point(records, limit) for limit in DEFAULT_SWEEP]


def _print_curve(name: str, records: dict[str, list[FrameRecord]], curve: list[dict]) -> None:
    first = curve[0]
    frames, labelled = first["frames"], first["labelled_frames"]
    print(f"{name}: {len(records)} clips, {frames} frames, {labelled} labelled")
    print("  max_clutter   detected   false alarms / frame")
    for point in curve:
        limit = "none" if point["max_clutter"] is None else f"{point['max_clutter']:.1f}"
        rate, false_alarms = point["detection_rate"], point["false_alarms_per_frame"]
        print(f"  {limit:>11}   {rate:8.1%}   {false_alarms:8.2f}")


def _records(name: str, footage: Path) -> dict[str, list[FrameRecord]]:
    """Detections for a set, from the cache if it exists, else by running the detector."""
    cache = footage / f"detections_{name}.json"
    if cache.is_file():
        return load(cache)
    start = time.perf_counter()
    records = run_set(SETS[name], footage, DetectorConfig(max_clutter=None))
    elapsed = time.perf_counter() - start
    save(records, cache)
    frames = sum(len(clip) for clip in records.values())
    print(f"detected {frames} frames in {elapsed:.0f} s, {1000 * elapsed / frames:.1f} ms a frame")
    return records


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--set", choices=sorted(SETS), required=True)
    parser.add_argument("--footage", type=Path, default=Path("data/video/svanstrom"))
    parser.add_argument(
        "--max-clutter", type=float, default=None, help="default: chosen on dev, by the rule"
    )
    parser.add_argument("--out", type=Path, default=None, help="write the results as JSON")
    args = parser.parse_args(argv)

    records = _records(args.set, args.footage)
    curve = _curve(records)
    _print_curve(args.set, records, curve)

    chosen = args.max_clutter
    if chosen is None:
        dev_curve = curve if args.set == "dev" else _curve(_records("dev", args.footage))
        chosen = choose_operating_point(dev_curve)
    noise = column_noise(records, chosen)
    print(f"operating point: max_clutter = {chosen}")
    for order, result in noise.items():
        sigma, error, count = result["sigma_px"], result["standard_error_px"], result["differences"]
        label = order.replace("_", " ")
        print(f"  sigma_u, {label}: {sigma:.3f} ± {error:.3f} px, {count} differences")

    if args.out:
        results = {"set": args.set, "clips": len(records), "curve": curve}
        results |= {"max_clutter": chosen, "column_noise": noise}
        args.out.write_text(json.dumps(results, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
