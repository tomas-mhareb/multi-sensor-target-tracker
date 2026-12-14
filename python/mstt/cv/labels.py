"""Per-frame drone labels for recorded footage: decoded once, aligned, and checked.

The Svanström Drone Detection Dataset (CC0) labels each clip with a MATLAB
``groundTruth`` object. ``mcos-decoder`` reads it, by recognising each frame's cell
from its size in bytes, and **silently skips a cell of any other size** -- which would
shift every later label onto the wrong frame with nothing to show it. So a clip is
accepted only if the decoded slots have exactly the length this module expects.

**The alignment.** On every visible drone clip the decoder returns ``n_frames + 1``
slots, the first always empty. Frame ``i`` (counted from 0, in decoding order) pairs
with slot ``i + 1``. The counts require it, and on the 3621 frames where the choice
matters the shifted box contains more image structure 2087 times against 1534 (9
standard deviations from even). The test is weak frame by frame because the boxes are
loose, which is why the labels are used only to decide *whether* a detection is on
the drone, never to measure *how precisely* (see ``docs/test-results.md``, V0.10).

**Coordinates.** Boxes are converted to this project's image convention: pixel ``i``
spans ``[i, i + 1]`` and its centre is at ``i + 0.5``, as ``u_px`` is defined in
``docs/conventions.md`` section 6.2. MATLAB places the centre of pixel ``k`` (counted
from 1) at ``k``, so a MATLAB coordinate ``s`` is ``s - 0.5`` here.

Converted labels are written as CSV beside the footage (git-ignored, like the
footage), so nothing downstream -- and nothing in CI -- needs the decoder.
"""

from __future__ import annotations

import argparse
import csv
import sys
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

MATLAB_TO_IMAGE_PX = -0.5
"""Add to a MATLAB spatial coordinate to get this project's continuous pixel one."""


class LabelAlignmentError(ValueError):
    """The decoded labels do not have the shape that makes their alignment certain."""


@dataclass(frozen=True)
class Box:
    """An axis-aligned box in this project's pixel coordinates: left, top, width, height."""

    x: float
    y: float
    w: float
    h: float

    @property
    def centre_u(self) -> float:
        return self.x + self.w / 2.0

    def contains(self, u: float, v: float) -> bool:
        return self.x <= u <= self.x + self.w and self.y <= v <= self.y + self.h


def align_labels(slots: Sequence[tuple | None], n_frames: int) -> list[Box | None]:
    """Turn decoded label slots into one ``Box`` or ``None`` per video frame.

    Args:
        slots: As ``mcos_decoder.load_groundtruth`` returns them: MATLAB ``(x, y, w, h)``
            or ``None`` per slot.
        n_frames: Frames actually decoded from the clip, not the container's estimate.

    Raises:
        LabelAlignmentError: unless there are exactly ``n_frames + 1`` slots and the
            first is empty. Anything else means a cell was skipped or added, and no
            shift could be trusted.
    """
    if len(slots) != n_frames + 1:
        raise LabelAlignmentError(
            f"{len(slots)} label slots for {n_frames} frames; expected {n_frames + 1}"
        )
    if slots[0] is not None:
        raise LabelAlignmentError("the first label slot is not empty, so the shift is unproven")
    return [
        None
        if slot is None
        else Box(slot[0] + MATLAB_TO_IMAGE_PX, slot[1] + MATLAB_TO_IMAGE_PX, slot[2], slot[3])
        for slot in slots[1:]
    ]


def write_labels_csv(path: Path, labels: Sequence[Box | None]) -> None:
    """One row per frame; ``x, y, w, h`` empty where the clip has no box."""
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["frame", "x", "y", "w", "h"])
        for frame, box in enumerate(labels):
            if box is None:
                writer.writerow([frame, "", "", "", ""])
            else:
                writer.writerow([frame, *(repr(value) for value in (box.x, box.y, box.w, box.h))])


def read_labels_csv(path: Path) -> list[Box | None]:
    """Inverse of ``write_labels_csv``. Refuses a gap or reordering in the frame column."""
    labels: list[Box | None] = []
    with path.open(newline="") as f:
        for expected, row in enumerate(csv.DictReader(f)):
            if int(row["frame"]) != expected:
                raise ValueError(f"{path}: frame {row['frame']} where {expected} was expected")
            if row["x"] == "":
                labels.append(None)
            else:
                labels.append(Box(*(float(row[key]) for key in ("x", "y", "w", "h"))))
    return labels


def convert_clip(video: Path, out_dir: Path) -> Path:
    """Decode, align and write one clip's labels. Needs OpenCV and ``mcos-decoder``."""
    from mcos_decoder import load_groundtruth  # only this conversion step needs it

    from mstt.cv.video import count_frames

    slots = load_groundtruth(video.with_name(f"{video.stem}_LABELS.mat"))
    labels = align_labels(slots, count_frames(video))
    out = out_dir / f"{video.stem}.csv"
    write_labels_csv(out, labels)
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Convert the dataset's labels to CSV, once.")
    parser.add_argument("--clips", type=Path, default=Path("data/video/svanstrom/Video_V"))
    parser.add_argument("--out", type=Path, default=Path("data/video/svanstrom/labels"))
    parser.add_argument("--pattern", default="V_DRONE_*.mp4")
    args = parser.parse_args(argv)

    args.out.mkdir(parents=True, exist_ok=True)
    converted, refused = 0, []
    for video in sorted(args.clips.glob(args.pattern)):
        try:
            convert_clip(video, args.out)
            converted += 1
        except LabelAlignmentError as error:
            refused.append(f"{video.name}: {error}")
    print(f"converted {converted} clips to {args.out}")
    for line in refused:
        print(f"refused {line}")
    return 1 if refused else 0


if __name__ == "__main__":
    sys.exit(main())
