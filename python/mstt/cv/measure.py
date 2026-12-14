"""Turn a recorded clip into camera rows: the detector's output in the tracker's schema.

Each detection becomes one row of ``docs/conventions.md`` section 6.2: a pixel column
``u_px`` and its variance, nothing else, exactly as the simulated camera writes them.
The rows are a **demonstration of the interface**, not tracker input: the footage
has no radar to start a track (ADR-023), and the camera's pose and pan angle are not
recorded, so a column cannot be placed in the world (ADR-003, amended; ADR-025).

The variance is the column noise measured on this footage, not an assumption.
"""

from __future__ import annotations

import argparse
import sys
from collections.abc import Iterable, Iterator, Sequence
from pathlib import Path

import numpy as np

from mstt.cv.detector import Detection, DetectorConfig, detect
from mstt.cv.video import frame_rate, iter_frames
from mstt.io.measurement_jsonl import write_measurements_jsonl
from mstt.sensors.measurement import Measurement

MEASURED_SIGMA_U_PX = 0.28
"""The detector's column noise at its default settings, by second differences:
0.279 ± 0.022 px on the development clips and 0.284 ± 0.016 px on the held-out ones
(``mstt.cv.score``; ``docs/test-results.md``, V0.10). White, frame-to-frame noise
only -- what a tracker's ``sigma_u`` models -- so a lower bound on the error against
the drone's true centre."""

SENSOR_TYPE = "camera"
FRAME = "image"


def rows(
    detections_by_frame: Iterable[Sequence[Detection]],
    fps: float,
    sensor_id: str = "camera_0",
    sigma_u_px: float = MEASURED_SIGMA_U_PX,
    first_meas_id: int = 0,
) -> Iterator[Measurement]:
    """One camera row per detection, at ``t_s = frame / fps``, in column order."""
    if not fps > 0:
        raise ValueError(f"frame rate must be positive, got {fps}")
    if not sigma_u_px > 0:
        raise ValueError(f"sigma_u_px must be positive, got {sigma_u_px}")
    covariance = np.array([[sigma_u_px**2]])
    meas_id = first_meas_id
    for frame, detections in enumerate(detections_by_frame):
        for detection in detections:
            yield Measurement(
                meas_id=meas_id,
                t_s=frame / fps,
                sensor_id=sensor_id,
                sensor_type=SENSOR_TYPE,
                frame=FRAME,
                values={"u_px": detection.u_px},
                covariance=covariance,
            )
            meas_id += 1


def measure_clip(video: Path, out: Path, config: DetectorConfig | None = None) -> int:
    """Detect in every frame of ``video`` and write the rows to ``out``. Returns the count."""
    config = config or DetectorConfig()
    detections = (detect(frame, config) for frame in iter_frames(video))
    return write_measurements_jsonl(out, rows(detections, frame_rate(video)))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--video", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True, help="measurements.jsonl to write")
    args = parser.parse_args(argv)
    written = measure_clip(args.video, args.out)
    print(f"wrote {written} camera rows to {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
