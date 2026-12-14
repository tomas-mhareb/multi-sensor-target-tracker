"""Reading frames from a video file. The only place OpenCV's capture API is used."""

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path

import numpy as np


def iter_frames(path: Path) -> Iterator[np.ndarray]:
    """Yield each frame as a BGR ``uint8`` array, in decoding order.

    Raises:
        FileNotFoundError: if the file is missing, rather than OpenCV's silent
            empty capture.
        ValueError: if OpenCV cannot open it as a video.
    """
    import cv2

    if not path.is_file():
        raise FileNotFoundError(path)
    capture = cv2.VideoCapture(str(path))
    if not capture.isOpened():
        raise ValueError(f"OpenCV cannot open {path} as a video")
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                return
            yield frame
    finally:
        capture.release()


def count_frames(path: Path) -> int:
    """Frames actually decoded. The container's own count is an estimate, so not used."""
    return sum(1 for _ in iter_frames(path))


def frame_rate(path: Path) -> float:
    """Frames per second as the container records it.

    Raises:
        ValueError: if the container records none, rather than letting every
            timestamp silently become zero or infinite.
    """
    import cv2

    if not path.is_file():
        raise FileNotFoundError(path)
    capture = cv2.VideoCapture(str(path))
    try:
        fps = float(capture.get(cv2.CAP_PROP_FPS))
    finally:
        capture.release()
    if not fps > 0:
        raise ValueError(f"{path} records no frame rate")
    return fps
