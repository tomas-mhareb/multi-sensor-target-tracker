"""A per-frame CFAR detector for small objects against the sky, reporting image columns.

Per frame, with no memory of earlier frames, because the footage it is built for
was filmed by a camera on a pan/tilt mount that follows the target: the background
moves, so background subtraction across frames is the wrong tool.

**Method.** An object against the sky differs from the sky around it. So:

1. Estimate the background with a median filter much wider than any target, so that
   a target cannot become its own background. Computed on a downsampled frame, since
   the sky varies slowly and a 151-pixel median at full size is needlessly slow.
2. Contrast ``c = background - gray`` per pixel. Positive for an object darker than
   the sky, as a drone usually is; its absolute value is used, so a sunlit object is
   found too.
3. **Constant false alarm rate (CFAR)**, as radar does it: each pixel is judged
   against the noise of its own neighbourhood, not the frame's, so a smooth sky has a
   low threshold and textured ground a high one. The local clutter level ``s(x)`` is
   ``sqrt(pi/2)`` times the median, over the same wide window, of ``|c|`` averaged in
   blocks of ``background_downsample`` squared pixels: for Gaussian contrast of
   deviation ``sigma``, ``E|c| = sigma sqrt(2/pi)``, so ``s`` estimates ``sigma``. The
   block averaging smooths the whole-grey-level steps ``|c|`` comes in; the median
   across blocks (an ordered-statistic CFAR) ignores a target filling less than half
   the window. (The first version took ``1.4826 median(|c|)`` of the block averages,
   which is the scale for a median, not a mean: +7% to +20% high, found by a test.) A
   pixel is foreground if ``|c| > max(k s(x), c_min)``; the floor ``c_min`` keeps
   compression artefacts out where the sky is so smooth that ``s`` is near zero.
   The first version used one ``s`` for the whole frame, and on the development
   clips made 21.6 false alarms a frame, nearly all on stubble and branches.
4. Grow the foreground slightly so a drone's body and rotors join into one blob, then
   take connected components, keeping those within an area range.
5. The column of each blob is the contrast-weighted centroid of its *ungrown*
   foreground pixels, ``u = sum |c| (x + 0.5) / sum |c|``: pixel ``x`` spans
   ``[x, x + 1]``, as ``u_px`` is defined in ``docs/conventions.md`` section 6.2.

6. **Clutter blanking.** Each detection carries ``s`` at its position, and one in
   clutter above ``max_clutter`` is not reported. Against trees or ground a drone
   and a twig look alike in one frame, and only motion over several frames could
   separate them, which a per-frame detector does not see. On the development clips,
   reporting everything finds the drone in 89.1% of frames with 11.8 false alarms a
   frame; at the default 2.5 grey levels, 58.0% with 0.59. So the detector's claim is
   limited to targets against sky, and the trade-off is measured as a curve over
   ``max_clutter`` (``mstt.cv.score``) rather than hidden in one setting.

Defaults were chosen on the development clips (001-057) only, ``max_clutter`` by the
rule in ``mstt.cv.score``. The held-out clips (058-114) are scored once, with the
defaults frozen.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class DetectorConfig:
    background_kernel_px: int = 151
    """Median window at full resolution. Must exceed twice the largest target."""
    background_downsample: int = 4
    threshold_sigma: float = 6.0
    """``k``: how many robust noise deviations a foreground pixel must stand out by."""
    min_contrast: float = 8.0
    """``c_min``, in grey levels (0-255)."""
    grow_px: int = 2
    min_area_px: int = 4
    """Foreground pixels in a blob before growth; fewer is treated as noise."""
    max_area_px: int = 20000
    max_clutter: float | None = 2.5
    """Grey levels, chosen on the development clips by the false-alarm rule in
    ``mstt.cv.score``. A detection where the local clutter exceeds this is not reported;
    None reports every detection, with its clutter level, for sweeping the curve."""

    def __post_init__(self) -> None:
        if self.background_downsample < 1:
            raise ValueError("background_downsample must be at least 1")
        if self.background_kernel_px < 3 * self.background_downsample:
            raise ValueError("background_kernel_px is too small for the downsampling")
        if not self.threshold_sigma > 0 or not self.min_contrast >= 0:
            raise ValueError("threshold_sigma must be positive and min_contrast non-negative")
        if not 0 < self.min_area_px <= self.max_area_px:
            raise ValueError("need 0 < min_area_px <= max_area_px")
        if self.grow_px < 0:
            raise ValueError("grow_px must be non-negative")
        if self.max_clutter is not None and not self.max_clutter >= 0:
            raise ValueError("max_clutter must be non-negative, or None")


@dataclass(frozen=True)
class Detection:
    """One blob. ``u_px`` is what a camera row reports; the rest is for scoring."""

    u_px: float
    v_px: float
    area_px: int
    """Foreground pixels before growth."""
    peak_contrast: float
    clutter: float
    """The local clutter level ``s`` at the detection, grey levels."""


def _odd(n: int) -> int:
    return n if n % 2 == 1 else n + 1


CLUTTER_STEPS_PER_LEVEL = 4.0
"""The local median runs on uint8 (OpenCV's large-window median needs it), so |c| is
scaled by this before rounding: the clutter level resolves a quarter grey level, and
saturates at 255 / 4 = 63.75, far above any threshold in use."""


def _wide_median(image: np.ndarray, config: DetectorConfig) -> np.ndarray:
    """A median over the background window, computed downsampled, returned full size."""
    import cv2

    factor = config.background_downsample
    height, width = image.shape
    small = cv2.resize(
        image, (max(1, width // factor), max(1, height // factor)), interpolation=cv2.INTER_AREA
    )
    # The window may not exceed the image: clamp to the largest odd size that fits.
    largest = min(small.shape) if min(small.shape) % 2 == 1 else min(small.shape) - 1
    kernel = min(_odd(max(3, config.background_kernel_px // factor)), largest)
    median = cv2.medianBlur(small, kernel) if kernel >= 3 else small
    return cv2.resize(median, (width, height), interpolation=cv2.INTER_LINEAR)


def contrast_image(gray: np.ndarray, config: DetectorConfig) -> np.ndarray:
    """``background - gray`` as float32, the background a wide median of ``gray``."""
    return _wide_median(gray, config).astype(np.float32) - gray.astype(np.float32)


MEAN_ABSOLUTE_TO_SIGMA = float(np.sqrt(np.pi / 2.0))
"""``sigma / E|c|`` for Gaussian ``c``."""


def clutter_image(magnitude: np.ndarray, config: DetectorConfig) -> np.ndarray:
    """Local clutter ``s``, grey levels: see step 3 of the module docstring."""
    scaled = np.clip(np.rint(magnitude * CLUTTER_STEPS_PER_LEVEL), 0, 255).astype(np.uint8)
    median = _wide_median(scaled, config).astype(np.float32) / CLUTTER_STEPS_PER_LEVEL
    return MEAN_ABSOLUTE_TO_SIGMA * median


def detect(frame: np.ndarray, config: DetectorConfig | None = None) -> list[Detection]:
    """Every blob that stands out from the sky in one frame, ordered by column.

    Args:
        frame: BGR ``uint8`` as OpenCV decodes it, or already ``uint8`` grey.
    """
    import cv2

    config = config or DetectorConfig()
    if frame.dtype != np.uint8:
        raise ValueError(f"expected a uint8 frame, got {frame.dtype}")
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame

    contrast = contrast_image(gray, config)
    magnitude = np.abs(contrast)
    clutter = clutter_image(magnitude, config)
    foreground = magnitude > np.maximum(config.threshold_sigma * clutter, config.min_contrast)

    grown = foreground.astype(np.uint8)
    if config.grow_px > 0:
        size = 2 * config.grow_px + 1
        grown = cv2.dilate(grown, np.ones((size, size), np.uint8))
    count, components = cv2.connectedComponents(grown, connectivity=8)

    detections = []
    for label in range(1, count):
        member = (components == label) & foreground
        area = int(member.sum())
        if not config.min_area_px <= area <= config.max_area_px:
            continue
        rows, cols = np.nonzero(member)
        weights = magnitude[rows, cols].astype(np.float64)
        total = weights.sum()
        u = float((weights * (cols + 0.5)).sum() / total)
        v = float((weights * (rows + 0.5)).sum() / total)
        level = float(clutter[min(int(v), clutter.shape[0] - 1), min(int(u), clutter.shape[1] - 1)])
        if config.max_clutter is not None and level > config.max_clutter:
            continue
        detections.append(
            Detection(
                u_px=u, v_px=v, area_px=area, peak_contrast=float(weights.max()), clutter=level
            )
        )
    return sorted(detections, key=lambda detection: detection.u_px)
