"""The detector's column noise, measured from its own output: no labels needed.

The dataset's labels are drawn by hand and loosely, so scoring a detector's column
against them would measure the labeller as much as the detector. This measures the
detector alone, from how its column jitters from frame to frame.

**Method (variance by differencing).** Let ``u_i = m_i + e_i``: a smooth true column
``m`` plus white noise ``e`` of deviation ``sigma``. The ``k``-th difference of three
or four consecutive frames cancels a locally polynomial ``m`` and leaves a fixed
combination of noise terms:

    d2_i = u_(i-1) - 2 u_i + u_(i+1)                  Var = (1 + 4 + 1) sigma^2 = 6 sigma^2
    d3_i = u_(i-1) - 3 u_i + 3 u_(i+1) - u_(i+2)      Var = (1 + 9 + 9 + 1) sigma^2 = 20 sigma^2

so ``sigma = SD(d_k) / sqrt(C(2k, k))``. ``SD`` is estimated robustly, as
``1.4826 MAD``, because a frame where the detector caught a rotor instead of the
body is an outlier, not noise. **The two orders are a check on each other.** The
second difference cancels a column moving at constant speed; the third also cancels
constant acceleration. So real motion leaks into ``d2`` more than into ``d3``: if they
give the same ``sigma``, motion is not leaking into either, and if ``d2`` gives
more, it is.

What this measures is exactly what the tracker's ``sigma_u`` models: white, per-frame
column noise. A constant offset between the detected column and the drone's true
centre does not show up in a difference, and is not what ``sigma_u`` models either.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from math import comb, sqrt

import numpy as np

MAD_TO_SIGMA = 1.4826


@dataclass(frozen=True)
class DifferenceNoise:
    order: int
    sigma_px: float
    differences: int
    """How many differences the estimate rests on."""


def differences(series: Sequence[float | None], order: int) -> np.ndarray:
    """Every ``order``-th difference over runs of consecutive frames with a column.

    ``None`` marks a frame with no usable detection; no difference spans one.
    """
    if order < 1:
        raise ValueError("order must be at least 1")
    weights = np.array([(-1) ** (order - j) * comb(order, j) for j in range(order + 1)], float)
    out: list[float] = []
    run: list[float] = []
    for value in [*series, None]:
        if value is None:
            if len(run) > order:
                out.extend(np.convolve(np.asarray(run), weights[::-1], mode="valid"))
            run = []
        else:
            run.append(float(value))
    return np.asarray(out)


def robust_sd(values: np.ndarray) -> float:
    return MAD_TO_SIGMA * float(np.median(np.abs(values - np.median(values))))


def difference_noise(
    series_by_clip: Sequence[Sequence[float | None]], order: int
) -> DifferenceNoise:
    """Pool the differences of every clip, then estimate ``sigma`` from them."""
    pooled = np.concatenate([differences(series, order) for series in series_by_clip] or [[]])
    if pooled.size < 10:
        raise ValueError(f"only {pooled.size} differences of order {order}; need at least 10")
    return DifferenceNoise(order, robust_sd(pooled) / sqrt(comb(2 * order, order)), pooled.size)


def bootstrap_by_clip(
    series_by_clip: Sequence[Sequence[float | None]],
    order: int,
    draws: int = 1000,
    seed: int = 0,
) -> tuple[float, float]:
    """Standard error of ``sigma`` by resampling whole clips.

    Clips, not differences, are the independent units: neighbouring differences share
    frames, and frames within a clip share a scene, a distance and a light.
    """
    rng = np.random.default_rng(seed)
    per_clip = [differences(series, order) for series in series_by_clip]
    per_clip = [d for d in per_clip if d.size]
    if len(per_clip) < 2:
        raise ValueError("need at least two clips with differences to bootstrap")
    scale = sqrt(comb(2 * order, order))
    estimates = [
        robust_sd(
            np.concatenate([per_clip[i] for i in rng.integers(0, len(per_clip), len(per_clip))])
        )
        / scale
        for _ in range(draws)
    ]
    return float(np.mean(estimates)), float(np.std(estimates, ddof=1))
