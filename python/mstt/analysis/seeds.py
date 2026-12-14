"""What every many-seed study needs: a seed list, and a mean with its standard error.

Shared by the fusion study (V0.9) and the benchmark (V1.0), so the two cannot report
uncertainty in different ways.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np


def mean_and_standard_error(values: Sequence[float]) -> tuple[float, float]:
    """Sample mean and its standard error, ``s / sqrt(n)`` with the n - 1 estimator."""
    array = np.asarray(values, dtype=np.float64)
    if array.size < 2:
        raise ValueError("a standard error needs at least two values")
    return float(array.mean()), float(array.std(ddof=1) / math.sqrt(array.size))


def parse_seeds(text: str) -> list[int]:
    """``"1-40"`` or ``"3,7,9"``."""
    if "-" in text:
        first, last = (int(part) for part in text.split("-", 1))
        return list(range(first, last + 1))
    return [int(part) for part in text.split(",")]
