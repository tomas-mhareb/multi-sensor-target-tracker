"""The difference estimator of column noise, on series whose noise is known."""

from __future__ import annotations

import numpy as np
import pytest

from mstt.cv.noise import bootstrap_by_clip, difference_noise, differences

FPS = 30.0


def panning_column(n: int, rng: np.random.Generator) -> np.ndarray:
    """A smooth true column at 30 fps: drift plus a slow sway, as a following camera gives."""
    t = np.arange(n) / FPS
    return 320.0 + rng.uniform(-20, 20) * t + 40.0 * np.sin(rng.uniform(0.3, 1.0) * t)


def clips(sigma: float, seed: int = 0, count: int = 40, n: int = 300) -> list[list[float]]:
    rng = np.random.default_rng(seed)
    return [list(panning_column(n, rng) + rng.normal(0.0, sigma, n)) for _ in range(count)]


def test_differences_cancel_a_polynomial_of_lower_order():
    t = np.arange(20.0)
    assert np.allclose(differences(list(3.0 + 2.0 * t), 2), 0.0)
    assert np.allclose(differences(list(1.0 - t + 0.5 * t**2), 3), 0.0)


def test_no_difference_spans_a_missing_frame():
    series = [0.0, 1.0, 4.0, None, 9.0, 16.0, 25.0, 36.0]
    assert list(differences(series, 2)) == [2.0, 2.0, 2.0]  # 0,1,4 then 9,16,25,36


@pytest.mark.parametrize("sigma", [0.3, 1.0, 2.5])
@pytest.mark.parametrize("order", [2, 3])
def test_the_noise_is_recovered_from_a_panning_column(sigma, order):
    estimate = difference_noise(clips(sigma), order)
    assert estimate.sigma_px == pytest.approx(sigma, rel=0.05)


def test_second_and_third_differences_agree_when_motion_is_smooth():
    data = clips(1.0, seed=3)
    assert difference_noise(data, 2).sigma_px == pytest.approx(
        difference_noise(data, 3).sigma_px, rel=0.05
    )


def test_motion_that_is_not_smooth_shows_up_as_disagreement():
    """A fast jerk every few frames: the second difference sees it, the third less."""
    rng = np.random.default_rng(4)
    data = []
    for _ in range(40):
        jerky = panning_column(300, rng) + 3.0 * np.sin(2 * np.pi * 4.0 * np.arange(300) / FPS)
        data.append(list(jerky + rng.normal(0.0, 0.3, 300)))
    d2, d3 = difference_noise(data, 2).sigma_px, difference_noise(data, 3).sigma_px
    assert d2 > 1.2 * 0.3 and d2 > 1.1 * d3


def test_occasional_gross_errors_do_not_move_the_estimate():
    rng = np.random.default_rng(5)
    data = clips(1.0, seed=5)
    for series in data:
        for i in rng.choice(len(series), 6, replace=False):  # 2% of frames off by 20 px
            series[i] += 20.0
    assert difference_noise(data, 2).sigma_px == pytest.approx(1.0, rel=0.10)


def test_the_bootstrap_standard_error_matches_the_spread_across_datasets():
    estimates = [difference_noise(clips(1.0, seed=s, count=20), 2).sigma_px for s in range(30)]
    _, standard_error = bootstrap_by_clip(clips(1.0, seed=99, count=20), 2, draws=300)
    assert standard_error == pytest.approx(np.std(estimates, ddof=1), rel=0.5)


def test_too_few_differences_are_refused():
    with pytest.raises(ValueError, match="need at least 10"):
        difference_noise([[1.0, 2.0, 3.0, 4.0]], 2)
