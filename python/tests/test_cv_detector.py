"""The sky detector, on synthetic frames where the true column is known exactly.

Each frame is a sky gradient plus sensor noise, with targets drawn by area coverage:
rendered at 16 times the resolution and averaged down, so a target centred at a
fractional column covers its edge pixels fractionally, as a real one does. The true
column is the centre the target was drawn at, in the convention of
``docs/conventions.md`` section 6.2 (pixel ``i`` spans ``[i, i + 1]``).
"""

from __future__ import annotations

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from mstt.cv.detector import DetectorConfig, detect  # noqa: E402

HEIGHT, WIDTH = 512, 640
SUPERSAMPLE = 16


def sky(rng: np.random.Generator, noise: float = 2.0) -> np.ndarray:
    """A vertical gradient from 150 to 190 grey levels, plus Gaussian noise."""
    gradient = np.linspace(150.0, 190.0, HEIGHT)[:, None] * np.ones((1, WIDTH))
    return gradient + rng.normal(0.0, noise, (HEIGHT, WIDTH))


def coverage(u: float, v: float, half_width: float, half_height: float) -> np.ndarray:
    """Fraction of each pixel inside an ellipse centred at continuous ``(u, v)``."""
    fine = np.zeros((HEIGHT * SUPERSAMPLE, WIDTH * SUPERSAMPLE), np.uint8)
    cv2.ellipse(
        fine,
        (int(round(u * SUPERSAMPLE)), int(round(v * SUPERSAMPLE))),
        (int(round(half_width * SUPERSAMPLE)), int(round(half_height * SUPERSAMPLE))),
        0, 0, 360, 255, -1,
    )  # fmt: skip
    return cv2.resize(fine, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA) / 255.0


def frame_with(image: np.ndarray, *targets: tuple[float, float, float, float, float]) -> np.ndarray:
    """Draw ``(u, v, half_width, half_height, contrast)`` targets; negative is darker."""
    out = image.copy()
    for u, v, half_width, half_height, contrast in targets:
        out += contrast * coverage(u, v, half_width, half_height)
    return np.clip(np.rint(out), 0, 255).astype(np.uint8)


def test_pure_sky_gives_no_detection():
    for seed in range(5):
        assert detect(frame_with(sky(np.random.default_rng(seed)))) == []


@pytest.mark.parametrize("u", [100.0, 320.25, 320.5, 517.875])
def test_a_dark_target_is_found_at_its_column(u):
    frame = frame_with(sky(np.random.default_rng(1), noise=0.0), (u, 200.0, 12.0, 6.0, -60.0))
    (found,) = detect(frame)
    assert found.u_px == pytest.approx(u, abs=0.05)
    assert found.v_px == pytest.approx(200.0, abs=0.05)


def test_a_pixel_wide_target_sits_at_its_pixel_centre():
    """Pixel 10 spans [10, 11]: a target filling exactly that column is at 10.5."""
    image = np.full((HEIGHT, WIDTH), 170.0)
    image[200:206, 10] -= 80.0
    (found,) = detect(np.clip(image, 0, 255).astype(np.uint8))
    assert found.u_px == 10.5


def test_with_sensor_noise_the_column_error_is_a_small_fraction_of_a_pixel():
    errors = []
    for seed in range(20):
        rng = np.random.default_rng(seed)
        u = rng.uniform(100.0, 540.0)
        (found,) = detect(frame_with(sky(rng), (u, 150.0, 10.0, 5.0, -50.0)))
        errors.append(found.u_px - u)
    assert np.sqrt(np.mean(np.square(errors))) < 0.1


def test_a_bright_target_is_found_too():
    (found,) = detect(frame_with(sky(np.random.default_rng(2)), (400.0, 300.0, 8.0, 8.0, 50.0)))
    assert found.u_px == pytest.approx(400.0, abs=0.1)


def test_a_drone_larger_than_the_old_window_does_not_erase_itself():
    """75 x 40 px, the size of the closest drones in the footage."""
    frame = frame_with(sky(np.random.default_rng(3)), (300.0, 250.0, 37.5, 20.0, -60.0))
    (found,) = detect(frame)
    assert found.u_px == pytest.approx(300.0, abs=0.1)
    assert found.area_px > 0.9 * np.pi * 37.5 * 20.0


def test_a_body_and_separate_rotors_are_one_detection():
    frame = frame_with(
        sky(np.random.default_rng(4)),
        (300.0, 250.0, 8.0, 3.0, -60.0),  # body
        (289.0, 246.0, 2.5, 1.0, -60.0),  # rotors, a pixel or two clear of it
        (311.0, 246.0, 2.5, 1.0, -60.0),
    )
    (found,) = detect(frame)
    assert found.u_px == pytest.approx(300.0, abs=0.1)


def test_two_targets_are_two_detections_in_column_order():
    frame = frame_with(
        sky(np.random.default_rng(5)),
        (450.0, 100.0, 6.0, 4.0, -50.0),
        (150.0, 300.0, 6.0, 4.0, -50.0),
    )
    found = detect(frame)
    assert [round(d.u_px) for d in found] == [150, 450]


def test_a_speck_below_the_minimum_area_is_ignored():
    image = np.full((HEIGHT, WIDTH), 170.0)
    image[100, 100] -= 80.0
    assert detect(np.clip(image, 0, 255).astype(np.uint8)) == []


def test_a_faint_target_below_the_contrast_floor_is_not_reported():
    """On a perfectly smooth sky the noise is zero, so only the floor protects it."""
    image = np.full((HEIGHT, WIDTH), 170.0)
    image[200:210, 200:210] -= 6.0
    assert detect(image.astype(np.uint8), DetectorConfig(min_contrast=8.0)) == []
    assert len(detect(image.astype(np.uint8), DetectorConfig(min_contrast=4.0))) == 1


def test_a_float_frame_is_refused():
    with pytest.raises(ValueError, match="uint8"):
        detect(np.zeros((HEIGHT, WIDTH), np.float32))


@pytest.mark.parametrize(
    "field, value",
    [("background_downsample", 0), ("threshold_sigma", 0.0), ("min_area_px", 0), ("grow_px", -1)],
)
def test_an_unusable_configuration_is_refused(field, value):
    with pytest.raises(ValueError):
        DetectorConfig(**{field: value})


# --- CFAR and clutter blanking ------------------------------------------------------


def with_ground(image: np.ndarray, rng: np.random.Generator, texture: float = 15.0) -> np.ndarray:
    """The bottom third replaced by heavy texture, as a stubble field is."""
    out = image.copy()
    out[2 * HEIGHT // 3 :] = 120.0 + rng.normal(0.0, texture, (HEIGHT - 2 * HEIGHT // 3, WIDTH))
    return out


@pytest.mark.parametrize("noise", [1.0, 2.0, 4.0])
def test_the_clutter_level_on_open_sky_is_the_noise_standard_deviation(noise):
    """For Gaussian contrast of deviation sigma, 1.4826 median|c| = sigma."""
    from mstt.cv.detector import clutter_image, contrast_image

    gray = frame_with(sky(np.random.default_rng(6), noise=noise))
    config = DetectorConfig()
    level = clutter_image(np.abs(contrast_image(gray, config)), config)
    middle = level[100:400, 150:500]
    assert float(np.median(middle)) == pytest.approx(noise, rel=0.15)


def test_textured_ground_raises_the_threshold_so_it_makes_no_detection():
    rng = np.random.default_rng(7)
    frame = frame_with(with_ground(sky(rng), rng), (320.0, 150.0, 8.0, 5.0, -50.0))
    found = detect(frame, DetectorConfig(max_clutter=None))
    assert [round(d.u_px) for d in found] == [320]


def test_a_target_in_clutter_is_blanked_and_reported_only_when_asked():
    rng = np.random.default_rng(8)
    frame = frame_with(with_ground(sky(rng), rng), (200.0, 450.0, 12.0, 8.0, -120.0))
    assert detect(frame) == []  # default: max_clutter = 2.5 grey levels
    (found,) = detect(frame, DetectorConfig(max_clutter=None))
    assert found.u_px == pytest.approx(200.0, abs=0.5)
    assert found.clutter > 10.0


def test_a_large_drone_does_not_raise_its_own_clutter_level():
    """The median ignores a target that fills less than half its window."""
    frame = frame_with(sky(np.random.default_rng(9)), (300.0, 250.0, 37.5, 20.0, -60.0))
    (found,) = detect(frame)
    assert found.clutter == pytest.approx(2.0, rel=0.25)


def test_a_negative_clutter_limit_is_refused():
    with pytest.raises(ValueError, match="max_clutter"):
        DetectorConfig(max_clutter=-1.0)
