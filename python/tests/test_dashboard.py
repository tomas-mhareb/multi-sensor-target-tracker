"""Tests for the run dashboard's geometry and its 'what is visible at time t' rules.

The drawing itself is checked by rendering a small run and counting frames; what can
be wrong *quietly* -- an ellipse of the wrong size, a deleted track still drawn, a
detection shown twice or never -- is checked here against values derived by hand.
"""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from mstt.sensors.camera import CameraConfig, CameraSensor
from mstt.viz.dashboard import (
    Frame,
    Playback,
    TrackView,
    camera_bearing_rad,
    covariance_ellipse,
    describe_followed_target,
    frame_times,
    main,
)

Q95 = -2.0 * math.log(0.05)  # the chi-squared(2) 95% quantile, 5.991


def rotation(angle_rad):
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return np.array([[c, -s], [s, c]])


# --- the ellipse --------------------------------------------------------------------


def test_a_diagonal_covariance_has_its_axes_along_x_and_y():
    ellipse = covariance_ellipse(np.diag([4.0, 1.0]))
    assert ellipse.semi_major_m == pytest.approx(2.0 * math.sqrt(Q95))
    assert ellipse.semi_minor_m == pytest.approx(1.0 * math.sqrt(Q95))
    assert ellipse.angle_rad == pytest.approx(0.0)


@pytest.mark.parametrize("degrees", [30.0, -60.0, 89.0, 90.0])
def test_a_rotated_covariance_reports_its_rotation(degrees):
    r = rotation(math.radians(degrees))
    ellipse = covariance_ellipse(r @ np.diag([9.0, 1.0]) @ r.T)
    assert ellipse.semi_major_m == pytest.approx(3.0 * math.sqrt(Q95))
    assert ellipse.semi_minor_m == pytest.approx(math.sqrt(Q95))
    assert ellipse.angle_rad == pytest.approx(math.radians(degrees))


def test_the_outline_is_exactly_the_95_percent_boundary():
    """Every outline point is at squared Mahalanobis distance q from the centre."""
    p = np.array([[6.0, 2.5], [2.5, 3.0]])
    centre = np.array([120.0, -40.0])
    outline = covariance_ellipse(p).outline(centre)
    error = outline - centre
    d2 = np.einsum("ni,ij,nj->n", error, np.linalg.inv(p), error)
    np.testing.assert_allclose(d2, Q95, rtol=1e-9)
    np.testing.assert_allclose(outline[0], outline[-1])


def test_the_region_holds_95_percent_of_samples_and_two_sigma_would_not():
    """The point of the chi-squared scaling: draw from N(0, P) and count."""
    p = np.array([[6.0, 2.5], [2.5, 3.0]])
    samples = np.random.default_rng(7).multivariate_normal([0.0, 0.0], p, size=200_000)
    d2 = np.einsum("ni,ij,nj->n", samples, np.linalg.inv(p), samples)
    assert np.mean(d2 <= Q95) == pytest.approx(0.95, abs=0.003)
    assert np.mean(d2 <= 4.0) == pytest.approx(1.0 - math.exp(-2.0), abs=0.003)  # 86.5%

    two_sigma = covariance_ellipse(np.diag([9.0, 1.0]), probability=1.0 - math.exp(-2.0))
    assert (two_sigma.semi_major_m, two_sigma.semi_minor_m) == pytest.approx((6.0, 2.0))


@pytest.mark.parametrize(
    "matrix",
    [
        [[1.0, 0.0], [0.0, 0.0]],  # singular: no region
        [[1.0, 0.0], [0.0, -1.0]],  # negative variance
        [[1.0, 0.5], [0.4, 1.0]],  # not symmetric
        [[1.0, 0.0], [0.0, float("nan")]],
        np.eye(3).tolist(),
    ],
)
def test_a_covariance_with_no_ellipse_is_refused(matrix):
    with pytest.raises(ValueError):
        covariance_ellipse(np.array(matrix))


# --- the camera ray -----------------------------------------------------------------


@pytest.mark.parametrize("target", [(400.0, 300.0), (250.0, 400.0), (520.0, 150.0)])
def test_a_camera_column_inverts_to_the_bearing_the_simulator_projected(target):
    config = CameraConfig(
        sensor_id="camera_0",
        position_m=(100.0, -50.0),
        boresight_deg=50.0,
        focal_length_px=800.0,
        principal_point_px=640.0,
        image_width_px=1280.0,
        update_rate_hz=10.0,
        column_noise_px=1.5,
        detection_probability=1.0,
        false_alarm_rate_per_scan=0.0,
        max_range_m=1000.0,
    )
    column = CameraSensor(config, np.random.default_rng(0)).true_column_px(*target)
    assert column is not None, "the target must be in view for this test to mean anything"
    camera = {
        "boresight_rad": config.boresight_rad,
        "focal_length_px": config.focal_length_px,
        "principal_point_px": config.principal_point_px,
    }
    expected = math.atan2(target[1] - (-50.0), target[0] - 100.0)
    assert camera_bearing_rad(column, camera) == pytest.approx(expected, abs=1e-12)


# --- what each frame shows ----------------------------------------------------------


def track_row(kind, status, t_s, track_id=1, x=0.0, meas_id=0):
    return {
        "kind": kind,
        "status": status,
        "t_s": t_s,
        "track_id": track_id,
        "meas_id": -1 if kind == "delete" else meas_id,
        "sensor_id": "radar_0",
        "state": {"x_m": x, "y_m": 100.0, "vx_mps": 10.0, "vy_mps": 0.0},
        "covariance": np.diag([4.0, 1.0, 9.0, 9.0]).tolist(),
        "nis": 1.0,
    }


def radar_measurement(meas_id, t_s, range_m=100.0):
    return {
        "meas_id": meas_id,
        "t_s": t_s,
        "sensor_id": "radar_0",
        "sensor_type": "radar",
        "frame": "polar",
        "values": {"range_m": range_m, "bearing_rad": math.pi / 2},
        "covariance": [[4.0, 0.0], [0.0, 1e-4]],
    }


def write_run(path, tracks, measurements, truth_times=None, cameras=None):
    path.mkdir()
    positions = {"radar_0": [0.0, 0.0]}
    for sensor, camera in (cameras or {}).items():
        positions[sensor] = camera["position_m"]
    summary = {"sensor_positions": positions, "cameras": cameras or {}}
    (path / "run_summary.json").write_text(json.dumps(summary))
    times = truth_times if truth_times is not None else [round(0.1 * k, 6) for k in range(21)]
    lines = ["t_s,target_id,x_m,y_m,vx_mps,vy_mps"]
    lines += [f"{t:.6f},1,{10.0 * t:.6f},100.000000,10.000000,0.000000" for t in times]
    (path / "truth.csv").write_text("\n".join(lines) + "\n")
    (path / "tracks.jsonl").write_text("".join(json.dumps(r) + "\n" for r in tracks))
    (path / "measurements.jsonl").write_text("".join(json.dumps(m) + "\n" for m in measurements))
    return path


@pytest.fixture
def lifecycle_run(tmp_path):
    """Track 1: tentative at 0.0, confirmed from 0.2, deleted at 1.0.
    Track 2: born at 0.5 and still tentative when the run ends at 2.0."""
    tracks = [track_row("init", "tentative", 0.0, x=0.0)]
    tracks += [track_row("update", "tentative", 0.1, x=1.0)]
    tracks += [track_row("update", "confirmed", round(0.1 * k, 6), x=k) for k in range(2, 7)]
    tracks += [track_row("delete", "deleted", 1.0, x=6.0)]
    tracks += [track_row("init", "tentative", 0.5, track_id=2, x=50.0)]
    measurements = [radar_measurement(k, round(0.1 * k, 6)) for k in range(21)]
    return Playback(write_run(tmp_path / "run", tracks, measurements))


def test_a_track_appears_at_its_first_row_and_shows_its_latest(lifecycle_run):
    frame = lifecycle_run.frame(0.35, window_s=0.5)
    (view,) = frame.tracks
    assert (view.track_id, view.confirmed, view.as_of_s, view.state[0]) == (1, True, 0.3, 3.0)

    before = lifecycle_run.frame(0.1, window_s=0.5)
    assert [(v.track_id, v.confirmed) for v in before.tracks] == [(1, False)]


def test_a_deleted_track_disappears_on_its_delete_row(lifecycle_run):
    assert {v.track_id for v in lifecycle_run.frame(0.9, 0.5).tracks} == {1, 2}
    assert {v.track_id for v in lifecycle_run.frame(1.0, 0.5).tracks} == {2}
    assert {v.track_id for v in lifecycle_run.frame(2.0, 0.5).tracks} == {2}


def test_every_detection_is_shown_in_exactly_one_frame(lifecycle_run):
    shown = [len(lifecycle_run.frame(t, 0.5).radar_xy) for t in frame_times(0.0, 2.0, 0.5)]
    assert shown == [1, 5, 5, 5, 5]
    assert sum(shown) == 21


def test_earlier_detections_exclude_the_current_window(lifecycle_run):
    """The paler 'earlier' layer must not repeat what the current window shows."""
    now = lifecycle_run.frame(1.0, 0.5).radar_xy
    earlier = lifecycle_run.radar_xy_between(1.0 - 0.5 - 3.0, 1.0 - 0.5)
    assert (len(now), len(earlier)) == (5, 6)  # 0.6-1.0, and 0.0-0.5


def test_detections_are_placed_relative_to_their_sensor(tmp_path):
    run = write_run(tmp_path / "run", [track_row("init", "tentative", 0.0)], [])
    summary = json.loads((run / "run_summary.json").read_text())
    summary["sensor_positions"]["radar_0"] = [-30.0, 5.0]
    (run / "run_summary.json").write_text(json.dumps(summary))
    (run / "measurements.jsonl").write_text(json.dumps(radar_measurement(0, 0.0, 100.0)) + "\n")
    np.testing.assert_allclose(Playback(run).frame(0.0, 0.1).radar_xy, [[-30.0, 105.0]])


def test_truth_is_shown_only_while_the_target_exists(tmp_path):
    run = write_run(
        tmp_path / "run",
        [track_row("init", "tentative", 0.0)],
        [],
        truth_times=[0.5, 0.6, 0.7],
    )
    playback = Playback(run)
    assert playback.frame(0.4, 0.1).truth == {}
    np.testing.assert_allclose(playback.frame(0.6, 0.1).truth[1], [6.0, 100.0])
    assert playback.frame(0.8, 0.1).truth == {}


def test_track_trails_keep_a_deleted_tracks_confirmed_history_only(lifecycle_run):
    trails = lifecycle_run.track_trails(2.0)
    assert sorted(trails) == [1], "track 2 was never confirmed"
    np.testing.assert_allclose(trails[1][:, 0], [2.0, 3.0, 4.0, 5.0, 6.0])


def test_a_camera_detection_becomes_a_line_of_sight_not_a_point(tmp_path):
    camera = {
        "position_m": [-100.0, 0.0],
        "boresight_rad": 0.0,
        "focal_length_px": 800.0,
        "principal_point_px": 640.0,
        "image_width_px": 1280.0,
    }
    seen = {
        "meas_id": 0,
        "t_s": 0.0,
        "sensor_id": "camera_0",
        "sensor_type": "camera",
        "frame": "image",
        "values": {"u_px": 640.0},
        "covariance": [[2.25]],
    }
    run = write_run(
        tmp_path / "run",
        [track_row("init", "tentative", 0.0)],
        [seen],
        cameras={"camera_0": camera},
    )
    frame = Playback(run).frame(0.0, 0.1)
    assert len(frame.radar_xy) == 0
    assert frame.lines_of_sight == (("camera_0", 0.0),)


def test_a_measurement_it_cannot_draw_is_refused(tmp_path):
    odd = radar_measurement(0, 0.0) | {"sensor_id": "lidar_0", "frame": "cartesian"}
    with pytest.raises(ValueError, match="cannot draw"):
        Playback(write_run(tmp_path / "run", [track_row("init", "tentative", 0.0)], [odd]))


def test_frame_times_land_exactly_on_the_files_resolution():
    times = frame_times(0.0, 60.0, 0.1)
    assert len(times) == 601 and times[-1] == 60.0 and times[3] == 0.3
    assert frame_times(2.0, 3.0, 0.5) == [2.0, 2.5, 3.0]
    with pytest.raises(ValueError):
        frame_times(0.0, 1.0, 0.0)


def test_the_scene_includes_every_detection_not_only_the_targets(tmp_path):
    far = radar_measurement(0, 0.0, range_m=900.0)
    run = write_run(tmp_path / "run", [track_row("init", "tentative", 0.0)], [far])
    x0, x1, y0, y1 = Playback(run).extent()
    assert y1 > 900.0 and y0 < 0.0 and x0 < 0.0 < x1


# --- the zoom caption and the rendered files ----------------------------------------


def a_frame(*views, truth_xy=(0.0, 0.0)):
    return Frame(0.0, 0.5, {1: np.array(truth_xy)}, tuple(views), np.empty((0, 2)), ())


def a_view(track_id, x, confirmed=True):
    state = np.array([x, 0.0, 0.0, 0.0])
    return TrackView(track_id, confirmed, state, np.diag([4.0, 1.0]), 0.0)


def test_the_caption_names_the_nearest_confirmed_track_and_whether_truth_is_inside():
    # sigma_x = 2 m, so the 95% boundary along x is 2 * 2.448 = 4.9 m from the centre.
    inside = describe_followed_target(a_frame(a_view(3, 4.8), a_view(5, 9.0)), 1, 40.0)
    assert "track 3 is 4.8 m off; truth inside its ellipse" in inside
    outside = describe_followed_target(a_frame(a_view(3, 5.0)), 1, 40.0)
    assert "track 3 is 5.0 m off; truth OUTSIDE its ellipse" in outside


def test_the_caption_ignores_tentative_and_distant_tracks():
    lonely = a_frame(a_view(3, 1.0, confirmed=False), a_view(4, 41.0))
    assert "no confirmed track within 40 m" in describe_followed_target(lonely, 1, 40.0)
    assert "not in the scene" in describe_followed_target(a_frame(), 2, 40.0)


def test_the_command_writes_a_still_and_one_gif_frame_per_step(lifecycle_run, tmp_path):
    from PIL import Image

    run = tmp_path / "run"
    assert main(["--run", str(run), "--speed", "1", "--fps", "2"]) == 0
    with Image.open(run / "dashboard.gif") as gif:
        assert gif.n_frames == len(frame_times(0.0, 2.0, 0.5)) == 5
    with Image.open(run / "dashboard.png") as still:
        assert still.size == (1650, 990)


def test_following_a_target_that_does_not_exist_is_refused(lifecycle_run, tmp_path):
    with pytest.raises(ValueError, match="no target 9"):
        main(["--run", str(tmp_path / "run"), "--follow", "9", "--no-gif"])
