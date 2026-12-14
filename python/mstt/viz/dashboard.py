"""The run dashboard (V1.0, section 23): one animated view of everything in a run.

What a viewer should take from it, in the order they will look: the raw detections
are a noisy cloud; the tracks are smooth lines lying on the ground truth; each track
knows where it is going (the velocity arrow) and how unsure it is (the ellipse).

Two panels. The left shows the whole scene. The right follows one target at
+/-40 m, because a confirmed track's position sigma is about a metre -- measured
0.75 m by 2.3 m in C_multi_target -- and its ellipse, drawn to the scene's scale, is
a few pixels across. The ellipse is never enlarged to make it visible: a scaled-up
uncertainty is a false picture of the filter, so the zoom makes it visible instead.

Nothing here computes a result. It draws the tracker's own output (tracks.jsonl), its
own input (measurements.jsonl), and the simulator's ground truth, which the tracker
never reads. The evaluation key is not read: a false alarm is drawn like any other
detection, because that is what the tracker saw.

The ellipse is a 95% region, not "2 sigma". For a 2-D Gaussian error e with
covariance P, the squared Mahalanobis distance d = e^T P^-1 e is chi-squared with two
degrees of freedom, so P(d <= q) = 1 - exp(-q / 2). Two sigma is q = 4, which holds
only 86.5%; 95% needs q = 5.991. The region d <= q is an ellipse whose semi-axes run
along P's eigenvectors with lengths sqrt(q * lambda_i).
"""

from __future__ import annotations

import argparse
import json
import math
from collections import defaultdict
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")

import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import FancyArrowPatch, Patch, Rectangle  # noqa: E402

from mstt.analysis.metrics import TIME_DECIMALS, load_truth  # noqa: E402
from mstt.io.measurement_jsonl import read_measurements_jsonl  # noqa: E402
from mstt.io.track_jsonl import TrackEstimate, read_tracks_jsonl  # noqa: E402
from mstt.sensors.geometry import polar_to_cartesian  # noqa: E402
from mstt.tracking.kalman import chi_squared_quantile  # noqa: E402

ELLIPSE_PROBABILITY = 0.95
DETECTION_MEMORY_S = 3.0
"""Earlier detections stay on screen this long, paler, so the noise the filter
averages over is visible as a cloud rather than as a handful of points."""

VELOCITY_LOOKAHEAD_S = 3.0
"""The velocity arrow ends where the track would be after this long at its estimated
velocity: a length in metres, so it can be read against the map's own scale."""

TIME_EPSILON_S = 0.5 * 10.0**-TIME_DECIMALS
"""Half the resolution times are written at. Frame times are rounded to that
resolution too, so comparing with this tolerance is exact, as in metrics.py."""

# The reference palette's categorical slots 1 and 2, its inks, and a recessive grey.
TRACK_COLOUR = "#257de0"
TRACK_FILL = "#cce3fd"
CAMERA_COLOUR = "#f47230"
PRIMARY_INK = "#191919"
SECONDARY_INK = "#666666"
DETECTION_GREY = "#a8a8a8"
EARLIER_DETECTION_GREY = "#dadada"
GRID = "#e7e7e7"


@dataclass(frozen=True)
class Ellipse:
    """A confidence region: semi-axes in metres, the major axis's direction
    counter-clockwise from East, folded into (-pi/2, pi/2]."""

    semi_major_m: float
    semi_minor_m: float
    angle_rad: float

    def outline(self, centre_xy: Sequence[float], points: int = 73) -> np.ndarray:
        """``(points, 2)`` world coordinates around the boundary, closed."""
        theta = np.linspace(0.0, 2.0 * math.pi, points)
        local = np.stack([self.semi_major_m * np.cos(theta), self.semi_minor_m * np.sin(theta)])
        c, s = math.cos(self.angle_rad), math.sin(self.angle_rad)
        rotation = np.array([[c, -s], [s, c]])
        return (rotation @ local).T + np.asarray(centre_xy, dtype=np.float64)


def covariance_ellipse(
    position_covariance: np.ndarray, probability: float = ELLIPSE_PROBABILITY
) -> Ellipse:
    """The region a 2-D Gaussian error falls inside with ``probability``.

    Raises ValueError for anything that is not a finite, symmetric, positive-definite
    2x2 matrix: such a covariance has no ellipse, and drawing a guess would hide the
    tracker defect that produced it.
    """
    p = np.asarray(position_covariance, dtype=np.float64)
    if p.shape != (2, 2) or not np.all(np.isfinite(p)):
        raise ValueError(f"need a finite 2x2 covariance, got {p.tolist()}")
    if not math.isclose(p[0, 1], p[1, 0], rel_tol=1e-9, abs_tol=1e-12):
        raise ValueError(f"covariance is not symmetric: {p.tolist()}")
    eigenvalues, eigenvectors = np.linalg.eigh(p)  # ascending
    if not eigenvalues[0] > 0.0:
        raise ValueError(f"covariance is not positive definite: eigenvalues {eigenvalues}")
    q = chi_squared_quantile(probability, 2)
    major = eigenvectors[:, 1]
    angle = math.atan2(major[1], major[0])
    # An eigenvector's sign is arbitrary; the same ellipse must give the same angle.
    if angle <= -math.pi / 2:
        angle += math.pi
    elif angle > math.pi / 2:
        angle -= math.pi
    return Ellipse(math.sqrt(q * eigenvalues[1]), math.sqrt(q * eigenvalues[0]), angle)


def camera_bearing_rad(u_px: float, camera: dict) -> float:
    """World bearing of the line of sight through image column ``u_px``.

    Inverts the camera model u = c_x - f_x tan(theta - psi) (camera_model.py): a
    column fixes a direction from the camera, never a point, so a camera detection
    is drawn as a ray.
    """
    off_boresight = math.atan((camera["principal_point_px"] - u_px) / camera["focal_length_px"])
    return camera["boresight_rad"] + off_boresight


@dataclass(frozen=True)
class TrackView:
    """One live track as of a frame: its latest row at or before the frame's time."""

    track_id: int
    confirmed: bool
    state: np.ndarray
    position_covariance: np.ndarray
    as_of_s: float

    @property
    def ellipse(self) -> Ellipse:
        return covariance_ellipse(self.position_covariance)

    def mahalanobis_squared(self, point_xy: Sequence[float]) -> float:
        error = np.asarray(point_xy, dtype=np.float64) - self.state[:2]
        return float(error @ np.linalg.solve(self.position_covariance, error))


@dataclass(frozen=True)
class Frame:
    """What one frame shows at ``t_s``. Detections are those in (t - window, t], so
    consecutive frames one window apart show every detection exactly once."""

    t_s: float
    window_s: float
    truth: dict[int, np.ndarray]
    tracks: tuple[TrackView, ...]
    radar_xy: np.ndarray
    lines_of_sight: tuple[tuple[str, float], ...]


def frame_times(start_s: float, end_s: float, step_s: float) -> list[float]:
    """``start, start + step, ...`` up to ``end``, each rounded to the file resolution."""
    if not step_s > 0.0:
        raise ValueError(f"step must be positive, got {step_s}")
    count = math.floor((end_s - start_s) / step_s + 1e-9) + 1
    return [round(start_s + k * step_s, TIME_DECIMALS) for k in range(max(count, 0))]


class Playback:
    """A run directory loaded once and queried by time."""

    def __init__(self, run_dir: Path | str) -> None:
        run_dir = Path(run_dir)
        self.name = run_dir.name
        summary = json.loads((run_dir / "run_summary.json").read_text())
        self.sensor_positions = {
            sensor: (float(xy[0]), float(xy[1]))
            for sensor, xy in summary.get("sensor_positions", {}).items()
        }
        self.cameras: dict[str, dict] = summary.get("cameras", {})

        by_target: dict[int, list[tuple[float, float, float]]] = defaultdict(list)
        for (target, t_s), state in load_truth(run_dir / "truth.csv").items():
            by_target[target].append((t_s, float(state[0]), float(state[1])))
        if not by_target:
            raise ValueError(f"{run_dir / 'truth.csv'} has no rows")
        self._truth = {target: np.array(sorted(rows)) for target, rows in by_target.items()}
        self.start_s = min(rows[0, 0] for rows in self._truth.values())
        self.end_s = max(rows[-1, 0] for rows in self._truth.values())

        by_track: dict[int, list[TrackEstimate]] = defaultdict(list)
        for row in read_tracks_jsonl(run_dir / "tracks.jsonl"):
            by_track[row.track_id].append(row)
        # A stable sort keeps file order between rows of one time (radar, then camera).
        self._tracks = {
            track: sorted(rows, key=lambda r: r.t_s) for track, rows in by_track.items()
        }
        self._track_times = {
            track: np.array([r.t_s for r in rows]) for track, rows in self._tracks.items()
        }

        radar: list[tuple[float, float, float]] = []
        sight: list[tuple[float, str, float]] = []
        for m in read_measurements_jsonl(run_dir / "measurements.jsonl"):
            if m.frame == "polar":
                sx, sy = self.sensor_positions[m.sensor_id]
                dx, dy = polar_to_cartesian(m.values["range_m"], m.values["bearing_rad"])
                radar.append((m.t_s, sx + float(dx), sy + float(dy)))
            elif m.sensor_id in self.cameras:
                bearing = camera_bearing_rad(m.values["u_px"], self.cameras[m.sensor_id])
                sight.append((m.t_s, m.sensor_id, bearing))
            else:
                raise ValueError(f"measurement {m.meas_id}: cannot draw frame {m.frame!r}")
        radar_array = np.array(sorted(radar)).reshape(-1, 3)
        self._radar_t, self._radar_xy = radar_array[:, 0], radar_array[:, 1:]
        sight.sort(key=lambda row: row[0])
        self._sight_t = np.array([row[0] for row in sight])
        self._sight = [(row[1], row[2]) for row in sight]
        # A line of sight has no end; draw it a little past the farthest target.
        truth_xy = np.vstack([rows[:, 1:] for rows in self._truth.values()])
        self.sight_reach_m = {
            camera: 1.1 * float(np.max(np.hypot(*(truth_xy - self.sensor_positions[camera]).T)))
            for camera in self.cameras
        }

    @property
    def target_ids(self) -> list[int]:
        return sorted(self._truth)

    def frame(self, t_s: float, window_s: float) -> Frame:
        if not window_s > 0.0:
            raise ValueError(f"window must be positive, got {window_s}")
        upper = t_s + TIME_EPSILON_S
        lower = t_s - window_s + TIME_EPSILON_S

        truth = {}
        for target, rows in self._truth.items():
            if rows[0, 0] - TIME_EPSILON_S <= t_s <= rows[-1, 0] + TIME_EPSILON_S:
                truth[target] = rows[np.searchsorted(rows[:, 0], upper, "right") - 1, 1:]

        views = []
        for track, times in self._track_times.items():
            index = int(np.searchsorted(times, upper, "right")) - 1
            if index < 0 or self._tracks[track][index].is_delete:
                continue
            row = self._tracks[track][index]
            views.append(
                TrackView(track, row.is_confirmed, row.state, row.covariance[:2, :2], row.t_s)
            )

        sight_first, sight_last = np.searchsorted(self._sight_t, [lower, upper], "right")
        return Frame(
            t_s=t_s,
            window_s=window_s,
            truth=truth,
            tracks=tuple(views),
            radar_xy=self.radar_xy_between(t_s - window_s, t_s),
            lines_of_sight=tuple(self._sight[sight_first:sight_last]),
        )

    def radar_xy_between(self, after_s: float, until_s: float) -> np.ndarray:
        """Radar detections with ``after_s < t <= until_s``, in world coordinates."""
        first, last = np.searchsorted(
            self._radar_t, [after_s + TIME_EPSILON_S, until_s + TIME_EPSILON_S], "right"
        )
        return self._radar_xy[first:last]

    def truth_trails(self, t_s: float) -> dict[int, np.ndarray]:
        upper = t_s + TIME_EPSILON_S
        return {
            target: rows[: np.searchsorted(rows[:, 0], upper, "right"), 1:]
            for target, rows in self._truth.items()
        }

    def track_trails(self, t_s: float) -> dict[int, np.ndarray]:
        """Confirmed estimates up to ``t_s``, including those of tracks since deleted:
        a broken track stays visible as a broken line."""
        trails = {}
        for track, rows in self._tracks.items():
            points = [r.state[:2] for r in rows if r.is_confirmed and r.t_s <= t_s + TIME_EPSILON_S]
            if points:
                trails[track] = np.array(points)
        return trails

    def extent(self) -> tuple[float, float, float, float]:
        """Truth, sensors and *every* radar detection: the scene is everything the
        tracker was given, so clutter far from the targets -- and the tentative tracks
        it starts there -- is in view rather than cropped out."""
        points = [rows[:, 1:] for rows in self._truth.values()]
        points.append(np.array(list(self.sensor_positions.values())).reshape(-1, 2))
        points.append(self._radar_xy)
        everything = np.vstack(points)
        (x0, y0), (x1, y1) = everything.min(axis=0), everything.max(axis=0)
        margin = 0.06 * max(x1 - x0, y1 - y0)
        return x0 - margin, x1 + margin, y0 - margin, y1 + margin


def describe_followed_target(frame: Frame, target: int, half_width_m: float) -> str:
    """The zoom panel's caption: the confirmed track nearest the target, its error,
    and whether the truth lies inside its ellipse -- the filter's honesty, one frame at
    a time. Over a consistent run the answer is "inside" 95% of the time."""
    title = f"zoom on target {target}, ±{half_width_m:g} m"
    truth_xy = frame.truth.get(target)
    if truth_xy is None:
        return f"target {target} is not in the scene at this time"
    nearby = [
        (float(np.linalg.norm(view.state[:2] - truth_xy)), view)
        for view in frame.tracks
        if view.confirmed
    ]
    nearby = [(error, view) for error, view in nearby if error <= half_width_m]
    if not nearby:
        return f"{title}\nno confirmed track within {half_width_m:g} m"
    error, view = min(nearby, key=lambda pair: pair[0])
    inside = view.mahalanobis_squared(truth_xy) <= chi_squared_quantile(ELLIPSE_PROBABILITY, 2)
    where = "inside" if inside else "OUTSIDE"
    return f"{title}\ntrack {view.track_id} is {error:.1f} m off; truth {where} its ellipse"


class Dashboard:
    """The figure: a scene panel, a zoom panel following one target, and a header.

    :meth:`draw` redraws both panels for one time; the GIF is :meth:`draw` once per
    frame and the still is :meth:`draw` once, so a still is always a real GIF frame.
    """

    def __init__(
        self,
        playback: Playback,
        *,
        step_s: float,
        follow_target: int | None = None,
        zoom_half_width_m: float = 40.0,
    ) -> None:
        if not step_s > 0.0:
            raise ValueError(f"step must be positive, got {step_s}")
        self.playback = playback
        self.step_s = step_s
        self.follow_target = playback.target_ids[0] if follow_target is None else follow_target
        if self.follow_target not in playback.target_ids:
            raise ValueError(f"no target {self.follow_target}; targets: {playback.target_ids}")
        self.zoom_half_width_m = zoom_half_width_m

        self.fig = plt.figure(figsize=(11.0, 6.6))
        grid = self.fig.add_gridspec(
            1, 2, left=0.07, right=0.985, top=0.80, bottom=0.10, wspace=0.08
        )  # fmt: skip
        self.scene = self.fig.add_subplot(grid[0])
        self.zoom = self.fig.add_subplot(grid[1])
        self.header = self.fig.text(
            0.01, 0.975, "", ha="left", va="top", fontsize=12, color=PRIMARY_INK
        )
        self.fig.legend(
            handles=self._legend_handles(), loc="upper left", bbox_to_anchor=(0.005, 0.935),
            ncol=3, frameon=False, fontsize=8.5, labelcolor=PRIMARY_INK, handlelength=2.2,
            columnspacing=1.6,
        )  # fmt: skip
        self.fig.text(
            0.01, 0.012,
            "Simulated sensors. Ground truth is known because the scene is simulated; the "
            "tracker never reads it, nor which detections are false alarms. "
            "Ellipses are drawn to scale.",
            fontsize=8, color=SECONDARY_INK,
        )  # fmt: skip

    def _legend_handles(self) -> list:
        window = f"{self.step_s:g} s"
        handles = [
            Line2D([], [], color=PRIMARY_INK, linestyle=(0, (4, 3)), linewidth=0.8, marker="+",
                   markersize=9, markeredgewidth=1.4, label="ground truth: path, and now"),
            Line2D([], [], color=DETECTION_GREY, linestyle="none", marker="o", markersize=4,
                   markeredgewidth=0, label=f"radar detection, last {window}"),
            Line2D([], [], color=EARLIER_DETECTION_GREY, linestyle="none", marker="o",
                   markersize=4, markeredgewidth=0,
                   label=f"... and the {DETECTION_MEMORY_S:g} s before"),
        ]  # fmt: skip
        if self.playback.cameras:
            handles.append(
                Line2D([], [], color=CAMERA_COLOUR, alpha=0.6, linewidth=0.9,
                       label=f"camera line of sight, last {window}")
            )  # fmt: skip
        handles += [
            Line2D([], [], color=TRACK_COLOUR, linewidth=1.2, marker="o", markersize=6,
                   markerfacecolor=TRACK_COLOUR, markeredgecolor="white",
                   label="confirmed track: path, now, ID"),
            Line2D([], [], color=TRACK_COLOUR, linestyle="none", marker="o", markersize=6,
                   markerfacecolor="white", markeredgewidth=1.4, label="tentative track"),
            Patch(facecolor=TRACK_FILL, edgecolor=TRACK_COLOUR,
                  label=f"{ELLIPSE_PROBABILITY:.0%} region of the filter's position covariance"),
            Line2D([], [], color=TRACK_COLOUR, linewidth=1.3, marker=">", markersize=5,
                   markevery=[-1], label=f"velocity: position {VELOCITY_LOOKAHEAD_S:g} s ahead"),
        ]  # fmt: skip
        return handles

    def draw(self, t_s: float) -> None:
        frame = self.playback.frame(t_s, self.step_s)
        confirmed = sum(1 for view in frame.tracks if view.confirmed)
        header = (
            f"{self.playback.name}    t = {t_s:5.1f} s    "
            f"{confirmed} confirmed, {len(frame.tracks) - confirmed} tentative tracks    "
            f"{len(frame.radar_xy)} radar detections"
        )
        if self.playback.cameras:
            header += f", {len(frame.lines_of_sight)} camera"
        self.header.set_text(header + f" in the last {self.step_s:g} s")
        self._draw_scene(frame)
        self._draw_zoom(frame)

    def _draw_scene(self, frame: Frame) -> None:
        ax = self.scene
        ax.clear()
        self._draw_layers(ax, frame, zoomed=False)
        x0, x1, y0, y1 = self.playback.extent()
        ax.set_xlim(x0, x1)
        ax.set_ylim(y0, y1)
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel("east (m)", color=SECONDARY_INK)
        ax.set_ylabel("north (m)", color=SECONDARY_INK)
        ax.tick_params(colors=SECONDARY_INK, length=0, labelsize=8)
        ax.grid(color=GRID, linewidth=0.8)
        ax.set_axisbelow(True)
        for spine in ax.spines.values():
            spine.set_visible(False)
        centre = frame.truth.get(self.follow_target)
        if centre is not None:
            half = self.zoom_half_width_m
            ax.add_patch(
                Rectangle((centre[0] - half, centre[1] - half), 2 * half, 2 * half, fill=False,
                          edgecolor=SECONDARY_INK, linewidth=0.8, zorder=9)
            )  # fmt: skip

    def _draw_zoom(self, frame: Frame) -> None:
        ax = self.zoom
        ax.clear()
        ax.set_xticks([])
        ax.set_yticks([])
        for spine in ax.spines.values():
            spine.set_color(SECONDARY_INK)
            spine.set_linewidth(0.8)
        centre = frame.truth.get(self.follow_target)
        if centre is None:
            ax.set_title(f"target {self.follow_target} is not in the scene at this time",
                         loc="left", fontsize=10, color=SECONDARY_INK)  # fmt: skip
            return
        self._draw_layers(ax, frame, zoomed=True)
        half = self.zoom_half_width_m
        ax.set_xlim(centre[0] - half, centre[0] + half)
        ax.set_ylim(centre[1] - half, centre[1] + half)
        ax.set_aspect("equal", adjustable="box")
        x0, y0 = centre[0] - half, centre[1] - half
        ax.plot([x0 + 4, x0 + 14], [y0 + 4, y0 + 4], color=PRIMARY_INK, linewidth=2.0, zorder=9)
        ax.text(x0 + 9, y0 + 5.5, "10 m", ha="center", fontsize=8, color=PRIMARY_INK, zorder=9)
        caption = describe_followed_target(frame, self.follow_target, self.zoom_half_width_m)
        ax.set_title(caption, loc="left", fontsize=10, color=PRIMARY_INK)

    def _draw_layers(self, ax, frame: Frame, *, zoomed: bool) -> None:
        playback = self.playback
        for trail in playback.truth_trails(frame.t_s).values():
            ax.plot(trail[:, 0], trail[:, 1], color=PRIMARY_INK, linewidth=0.8,
                    linestyle=(0, (4, 3)), zorder=2)  # fmt: skip
        for camera, bearing in frame.lines_of_sight:
            sx, sy = playback.sensor_positions[camera]
            reach = playback.sight_reach_m[camera]
            ax.plot([sx, sx + reach * math.cos(bearing)], [sy, sy + reach * math.sin(bearing)],
                    color=CAMERA_COLOUR, alpha=0.6, linewidth=0.9, zorder=2)  # fmt: skip
        earlier = playback.radar_xy_between(
            frame.t_s - frame.window_s - DETECTION_MEMORY_S, frame.t_s - frame.window_s
        )
        if len(earlier):
            ax.scatter(earlier[:, 0], earlier[:, 1], s=16 if zoomed else 6,
                       color=EARLIER_DETECTION_GREY, linewidths=0, zorder=2)  # fmt: skip
        if len(frame.radar_xy):
            ax.scatter(frame.radar_xy[:, 0], frame.radar_xy[:, 1], s=16 if zoomed else 6,
                       color=DETECTION_GREY, linewidths=0, zorder=3)  # fmt: skip
        for trail in playback.track_trails(frame.t_s).values():
            ax.plot(trail[:, 0], trail[:, 1], color=TRACK_COLOUR, linewidth=1.2, zorder=4)
        for view in frame.tracks:
            x, y = float(view.state[0]), float(view.state[1])
            outline = view.ellipse.outline((x, y))
            ax.fill(outline[:, 0], outline[:, 1], color=TRACK_FILL, linewidth=0, zorder=5)
            ax.plot(outline[:, 0], outline[:, 1], color=TRACK_COLOUR, linewidth=1.0, zorder=5)
            end = (
                x + VELOCITY_LOOKAHEAD_S * view.state[2],
                y + VELOCITY_LOOKAHEAD_S * view.state[3],
            )
            ax.add_patch(
                FancyArrowPatch((x, y), end, arrowstyle="-|>", mutation_scale=9,
                                color=TRACK_COLOUR, linewidth=1.3, shrinkA=0, shrinkB=0, zorder=6)
            )  # fmt: skip
            if view.confirmed:
                ax.scatter([x], [y], s=40 if zoomed else 26, color=TRACK_COLOUR,
                           edgecolors="white", linewidths=1.0, zorder=7)  # fmt: skip
                ax.annotate(str(view.track_id), (x, y), xytext=(6, 5), textcoords="offset points",
                            fontsize=9 if zoomed else 8, color=PRIMARY_INK, zorder=8,
                            annotation_clip=True)  # fmt: skip
            else:
                ax.scatter([x], [y], s=40 if zoomed else 26, facecolors="white",
                           edgecolors=TRACK_COLOUR, linewidths=1.4, zorder=7)  # fmt: skip
        for xy in frame.truth.values():
            ax.scatter([xy[0]], [xy[1]], marker="+", s=90 if zoomed else 45, color=PRIMARY_INK,
                       linewidths=1.4, zorder=8)  # fmt: skip
        for sensor, (sx, sy) in playback.sensor_positions.items():
            ax.scatter([sx], [sy], marker="s" if sensor in playback.cameras else "^", s=55,
                       color=PRIMARY_INK, zorder=8)  # fmt: skip
            if not zoomed:
                ax.annotate(sensor, (sx, sy), xytext=(8, -3), textcoords="offset points",
                            fontsize=8, color=SECONDARY_INK, annotation_clip=True)  # fmt: skip

    def save_still(self, path: Path, t_s: float, dpi: int = 150) -> Path:
        self.draw(t_s)
        path.parent.mkdir(parents=True, exist_ok=True)
        self.fig.savefig(path, dpi=dpi)
        return path

    def save_gif(self, path: Path, times: Sequence[float], fps: float, dpi: int = 80) -> Path:
        from matplotlib.animation import FuncAnimation, PillowWriter

        path.parent.mkdir(parents=True, exist_ok=True)
        animation = FuncAnimation(
            self.fig, self.draw, frames=list(times), init_func=lambda: [], blit=False,
            cache_frame_data=False,
        )  # fmt: skip
        animation.save(path, writer=PillowWriter(fps=fps), dpi=dpi)
        return path

    def close(self) -> None:
        plt.close(self.fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Animate a run: truth, detections, tracks, velocity and covariance."
    )
    parser.add_argument("--run", type=Path, required=True, help="a run directory")
    parser.add_argument("--gif", type=Path, help="default: <run>/dashboard.gif")
    parser.add_argument("--still", type=Path, help="default: <run>/dashboard.png")
    parser.add_argument("--still-at", type=float, help="seconds; default: mid-run")
    parser.add_argument("--no-gif", action="store_true", help="write the still only")
    parser.add_argument(
        "--speed", type=float, default=5.0, help="simulated seconds per second of GIF"
    )
    parser.add_argument("--fps", type=float, default=10.0, help="GIF frames per second")
    parser.add_argument("--start", type=float, help="seconds; default: the run's start")
    parser.add_argument("--end", type=float, help="seconds; default: the run's end")
    parser.add_argument("--follow", type=int, help="target to zoom on; default: the first")
    parser.add_argument("--zoom-half-width", type=float, default=40.0, help="metres")
    args = parser.parse_args(argv)
    if not (args.speed > 0.0 and args.fps > 0.0):
        parser.error("--speed and --fps must be positive")

    playback = Playback(args.run)
    step_s = round(args.speed / args.fps, TIME_DECIMALS)
    start = playback.start_s if args.start is None else args.start
    end = playback.end_s if args.end is None else args.end
    times = frame_times(start, end, step_s)
    if not times:
        parser.error(f"no frames between {start} and {end}")
    dashboard = Dashboard(
        playback, step_s=step_s, follow_target=args.follow,
        zoom_half_width_m=args.zoom_half_width,
    )  # fmt: skip
    try:
        still_at = times[len(times) // 2] if args.still_at is None else args.still_at
        still = dashboard.save_still(args.still or args.run / "dashboard.png", still_at)
        print(f"written: {still}  (t = {still_at:g} s)")
        if not args.no_gif:
            gif = dashboard.save_gif(args.gif or args.run / "dashboard.gif", times, args.fps)
            print(f"written: {gif}  ({len(times)} frames, {step_s:g} s each)")
    finally:
        dashboard.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
