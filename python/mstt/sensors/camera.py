"""A simulated camera: a detector's image column for each target it can see (V0.9).

Like :mod:`mstt.sensors.radar`, this is test infrastructure (ADR-006): it takes exact
ground truth and degrades it the way a camera and detector would. It reports the
image column ``u_px`` of each detection, in pixels, exactly as a detector would
(ADR-022); the tracker decides what a column implies.

**Projection, derived independently of the tracker's model.** The tracker's model
(:mod:`mstt.tracking.camera_model`) works through angles: ``u = c_x - f_x tan(alpha)``.
This module uses the textbook pinhole projection instead, with no angle at all. The
target's offset from the camera is split into a distance *forward* along the optical
axis and a distance to the camera's *left*::

    forward = dx cos(psi) + dy sin(psi)
    left    = -dx sin(psi) + dy cos(psi)
    u       = c_x - f_x * left / forward

The two are the same function, since ``left / forward = tan(alpha)``. They are written
differently on purpose: if the simulator called the tracker's model, a mistake in it
would be reproduced in the truth it is scored against, and the NIS check would pass a
filter that is wrong. Two independent derivations that agree are evidence; one used
twice is not.

**What the camera can see.** A target is a detection opportunity when it is in front
of the camera, projects inside the image, and is within ``max_range_m``. A detection
whose noisy column falls outside the image is dropped: a detector cannot report a
column that is not in its own picture.

**False alarms** are Poisson in number and uniform across the image's columns, the
image-plane equivalent of the radar's uniform-per-cell clutter.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from mstt.sensors.measurement import Measurement
from mstt.sensors.radar import FALSE_ALARM_TARGET_ID, ScanResult
from mstt.sim.world import WorldState


@dataclass(frozen=True)
class CameraConfig:
    """Parameters of a simulated camera and its detector.

    Attributes:
        sensor_id: Instance name, e.g. ``camera_0``.
        position_m: Camera location in the world frame.
        boresight_deg: Direction the optical axis points, counter-clockwise from
            East. Degrees because a human writes it; :attr:`boresight_rad` is used
            everywhere else.
        focal_length_px: ``f_x``, the focal length expressed in pixels.
        principal_point_px: ``c_x``, the column the optical axis passes through.
        image_width_px: Columns run from 0 to this.
        update_rate_hz: Frames per second. Must divide the simulation rate evenly.
        column_noise_px: Standard deviation of the detector's column error, pixels.
        detection_probability: Chance a visible target is reported in a frame.
        false_alarm_rate_per_scan: Mean number of spurious detections per frame.
        max_range_m: Beyond this a target is too small to detect.
    """

    sensor_id: str
    position_m: tuple[float, float]
    boresight_deg: float
    focal_length_px: float
    principal_point_px: float
    image_width_px: float
    update_rate_hz: float
    column_noise_px: float
    detection_probability: float
    false_alarm_rate_per_scan: float
    max_range_m: float

    def __post_init__(self) -> None:
        name = self.sensor_id
        if not math.isfinite(self.boresight_deg):
            raise ValueError(f"{name}: boresight_deg must be finite")
        if not self.focal_length_px > 0.0:
            raise ValueError(f"{name}: focal_length_px must be positive")
        if not self.image_width_px > 0.0:
            raise ValueError(f"{name}: image_width_px must be positive")
        if not 0.0 <= self.principal_point_px <= self.image_width_px:
            raise ValueError(f"{name}: principal_point_px must lie in [0, image_width_px]")
        if not self.update_rate_hz > 0.0:
            raise ValueError(f"{name}: update_rate_hz must be positive")
        if not self.column_noise_px > 0.0:
            # Positive, not merely non-negative as for the radar: the tracker's R is
            # this squared, and a zero R makes a column a perfect measurement, which
            # no detector is and which the filter cannot represent.
            raise ValueError(f"{name}: column_noise_px must be positive")
        if not 0.0 <= self.detection_probability <= 1.0:
            raise ValueError(f"{name}: detection_probability must lie in [0, 1]")
        if not self.false_alarm_rate_per_scan >= 0.0:
            raise ValueError(f"{name}: false_alarm_rate_per_scan must be non-negative")
        if not self.max_range_m > 0.0:
            raise ValueError(f"{name}: max_range_m must be positive")

    @property
    def boresight_rad(self) -> float:
        return math.radians(self.boresight_deg)

    @property
    def covariance(self) -> np.ndarray:
        """R: the column variance, px^2, as a 1x1 matrix."""
        return np.array([[self.column_noise_px**2]])

    def as_run_summary_entry(self) -> dict[str, float | list[float]]:
        """What the tracker needs to rebuild this camera, in machine units (radians)."""
        return {
            "position_m": [float(v) for v in self.position_m],
            "boresight_rad": self.boresight_rad,
            "focal_length_px": float(self.focal_length_px),
            "principal_point_px": float(self.principal_point_px),
            "image_width_px": float(self.image_width_px),
        }


class CameraSensor:
    """Generates noisy image-column detections from ground truth."""

    SENSOR_TYPE = "camera"
    FRAME = "image"

    def __init__(self, config: CameraConfig, rng: np.random.Generator) -> None:
        self.config = config
        self._rng = rng

    def scan_step_interval(self, dt_s: float) -> int:
        """Simulation steps between frames; as for the radar, an exact divisor."""
        period_s = 1.0 / self.config.update_rate_hz
        steps = round(period_s / dt_s)
        if steps < 1 or abs(steps * dt_s - period_s) > 1e-9:
            raise ValueError(
                f"{self.config.sensor_id}: frame period {period_s:g} s is not a whole "
                f"number of simulation timesteps of {dt_s:g} s"
            )
        return steps

    def true_column_px(self, x_m: float, y_m: float) -> float | None:
        """Where a point projects, or None if the camera cannot image it.

        None for a point behind the camera (``forward <= 0``), outside the image, or
        beyond ``max_range_m``.
        """
        config = self.config
        dx = x_m - config.position_m[0]
        dy = y_m - config.position_m[1]
        if math.hypot(dx, dy) > config.max_range_m:
            return None
        psi = config.boresight_rad
        forward = dx * math.cos(psi) + dy * math.sin(psi)
        left = -dx * math.sin(psi) + dy * math.cos(psi)
        if not forward > 0.0:
            return None
        column = config.principal_point_px - config.focal_length_px * left / forward
        if not 0.0 <= column <= config.image_width_px:
            return None
        return column

    def detection_opportunities(self, state: WorldState) -> int:
        """Targets this camera could have reported, before detection probability."""
        return sum(1 for t in state.targets if self.true_column_px(t.x_m, t.y_m) is not None)

    def scan(self, state: WorldState, first_meas_id: int) -> ScanResult:
        """One frame's detections, shuffled so their order says nothing about origin."""
        detections: list[tuple[float, int]] = []
        for target in sorted(state.targets, key=lambda t: t.target_id):
            column = self.true_column_px(target.x_m, target.y_m)
            if column is None:
                continue
            if self._rng.random() > self.config.detection_probability:
                continue
            noisy = column + float(self._rng.normal(0.0, self.config.column_noise_px))
            if 0.0 <= noisy <= self.config.image_width_px:
                detections.append((noisy, target.target_id))

        count = int(self._rng.poisson(self.config.false_alarm_rate_per_scan))
        detections.extend(
            (float(self._rng.uniform(0.0, self.config.image_width_px)), FALSE_ALARM_TARGET_ID)
            for _ in range(count)
        )
        self._rng.shuffle(detections)

        measurements = []
        truth_ids = []
        for offset, (column, target_id) in enumerate(detections):
            measurements.append(
                Measurement(
                    meas_id=first_meas_id + offset,
                    t_s=state.t_s,
                    sensor_id=self.config.sensor_id,
                    sensor_type=self.SENSOR_TYPE,
                    frame=self.FRAME,
                    values={"u_px": column},
                    covariance=self.config.covariance,
                )
            )
            truth_ids.append(target_id)
        return ScanResult(tuple(measurements), tuple(truth_ids))
