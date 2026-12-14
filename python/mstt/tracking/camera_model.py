"""Pinhole camera measurement model: a target's image column, in pixels (V0.9).

A camera does not report a bearing. It reports where in the image a target appears,
and for a 2D tracker the useful coordinate is the column, ``u``, in pixels. The
measurement is carried in ``measurements.jsonl`` exactly as the sensor produced it,
and the tracker models it here (ADR-022). Pixel noise from a detector is roughly
Gaussian in pixels, so modelling the measurement in pixels keeps ``R`` honest at
every column rather than only near the centre of the image.

A camera at ``(s_x, s_y)`` points along its boresight ``psi`` (counter-clockwise from
East, like every angle in the project) and has focal length ``f_x`` and principal
point ``c_x``, both in pixels. A target at bearing ``theta`` from the camera is
``alpha`` off the boresight::

    alpha = wrap(theta - psi)             positive to the camera's left
    u     = c_x - f_x tan(alpha)

Columns increase to the right of the image, and the camera's left is
counter-clockwise, so a target left of the boresight lands left of centre: hence the
minus sign. Inverted, this is ADR-003's ``atan2(u - c_x, f_x)``, the angle measured
clockwise from the boresight.

``h`` is the bearing model of :mod:`mstt.tracking.bearing_model` followed by one more
nonlinear step, so its Jacobian follows by the chain rule::

    du/dalpha = -f_x / cos^2(alpha)
    H_u       = du/dalpha * H_theta

At the centre of the image ``cos(alpha) = 1`` and a pixel of noise is ``1 / f_x``
radians of bearing. Towards the edges the same pixel spans less angle -- the
``cos^2`` -- which a bearing model with one fixed variance would get wrong.

A prediction the camera could not image is refused rather than modelled: behind the
camera (``cos(alpha) <= 0``), where ``tan`` would return a column mirrored through the
centre, or beside it, at a column outside ``[0, width]``. The second refusal is not
tidiness. Towards 90 degrees off the boresight the innovation grows as
``1 / cos(alpha)`` but its predicted variance as ``1 / cos^4(alpha)``, so the NIS of
*any* detection tends to zero: measured with ``f_x = 800``, a track predicted 85
degrees off the boresight passes a 0.99 gate against a detection at the very centre of
the image, and is moved 26 m by it. The linearization is meaningless that far from the
prediction. A track the camera cannot see is not a track the camera can update.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from mstt.sensors.geometry import wrap_angle
from mstt.tracking.bearing_model import bearing_jacobian, predicted_bearing_rad
from mstt.tracking.kalman import KalmanFilter, UpdateReport


@dataclass(frozen=True)
class PinholeCamera:
    """Where a camera is, where it points, and its horizontal intrinsics.

    Attributes:
        position_m: ``(s_x, s_y)`` in the world frame.
        boresight_rad: ``psi``, the direction the optical axis points,
            counter-clockwise from East.
        focal_length_px: ``f_x``, the focal length expressed in pixels.
        principal_point_px: ``c_x``, the column the optical axis passes through.
        image_width_px: Columns run from 0 to this; a column outside is off the image.
    """

    position_m: tuple[float, float]
    boresight_rad: float
    focal_length_px: float
    principal_point_px: float
    image_width_px: float

    def __post_init__(self) -> None:
        if not self.focal_length_px > 0.0:
            raise ValueError(f"focal_length_px must be positive, got {self.focal_length_px!r}")
        if not math.isfinite(self.principal_point_px):
            raise ValueError(f"principal_point_px must be finite, got {self.principal_point_px!r}")
        if not self.image_width_px > 0.0 or not math.isfinite(self.image_width_px):
            raise ValueError(f"image_width_px must be positive, got {self.image_width_px!r}")
        if not 0.0 <= self.principal_point_px <= self.image_width_px:
            raise ValueError(
                f"principal_point_px {self.principal_point_px!r} lies outside the image "
                f"[0, {self.image_width_px!r}]"
            )
        if not math.isfinite(self.boresight_rad):
            raise ValueError(f"boresight_rad must be finite, got {self.boresight_rad!r}")

    @property
    def position(self) -> np.ndarray:
        return np.asarray(self.position_m, dtype=np.float64)


def off_boresight_rad(state: np.ndarray, camera: PinholeCamera) -> float:
    """``alpha``: the target's angle from the optical axis, positive to the left.

    Raises:
        ValueError: If the target is behind the camera, or on top of it.
    """
    alpha_rad = float(
        wrap_angle(predicted_bearing_rad(state, camera.position) - camera.boresight_rad)
    )
    if not math.cos(alpha_rad) > 0.0:
        raise ValueError(
            f"target is {math.degrees(alpha_rad):.1f} deg off the boresight, behind the "
            "camera; it has no image column"
        )
    return alpha_rad


def predicted_column_px(state: np.ndarray, camera: PinholeCamera) -> float:
    """``h(x)``: the image column at which the camera would see the state's position.

    Raises:
        ValueError: If the position is behind the camera, on top of it, or off the
            side of the image.
    """
    alpha_rad = off_boresight_rad(state, camera)
    column_px = camera.principal_point_px - camera.focal_length_px * math.tan(alpha_rad)
    if not 0.0 <= column_px <= camera.image_width_px:
        raise ValueError(
            f"target is at column {column_px:.1f}, outside the image [0, "
            f"{camera.image_width_px:g}]: outside the field of view"
        )
    return column_px


def column_jacobian(state: np.ndarray, camera: PinholeCamera) -> np.ndarray:
    """The ``(1, 4)`` Jacobian of :func:`predicted_column_px` at ``state``.

    Refuses exactly what :func:`predicted_column_px` refuses: a slope at a point the
    model does not cover would be a slope of nothing.
    """
    predicted_column_px(state, camera)
    alpha_rad = off_boresight_rad(state, camera)
    column_per_rad = -camera.focal_length_px / math.cos(alpha_rad) ** 2
    return column_per_rad * bearing_jacobian(state, camera.position)


def update_with_column(
    kalman: KalmanFilter,
    measured_column_px: float,
    column_variance_px2: float,
    camera: PinholeCamera,
) -> UpdateReport:
    """One extended Kalman filter update with an image-column measurement.

    No wrap is needed anywhere. The innovation is a difference of columns, a position
    on a line rather than an angle; and ``tan`` and ``cos`` repeat every ``2 pi``, so
    ``theta - psi`` gives the same column wrapped or not. :func:`off_boresight_rad`
    wraps it only so that ``alpha`` reads as an angle in ``[-pi, pi]`` when reported.

    Args:
        kalman: The track's filter, already predicted to the measurement's time.
        measured_column_px: ``z``, the detected column, in pixels.
        column_variance_px2: ``R``, the column variance in px^2.
        camera: The camera that measured it.

    Returns:
        The update's diagnostics. Its NIS has one degree of freedom.

    Raises:
        ValueError: If the variance is not positive, or the predicted position is
            one the camera could not image. The filter is left untouched.
    """
    if not column_variance_px2 > 0.0:
        raise ValueError(f"column_variance_px2 must be positive, got {column_variance_px2!r}")
    state = kalman.state
    return kalman.update_with_innovation(
        np.array([measured_column_px - predicted_column_px(state, camera)]),
        column_jacobian(state, camera),
        np.array([[column_variance_px2]]),
    )
