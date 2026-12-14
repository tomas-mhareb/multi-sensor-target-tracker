"""Bearing-only measurement model: the camera's, and the first nonlinear one (ADR-003).

A camera measures the direction to a target and nothing about its distance. The
filter's state is Cartesian, and the direction from a sensor at ``(s_x, s_y)`` to a
target at ``(x, y)`` is::

    h(x) = atan2(y - s_y, x - s_x)

A radar measurement can be converted to Cartesian before the filter sees it
(:mod:`mstt.tracking.radar_model`). A bearing cannot: with no range there is no point
to convert to, only a ray. So the filter must compare the measurement with ``h``
evaluated at its prediction, and since ``h`` is not linear there is no fixed ``H``.
The extended Kalman filter (ADR-004) replaces ``H`` with the Jacobian of ``h`` -- its
slope -- at the predicted state::

    dx = x - s_x,   dy = y - s_y,   r^2 = dx^2 + dy^2

    H = [ -dy / r^2,   dx / r^2,   0,   0 ]

Two properties of that row are the whole story of what a camera adds to a radar:

* It is perpendicular to the line of sight. ``(-dy, dx)`` is the line-of-sight
  direction ``(dx, dy)`` turned through 90 degrees, so a bearing corrects position
  across the line of sight and never along it. A bearing update shrinks the
  uncertainty ellipse in one direction only.
* Its size is ``1 / r``. At long range a given angle spans more metres, so the same
  bearing precision is worth less position precision.

The innovation is ``z - h(x)`` wrapped to ``[-pi, +pi]`` (docs/conventions.md, section
2). For a target near due West the measured and predicted bearings can sit either side
of the discontinuity, and the unwrapped difference is then nearly ``2 pi``: the filter
would read a few hundredths of a degree as a full turn.

Linearizing is an approximation, good while the position uncertainty is small compared
with the range. A track whose uncertainty is comparable to its distance from the camera
is outside what this model can represent honestly; the per-sensor NIS check is what
shows when that happens.
"""

from __future__ import annotations

import math

import numpy as np

from mstt.sensors.geometry import wrap_angle
from mstt.sim.motion import IDX_X, IDX_Y, STATE_DIM
from mstt.tracking.kalman import KalmanFilter, UpdateReport

MIN_BEARING_RANGE_M = 1e-6
"""Closest a predicted target may be to the sensor for a bearing to be modelled.

Bearing is undefined at zero range and the Jacobian grows as ``1 / r``, so a target
predicted on top of the camera has no meaningful bearing (docs/conventions.md, section
1). Rejected rather than clamped: a clamped Jacobian would apply an arbitrary
correction in an arbitrary direction.
"""


def _offset(state: np.ndarray, sensor_position_m: np.ndarray) -> tuple[float, float, float]:
    """Return ``(dx, dy, r^2)`` from the sensor to the state's position."""
    state = np.asarray(state, dtype=np.float64)
    sensor_position_m = np.asarray(sensor_position_m, dtype=np.float64)
    if state.shape != (STATE_DIM,):
        raise ValueError(f"state must have shape ({STATE_DIM},), got {state.shape}")
    if sensor_position_m.shape != (2,):
        raise ValueError(f"sensor_position_m must have shape (2,), got {sensor_position_m.shape}")

    dx_m = float(state[IDX_X] - sensor_position_m[0])
    dy_m = float(state[IDX_Y] - sensor_position_m[1])
    range_sq_m2 = dx_m * dx_m + dy_m * dy_m
    if not math.sqrt(range_sq_m2) >= MIN_BEARING_RANGE_M:
        raise ValueError(
            f"predicted target is {math.sqrt(range_sq_m2)!r} m from the sensor; a bearing "
            f"is undefined closer than {MIN_BEARING_RANGE_M} m"
        )
    return dx_m, dy_m, range_sq_m2


def predicted_bearing_rad(state: np.ndarray, sensor_position_m: np.ndarray) -> float:
    """``h(x)``: the bearing at which a sensor would see the state's position."""
    dx_m, dy_m, _ = _offset(state, sensor_position_m)
    return math.atan2(dy_m, dx_m)


def bearing_jacobian(state: np.ndarray, sensor_position_m: np.ndarray) -> np.ndarray:
    """The ``(1, 4)`` Jacobian of :func:`predicted_bearing_rad` at ``state``.

    Velocity columns are zero: a single bearing says nothing about how fast the target
    moves. As with radar, velocity is learned through the position/velocity terms of
    ``P`` rather than measured.
    """
    dx_m, dy_m, range_sq_m2 = _offset(state, sensor_position_m)
    jacobian = np.zeros((1, STATE_DIM))
    jacobian[0, IDX_X] = -dy_m / range_sq_m2
    jacobian[0, IDX_Y] = dx_m / range_sq_m2
    return jacobian


def bearing_innovation_rad(
    measured_bearing_rad: float, state: np.ndarray, sensor_position_m: np.ndarray
) -> float:
    """``wrap(z - h(x))``: the measured bearing minus the predicted one, wrapped."""
    return float(wrap_angle(measured_bearing_rad - predicted_bearing_rad(state, sensor_position_m)))


def update_with_bearing(
    kalman: KalmanFilter,
    measured_bearing_rad: float,
    bearing_variance_rad2: float,
    sensor_position_m: np.ndarray,
) -> UpdateReport:
    """One extended Kalman filter update with a bearing measurement.

    The innovation and Jacobian are both evaluated at the *predicted* state, before the
    update moves it -- the first-order Taylor expansion of ``h`` about the prediction.

    Args:
        kalman: The track's filter, already predicted to the measurement's time.
        measured_bearing_rad: ``z``, counter-clockwise from East, in radians.
        bearing_variance_rad2: ``R``, the bearing variance in rad^2.
        sensor_position_m: ``(s_x, s_y)`` of the sensor that measured it.

    Returns:
        The update's diagnostics. Its NIS has one degree of freedom, not two.

    Raises:
        ValueError: If the variance is not positive, or the predicted position is
            within :data:`MIN_BEARING_RANGE_M` of the sensor.
    """
    if not bearing_variance_rad2 > 0.0:
        raise ValueError(f"bearing_variance_rad2 must be positive, got {bearing_variance_rad2!r}")
    state = kalman.state
    return kalman.update_with_innovation(
        np.array([bearing_innovation_rad(measured_bearing_rad, state, sensor_position_m)]),
        bearing_jacobian(state, sensor_position_m),
        np.array([[bearing_variance_rad2]]),
    )
