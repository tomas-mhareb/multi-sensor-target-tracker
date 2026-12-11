"""Converted-measurement model for a radar (ADR-004).

A radar measures range and bearing; the filter's state is Cartesian. That
relationship is nonlinear, and at V0.3 it is handled by converting each measurement
to Cartesian *before* the filter sees it, which leaves the filter itself linear with
the trivial measurement matrix::

    H = [[1, 0, 0, 0],
         [0, 1, 0, 0]]

Converting the value is the easy half. The hard half is converting the uncertainty,
and skipping it is the single most common error in this part of a tracker.

Transforming a covariance through a function means sandwiching it with that
function's Jacobian -- the same operation ``P = F P F'`` performs in the predict
step::

    R_xy = J R_rtheta J'

    J = [[cos(theta), -r sin(theta)],
         [sin(theta),  r cos(theta)]]

``J`` holds the partial derivatives of ``x = r cos(theta)`` and ``y = r sin(theta)``
with respect to ``r`` and ``theta``. The result is the radar's wedge-shaped
uncertainty region expressed in world axes: its eigenvalues are exactly the range
variance and the cross-range variance ``(r * sigma_theta)^2``, and its eigenvectors
point along and across the line of sight. For a target 447 m away on a 153 degree
bearing with 2 m range noise and 1 degree bearing noise, the x and y errors are
correlated by 0.825 -- treating ``R`` as diagonal in x and y would discard that
entirely and leave the filter trusting the wrong direction.

The conversion carries a known small bias that grows with range and bearing noise,
because a Gaussian in polar coordinates is not Gaussian in Cartesian ones. At the
noise levels here it is negligible; the extended Kalman filter of V0.9 removes it,
and is introduced then because the bearing-only camera makes conversion impossible
rather than because of this bias.
"""

from __future__ import annotations

import numpy as np

from mstt.sensors.geometry import polar_to_cartesian
from mstt.sensors.measurement import Measurement
from mstt.sim.motion import STATE_DIM

RADAR_VALUE_NAMES = ("range_m", "bearing_rad")
"""The order a radar measurement's values and covariance rows must follow.

Checked rather than assumed. The covariance is square and nearly diagonal, so
swapping the two rows produces a matrix that is still a valid covariance -- it would
simply assert 2 rad^2 of bearing noise and 0.0003 m^2 of range noise, and the filter
would run happily and track nothing.
"""

POSITION_MEASUREMENT_MATRIX = np.array(
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
    ]
)
"""H for a Cartesian position measurement: selects x and y, ignores velocity.

The zeros in the velocity columns are the statement that this sensor cannot measure
velocity at all. The filter still estimates velocity, through the position/velocity
correlations that accumulate in P. See :mod:`mstt.tracking.kalman`.
"""


def polar_to_cartesian_jacobian(range_m: float, bearing_rad: float) -> np.ndarray:
    """Jacobian of the polar-to-Cartesian conversion, evaluated at one measurement.

    Args:
        range_m: Measured range, metres.
        bearing_rad: Measured bearing, radians counter-clockwise from East.

    Returns:
        A ``(2, 2)`` matrix of partial derivatives, rows ``(x, y)`` and columns
        ``(r, theta)``.

    Note:
        Evaluated at the *measured* range and bearing, not the true ones, because the
        true values are unknown. That approximation is what makes this a converted
        measurement rather than an exact transformation.

        The second column scales with ``range_m``, which is the whole asymmetry of a
        radar: an angular error of fixed size subtends an arc that grows with
        distance. At zero range the column vanishes and the bearing carries no
        positional information at all -- correctly so, since bearing is undefined
        there. Scenarios avoid trajectories through a sensor for that reason
        (docs/conventions.md section 1).
    """
    cos_b = np.cos(bearing_rad)
    sin_b = np.sin(bearing_rad)
    return np.array(
        [
            [cos_b, -range_m * sin_b],
            [sin_b, range_m * cos_b],
        ]
    )


def convert_radar_measurement(
    measurement: Measurement,
    sensor_position_m: tuple[float, float],
) -> tuple[np.ndarray, np.ndarray]:
    """Convert a polar radar measurement into a Cartesian position measurement.

    Args:
        measurement: A radar measurement in the ``polar`` frame, with values ordered
            as :data:`RADAR_VALUE_NAMES`.
        sensor_position_m: Where the radar sits in the world frame. A measurement is
            relative to its own sensor, so this offset is required to place it in the
            world; a model that assumed the sensor sat at the origin would produce
            correct geometry for one sensor and silently wrong geometry for every
            other (docs/conventions.md section 1).

    Returns:
        ``(z_xy, R_xy)``: the ``(2,)`` world-frame position and its ``(2, 2)``
        covariance.

    Raises:
        ValueError: If the measurement is not a polar radar measurement, or its
            values are not in the expected order.
    """
    if measurement.sensor_type != "radar":
        raise ValueError(
            f"measurement {measurement.meas_id}: expected sensor_type 'radar', "
            f"got {measurement.sensor_type!r}"
        )
    if measurement.frame != "polar":
        raise ValueError(
            f"measurement {measurement.meas_id}: expected frame 'polar', got {measurement.frame!r}"
        )
    if measurement.value_names != RADAR_VALUE_NAMES:
        raise ValueError(
            f"measurement {measurement.meas_id}: expected values ordered "
            f"{RADAR_VALUE_NAMES}, got {measurement.value_names}"
        )

    range_m = measurement.values["range_m"]
    bearing_rad = measurement.values["bearing_rad"]

    offset_x_m, offset_y_m = polar_to_cartesian(range_m, bearing_rad)
    position = np.array(
        [
            sensor_position_m[0] + float(offset_x_m),
            sensor_position_m[1] + float(offset_y_m),
        ]
    )

    jacobian = polar_to_cartesian_jacobian(range_m, bearing_rad)
    covariance = jacobian @ measurement.covariance @ jacobian.T
    # Symmetric by construction up to rounding; made exactly so, because the
    # eigendecomposition used to draw covariance ellipses requires it.
    covariance = 0.5 * (covariance + covariance.T)

    return position, covariance


def measurement_matrix() -> np.ndarray:
    """A copy of H, so callers cannot mutate the module-level constant."""
    return POSITION_MEASUREMENT_MATRIX.copy()


def state_dim() -> int:
    """The state dimension H is built against. Re-exported for symmetry with C++."""
    return STATE_DIM
