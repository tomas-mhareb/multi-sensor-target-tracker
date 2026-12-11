"""Motion models used to propagate ground-truth target state.

Both models here are expressed as explicit state-transition matrices rather than as
scalar arithmetic. The constant-velocity operator appears again in the Kalman filter's
prediction step (V0.3): the simulator applies F to propagate truth, and the filter
applies the identical F to predict an estimate. Writing it once, as a matrix, keeps
that shared structure visible.

The coordinated-turn operator added in V0.4 is deliberately **not** shared with the
filter. The filter continues to assume constant velocity while the simulated target
turns, which is the point: V0.4 exists to measure how a constant-velocity filter copes
with model error it was never told about, and to tune the process noise against a
manoeuvre that actually occurs. See ADR-013.

Frame and unit conventions are defined in docs/conventions.md. In short: state is
[x_m, y_m, vx_mps, vy_mps] in an East-North world frame, SI units throughout, and a
positive turn rate is counter-clockwise, matching the angle convention.
"""

from __future__ import annotations

import numpy as np

STATE_DIM = 4
"""Size of the 2D constant-velocity state vector."""

IDX_X = 0
IDX_Y = 1
IDX_VX = 2
IDX_VY = 3

STATE_FIELDS = ("x_m", "y_m", "vx_mps", "vy_mps")
"""Names of the state elements, in index order. Used for CSV headers and diagnostics."""


def constant_velocity_transition(dt_s: float) -> np.ndarray:
    """Build the state-transition matrix F for a constant-velocity target.

    Applying F advances the state by ``dt_s`` seconds::

        x_next = F @ x

    The matrix is the identity with two off-diagonal terms, which are the only
    coupling in the model and encode the single physical statement that position
    is the integral of velocity:

        [1  0  dt  0 ]     new_x  = x + vx*dt
        [0  1  0   dt]     new_y  = y + vy*dt
        [0  0  1   0 ]     new_vx = vx      (constant)
        [0  0  0   1 ]     new_vy = vy      (constant)

    Args:
        dt_s: Timestep in seconds. Must be strictly positive.

    Returns:
        A ``(4, 4)`` transition matrix.

    Raises:
        ValueError: If ``dt_s`` is not strictly positive. A zero or negative
            timestep indicates a malformed scenario rather than an edge case
            worth supporting, so it fails loudly at the source.
    """
    if dt_s <= 0.0:
        raise ValueError(f"dt_s must be strictly positive, got {dt_s!r}")

    transition = np.eye(STATE_DIM)
    transition[IDX_X, IDX_VX] = dt_s
    transition[IDX_Y, IDX_VY] = dt_s
    return transition


def coordinated_turn_transition(dt_s: float, turn_rate_radps: float) -> np.ndarray:
    """Build the state-transition matrix for a target turning at a constant rate.

    A coordinated turn rotates the velocity vector at a constant angular rate while
    leaving its magnitude unchanged, so the target flies a circular arc at constant
    speed. That is what an aircraft or a multirotor doing a steady turn actually does,
    and it is the canonical manoeuvre model in the tracking literature.

    With ``a = turn_rate_radps * dt_s``::

        [1  0   sin(a)/w      -(1-cos(a))/w ]
        [0  1   (1-cos(a))/w   sin(a)/w     ]
        [0  0   cos(a)        -sin(a)       ]
        [0  0   sin(a)         cos(a)       ]

    The lower-right block is a rotation by ``a``, which is why speed is preserved
    exactly. The upper-right block is the integral of that rotating velocity over the
    step, so position follows the arc rather than the chord -- the difference matters
    at the 0.1 s timestep used here only in the last few decimal places, but it means
    truth is the exact solution of the model rather than a discretization of it, which
    is what keeps SYS-003's exactness argument intact.

    Args:
        dt_s: Timestep in seconds. Must be strictly positive.
        turn_rate_radps: Angular rate in radians per second. **Positive is
            counter-clockwise**, matching the angle convention of
            docs/conventions.md section 2. Zero is permitted and yields exactly the
            constant-velocity matrix.

    Returns:
        A ``(4, 4)`` transition matrix.

    Raises:
        ValueError: If ``dt_s`` is not strictly positive, or the turn rate is not
            finite.

    Note:
        **Why this is not written as the textbook formula.** Evaluating
        ``sin(a) / w`` directly divides by zero at ``w = 0`` and loses precision for
        small ``w``, and ``1 - cos(a)`` cancels catastrophically for small ``a`` --
        at ``a = 1e-8`` the subtraction discards every significant digit. Both terms
        are therefore written through ``sinc``:

            sin(a)/w       = dt * sinc(a / pi)
            (1 - cos(a))/w = dt * (a/2) * sinc(a / (2*pi))^2

        using the identity ``1 - cos(a) = 2 sin^2(a/2)``. Both forms are exact at
        ``w = 0`` and well conditioned near it, and neither needs a branch -- a branch
        on a tolerance would make the model discontinuous at whatever value the
        tolerance happened to be.
    """
    if dt_s <= 0.0:
        raise ValueError(f"dt_s must be strictly positive, got {dt_s!r}")
    if not np.isfinite(turn_rate_radps):
        raise ValueError(f"turn_rate_radps must be finite, got {turn_rate_radps!r}")

    angle = turn_rate_radps * dt_s
    # numpy's sinc is the normalized one, sinc(z) = sin(pi z) / (pi z), hence the
    # division by pi in each argument.
    sin_over_rate = dt_s * np.sinc(angle / np.pi)
    one_minus_cos_over_rate = dt_s * (angle / 2.0) * np.sinc(angle / (2.0 * np.pi)) ** 2

    transition = np.eye(STATE_DIM)
    transition[IDX_X, IDX_VX] = sin_over_rate
    transition[IDX_X, IDX_VY] = -one_minus_cos_over_rate
    transition[IDX_Y, IDX_VX] = one_minus_cos_over_rate
    transition[IDX_Y, IDX_VY] = sin_over_rate
    transition[IDX_VX, IDX_VX] = np.cos(angle)
    transition[IDX_VX, IDX_VY] = -np.sin(angle)
    transition[IDX_VY, IDX_VX] = np.sin(angle)
    transition[IDX_VY, IDX_VY] = np.cos(angle)
    return transition


def turn_radius_m(speed_mps: float, turn_rate_radps: float) -> float:
    """Radius of the arc a target at ``speed_mps`` flies at ``turn_rate_radps``.

    ``r = v / |w|``. Used when authoring scenarios: a turn rate is hard to picture,
    and a radius is not. A 20 m/s target at 10 deg/s flies a 115 m radius, which is a
    brisk but unremarkable manoeuvre for a small drone.

    Returns:
        Infinity for a zero turn rate, which is the correct answer: a straight line is
        a circle of infinite radius.
    """
    if turn_rate_radps == 0.0:
        return float("inf")
    return abs(speed_mps / turn_rate_radps)


def propagate(state: np.ndarray, transition: np.ndarray) -> np.ndarray:
    """Advance a state vector by one application of a transition matrix.

    Args:
        state: A ``(4,)`` state vector ``[x_m, y_m, vx_mps, vy_mps]``.
        transition: A ``(4, 4)`` transition matrix, e.g. from
            :func:`constant_velocity_transition`.

    Returns:
        A new ``(4,)`` state vector. The input is not modified, so callers cannot
        accidentally alias propagated state across targets or timesteps.
    """
    if state.shape != (STATE_DIM,):
        raise ValueError(f"state must have shape ({STATE_DIM},), got {state.shape}")
    return transition @ state
