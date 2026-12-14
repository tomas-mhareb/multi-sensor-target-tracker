"""Linear Kalman filter: the reference implementation (ADR-009).

The filter maintains a belief about a target expressed as a Gaussian: a mean state
``x`` and a covariance ``P``. One cycle has two halves.

**Predict** moves the belief forward in time using the motion model, and inflates it,
because a model is never exactly right::

    x = F x
    P = F P F' + Q

**Update** folds in a measurement, weighting model against sensor by their relative
uncertainty::

    nu = z - H x                 innovation: what the sensor saw minus what we expected
    S  = H P H' + R              how large that disagreement should be
    K  = P H' S^-1               gain: the fraction of the disagreement to believe
    x  = x + K nu
    P  = (I - K H) P (I - K H)' + K R K'

The one-dimensional case is the whole idea: with scalar P and R the gain is
``P / (P + R)``, and the posterior variance ``P R / (P + R)`` is smaller than either
input. That is also why fusing two sensors helps, provided both state their
uncertainty honestly. :func:`normalized_innovation_squared` is how that honesty is
checked rather than assumed.

Velocity is never measured by a radar -- ``H`` has zeros in its velocity columns --
yet the filter estimates it. The mechanism is the off-diagonal position/velocity
terms of ``P``, created on every predict step by the ``dt`` entries of ``F`` and
``Q``. Because ``K = P H' S^-1`` and ``P`` has those terms, ``K`` has non-zero
velocity rows, so a position surprise corrects the velocity too.

Conventions are fixed by docs/conventions.md: state is ``[x_m, y_m, vx_mps, vy_mps]``
in an East-North frame, SI units throughout.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from mstt.sim.motion import IDX_VX, IDX_VY, IDX_X, IDX_Y, STATE_DIM, constant_velocity_transition

NIS_DOF_POSITION = 2
"""Degrees of freedom of the NIS statistic for a 2D position measurement."""

NEES_DOF = STATE_DIM
"""Degrees of freedom of the NEES statistic: one per state element."""


def process_noise_cv(dt_s: float, intensity_mps3: float) -> np.ndarray:
    """Process noise covariance Q for the continuous white-noise-acceleration model.

    Q answers "how wrong can the constant-velocity model be over ``dt_s`` seconds?"
    The answer is modelled as an unknown acceleration acting on each axis
    independently, with spectral intensity ``intensity_mps3``. Integrating that
    acceleration twice gives, per axis::

        Q_axis = q * [[dt^3 / 3, dt^2 / 2],
                      [dt^2 / 2, dt      ]]

    The off-diagonal term is the point of the model, not a detail: an unmodelled
    acceleration corrupts position and velocity *together*, and a diagonal Q would
    assert they go wrong independently.

    Args:
        dt_s: Prediction interval, seconds. Must be strictly positive.
        intensity_mps3: Acceleration noise intensity ``q``, in m^2/s^3. Larger values
            make the filter trust its own motion model less and the sensor more.

    Returns:
        A ``(4, 4)`` symmetric positive-semidefinite matrix.

    Raises:
        ValueError: If ``dt_s`` is not strictly positive, or ``intensity_mps3`` is
            negative. A negative intensity would produce a covariance that is not a
            covariance, and the filter would diverge without raising anything.

    Note:
        **Why the continuous model rather than the discrete piecewise-constant one.**
        The discrete model holds a single random acceleration fixed across a step,
        giving ``q * [[dt^4/4, dt^3/2], [dt^3/2, dt^2]]``. It is equally defensible in
        principle but it is not invariant to how time is divided: predicting one
        0.2 s step yields exactly 1.6 times the position variance of two 0.1 s steps.

        Under ADR-001 the engine runs one update per measurement timestamp, so the
        interval varies -- missed detections skip steps, and from V0.9 a camera runs
        at a different rate from the radar. A Q whose answer depends on how the
        timeline happens to be sliced would make the same physics produce different
        covariances. The continuous model is additive under subdivision exactly, which
        is verified in ``test_kalman.py``. See ADR-010.
    """
    if dt_s <= 0.0:
        raise ValueError(f"dt_s must be strictly positive, got {dt_s!r}")
    if intensity_mps3 < 0.0:
        raise ValueError(f"intensity_mps3 must be non-negative, got {intensity_mps3!r}")

    position_var = intensity_mps3 * dt_s**3 / 3.0
    cross_var = intensity_mps3 * dt_s**2 / 2.0
    velocity_var = intensity_mps3 * dt_s

    noise = np.zeros((STATE_DIM, STATE_DIM))
    noise[IDX_X, IDX_X] = position_var
    noise[IDX_Y, IDX_Y] = position_var
    noise[IDX_VX, IDX_VX] = velocity_var
    noise[IDX_VY, IDX_VY] = velocity_var
    noise[IDX_X, IDX_VX] = noise[IDX_VX, IDX_X] = cross_var
    noise[IDX_Y, IDX_VY] = noise[IDX_VY, IDX_Y] = cross_var
    return noise


def initial_covariance(position_covariance: np.ndarray, velocity_sigma_mps: float) -> np.ndarray:
    """Build the covariance for a track started from a single position measurement.

    A single measurement constrains position and says nothing at all about velocity,
    so the velocity block is seeded from a stated prior on target speed rather than
    from data. Position and velocity are uncorrelated at this instant; the filter
    creates the correlation itself on the first predict step.

    Args:
        position_covariance: The measurement's ``(2, 2)`` covariance in world
            Cartesian coordinates, from the converted radar measurement.
        velocity_sigma_mps: One-sigma prior on each velocity component. Should cover
            the fastest target the scenario contains: too small and the filter will
            refuse to believe the target is moving for the first several updates.

    Returns:
        A ``(4, 4)`` block-diagonal covariance.

    Raises:
        ValueError: If the position covariance is not ``(2, 2)``, or the velocity
            sigma is not strictly positive. A zero velocity sigma claims the initial
            velocity is known exactly, which would stop the filter ever correcting it.
    """
    position_covariance = np.asarray(position_covariance, dtype=np.float64)
    if position_covariance.shape != (2, 2):
        raise ValueError(f"position_covariance must be (2, 2), got {position_covariance.shape}")
    if velocity_sigma_mps <= 0.0:
        raise ValueError(
            f"velocity_sigma_mps must be strictly positive, got {velocity_sigma_mps!r}"
        )

    covariance = np.zeros((STATE_DIM, STATE_DIM))
    covariance[np.ix_([IDX_X, IDX_Y], [IDX_X, IDX_Y])] = position_covariance
    covariance[IDX_VX, IDX_VX] = velocity_sigma_mps**2
    covariance[IDX_VY, IDX_VY] = velocity_sigma_mps**2
    return covariance


def normalized_innovation_squared(
    innovation: np.ndarray, innovation_covariance: np.ndarray
) -> float:
    """NIS: the squared innovation measured in units of its own predicted size.

    ``nis = nu' S^-1 nu``. If the filter's uncertainties are honest, this is a
    chi-squared sample with one degree of freedom per measured dimension, so for a 2D
    position measurement its long-run mean is 2.

    A mean well above 2 means the filter is overconfident -- Q or R is too small, the
    innovations are bigger than S admits, and the filter will eventually reject or
    ignore good measurements. Well below 2 means it is underconfident and is throwing
    away precision it has. This turns "the track looks about right" into a number that
    can fail a test. See SYS-006.
    """
    innovation = np.asarray(innovation, dtype=np.float64)
    innovation_covariance = np.asarray(innovation_covariance, dtype=np.float64)
    solved = np.linalg.solve(innovation_covariance, innovation)
    return float(innovation @ solved)


def chi_squared_two_dof_interval(confidence: float = 0.95) -> tuple[float, float]:
    """Two-sided chi-squared interval for 2 degrees of freedom.

    With exactly 2 degrees of freedom the chi-squared CDF has the closed form
    ``1 - exp(-x / 2)``, so the quantile is ``-2 * ln(1 - p)`` and no table or
    special-function library is needed. For 95% confidence the interval is
    ``[0.050636, 7.377759]``.

    Args:
        confidence: Central probability mass to enclose, strictly between 0 and 1.

    Returns:
        ``(lower, upper)`` bounds.
    """
    if not 0.0 < confidence < 1.0:
        raise ValueError(f"confidence must lie in (0, 1), got {confidence!r}")
    tail = (1.0 - confidence) / 2.0
    return -2.0 * math.log(1.0 - tail), -2.0 * math.log(tail)


def chi_squared_two_dof_truncated_moments(gate_probability: float) -> tuple[float, float]:
    r"""Mean and variance of a 2-dof chi-squared variable conditioned on passing a gate.

    **Why this exists, and why ignoring it misreports a correct filter.** A validation
    gate accepts a measurement only when its NIS falls below ``t = -2 ln(1 - p)``. So
    every NIS a gated tracker ever records is a sample from the *truncated*
    distribution, never the full one: the large innovations are not merely absent from
    the average, they were rejected by the very mechanism being measured. The mean of
    what remains is therefore below the nominal ``2.0``, by an amount that depends
    entirely on how tight the gate is -- and judging a filter against ``2.0`` under a
    tight gate reports a defect that is purely an artefact of gating.

    Measured on ``G_single_clean`` at V0.6: the same filter reports a mean NIS of
    1.8717 at ``p = 0.9999`` and 1.7307 at ``p = 0.99``. Taking the 569 innovations
    from the wide-gate run and simply discarding the 7 that exceed the tight gate's
    threshold gives 1.7594, so truncation accounts for almost the whole difference.

    **The mathematics.** For 2 degrees of freedom a chi-squared variable is
    exponential with mean 2, pdf ``f(x) = e^(-x/2) / 2``, so every moment integrates
    in closed form and no special-function library is needed -- the same reason
    :func:`chi_squared_two_dof_interval` is closed form. With ``q = 1 - p``:

    .. math::

        t &= -2 \ln q \\
        E[X \mid X \le t] &= \frac{2 - (t + 2) q}{p} \\
        E[X^2 \mid X \le t] &= \frac{8 - (t^2 + 4t + 8) q}{p}

    Both follow from integrating ``x^k f(x)`` from 0 to ``t`` by parts and dividing by
    ``P(X <= t) = p``. The variance is the second moment less the square of the first.

    At ``p = 0.99`` this gives a mean of 1.906966 against the nominal 2.0, and a
    variance of 3.134472 against the nominal ``2 * dof = 4`` -- so the standard error
    of the mean is narrower too, and using the nominal one would understate how far a
    measured mean has strayed.

    Verified three independent ways: against these closed forms, against a
    forty-million-sample Monte Carlo, and against numerical quadrature of the
    truncated density. All three agree to five decimals.

    Args:
        gate_probability: The gate's acceptance probability ``p``, in (0, 1).

    Returns:
        ``(mean, variance)`` of the truncated distribution.

    Raises:
        ValueError: If the probability does not lie strictly in (0, 1). A gate of 0
            accepts nothing and a gate of 1 has no threshold, and neither is a run.
    """
    if not 0.0 < gate_probability < 1.0:
        raise ValueError(f"gate_probability must lie in (0, 1), got {gate_probability!r}")

    q = 1.0 - gate_probability
    t = -2.0 * math.log(q)
    first = (2.0 - (t + 2.0) * q) / gate_probability
    second = (8.0 - (t * t + 4.0 * t + 8.0) * q) / gate_probability
    return first, second - first * first


def chi_squared_one_dof_truncated_moments(gate_probability: float) -> tuple[float, float]:
    r"""Mean and variance of a 1-dof chi-squared variable conditioned on passing a gate.

    The camera's counterpart of :func:`chi_squared_two_dof_truncated_moments` (V0.9):
    a pixel column's NIS has one degree of freedom, and the same gate truncates it.

    A one-dof chi-squared variable is ``Z^2`` for a standard normal ``Z``, and the gate
    keeps ``|Z| <= a`` with ``a = sqrt(t)``. Integrating by parts against the normal
    density ``phi``, and dividing by ``P(|Z| <= a) = p``:

    .. math::

        E[X \mid X \le t] &= 1 - 2 a \phi(a) / p \\
        E[X^2 \mid X \le t] &= 3 - 2 (a^3 + 3a) \phi(a) / p

    which tend to the ungated 1 and 3 as the gate opens. At ``p = 0.999`` the mean is
    0.988293 and the variance 1.861392. Checked against numerical quadrature of the
    truncated density (agreement to nine decimals at p = 0.99, 0.999 and 0.9999) and
    a forty-million-sample Monte Carlo (within one standard error).

    Raises:
        ValueError: If the probability does not lie strictly in (0, 1).
    """
    if not 0.0 < gate_probability < 1.0:
        raise ValueError(f"gate_probability must lie in (0, 1), got {gate_probability!r}")

    a = math.sqrt(chi_squared_quantile(gate_probability, 1))
    density = math.exp(-0.5 * a * a) / math.sqrt(2.0 * math.pi)
    first = 1.0 - 2.0 * a * density / gate_probability
    second = 3.0 - 2.0 * (a**3 + 3.0 * a) * density / gate_probability
    return first, second - first * first


def normalized_estimation_error_squared(error: np.ndarray, covariance: np.ndarray) -> float:
    """NEES: the squared estimation error measured in units of its own covariance.

    ``nees = (x_hat - x_true)' P^-1 (x_hat - x_true)``. If the filter's covariance is
    an honest description of how wrong its *estimate* is, this is a chi-squared sample
    with one degree of freedom per state element, so its long-run mean is 4.

    **This is not the same check as NIS, and the difference matters.** NIS compares
    each innovation against the size the filter predicted for it, one step ahead, in
    measurement space. NEES compares the actual estimation error against P, in state
    space. A filter can pass NIS and fail NEES: if it lags a manoeuvring target, each
    individual one-step prediction can still be consistent with S while the estimate
    itself is systematically displaced and P does not say so. That was measured at
    V0.4 -- NIS 2.09 against an expected 2.0 while NEES was 9.19 against an expected
    4.0, during the same turns.

    The cost is that NEES needs ground truth, so unlike NIS it cannot run against real
    sensor data. In simulation there is truth, so there is no reason not to check it.

    Args:
        error: ``x_hat - x_true``, the signed estimation error.
        covariance: The filter's P at the same instant.
    """
    error = np.asarray(error, dtype=np.float64)
    covariance = np.asarray(covariance, dtype=np.float64)
    return float(error @ np.linalg.solve(covariance, error))


def chi_squared_quantile(probability: float, degrees_of_freedom: int) -> float:
    """The value a chi-squared variable falls below with the given probability.

    Used two ways in this project, and the difference matters. As a *diagnostic* it
    gives the two-sided interval a NIS or NEES sample should fall inside, which
    answers "is the filter honest?". As a **gate** (V0.5) it gives the one-sided
    threshold a measurement must fall under to be considered for association, which
    answers "could this measurement have come from this track?". Same distribution,
    different question, and a gate wants the upper tail only -- a measurement that
    agrees with the prediction far better than expected is not suspicious.

    Degrees of freedom 1 and any even number are supported; see
    :func:`chi_squared_interval`.
    """
    if degrees_of_freedom <= 0 or (degrees_of_freedom % 2 != 0 and degrees_of_freedom != 1):
        raise ValueError(
            f"degrees_of_freedom must be 1 or positive and even, got {degrees_of_freedom!r}"
        )
    if not 0.0 < probability < 1.0:
        raise ValueError(f"probability must lie in (0, 1), got {probability!r}")

    terms = degrees_of_freedom // 2

    def cdf(x: float) -> float:
        if degrees_of_freedom == 1:
            # The square of one standard normal: P(Z^2 <= x) = erf(sqrt(x / 2)).
            return math.erf(math.sqrt(x / 2.0))
        half = x / 2.0
        total = 0.0
        term = 1.0
        for j in range(terms):
            if j > 0:
                term *= half / j
            total += term
        return 1.0 - math.exp(-half) * total

    low, high = 0.0, 2.0
    while cdf(high) < probability:
        high *= 2.0
    for _ in range(200):
        mid = 0.5 * (low + high)
        if cdf(mid) < probability:
            low = mid
        else:
            high = mid
    return 0.5 * (low + high)


def chi_squared_interval(degrees_of_freedom: int, confidence: float = 0.95) -> tuple[float, float]:
    """Two-sided chi-squared interval for one, or any **even** number of, degrees of freedom.

    For even ``k = 2m`` the CDF has a closed form with no special functions::

        F(x) = 1 - exp(-x/2) * sum_{j=0}^{m-1} (x/2)^j / j!

    It is not invertible in closed form beyond ``k = 2``, so the quantile is found by
    bisection on that expression. Bisection rather than Newton because the derivative
    adds code to gain iterations that are not worth having: fifty halvings of a
    bracket already reach machine precision, and the whole call happens once per run.

    Even degrees of freedom cover NIS over a 2D measurement and NEES over a 4-element
    state. **One degree of freedom was added at V0.9**, for the camera's single pixel
    column, and it needs no special function either: a chi-squared variable with one
    degree of freedom is the square of a standard normal, so ``F(x) = erf(sqrt(x/2))``,
    and ``math.erf`` is in the standard library. Other odd cases would need the
    incomplete gamma function and are still not supported.

    Args:
        degrees_of_freedom: 1, or positive and even.
        confidence: Central probability mass to enclose, strictly between 0 and 1.

    Returns:
        ``(lower, upper)`` bounds. For 2 degrees of freedom this agrees with
        :func:`chi_squared_two_dof_interval`, which is asserted by a test -- the
        analytic result is the check on the iterative one.
    """
    if not 0.0 < confidence < 1.0:
        raise ValueError(f"confidence must lie in (0, 1), got {confidence!r}")

    tail = (1.0 - confidence) / 2.0
    return (
        chi_squared_quantile(tail, degrees_of_freedom),
        chi_squared_quantile(1.0 - tail, degrees_of_freedom),
    )


@dataclass(frozen=True)
class UpdateReport:
    """Diagnostics from one measurement update.

    Returned rather than logged because these are the quantities every later release
    needs: the innovation and its covariance are what V0.5 gates on, and the NIS is
    how SYS-006 is verified.

    Attributes:
        innovation: ``z - H x``, in measurement units.
        innovation_covariance: ``S = H P H' + R``.
        nis: ``nu' S^-1 nu``.
    """

    innovation: np.ndarray
    innovation_covariance: np.ndarray
    nis: float


class KalmanFilter:
    """A linear Kalman filter over the 2D constant-velocity state.

    The filter owns its state and mutates it in place, which is how a real tracker
    behaves: one object per track, advanced as measurements arrive. The ``state`` and
    ``covariance`` properties hand out copies, so a caller that stores the result of
    ``filter.state`` for later comparison gets a snapshot rather than a live alias.
    """

    def __init__(
        self,
        state: np.ndarray,
        covariance: np.ndarray,
        process_noise_intensity_mps3: float,
    ) -> None:
        """
        Args:
            state: Initial ``(4,)`` state ``[x_m, y_m, vx_mps, vy_mps]``.
            covariance: Initial ``(4, 4)`` covariance, symmetric and positive definite.
            process_noise_intensity_mps3: ``q`` for :func:`process_noise_cv`.
        """
        state = np.asarray(state, dtype=np.float64)
        covariance = np.asarray(covariance, dtype=np.float64)

        if state.shape != (STATE_DIM,):
            raise ValueError(f"state must have shape ({STATE_DIM},), got {state.shape}")
        if covariance.shape != (STATE_DIM, STATE_DIM):
            raise ValueError(
                f"covariance must have shape ({STATE_DIM}, {STATE_DIM}), got {covariance.shape}"
            )
        if process_noise_intensity_mps3 < 0.0:
            raise ValueError(
                "process_noise_intensity_mps3 must be non-negative, "
                f"got {process_noise_intensity_mps3!r}"
            )

        self._state = state.copy()
        self._covariance = covariance.copy()
        self.process_noise_intensity_mps3 = float(process_noise_intensity_mps3)

    @property
    def state(self) -> np.ndarray:
        """A copy of the current state estimate."""
        return self._state.copy()

    @property
    def covariance(self) -> np.ndarray:
        """A copy of the current state covariance."""
        return self._covariance.copy()

    def predict(self, dt_s: float) -> None:
        """Advance the estimate by ``dt_s`` seconds.

        Applies ``x = F x`` and ``P = F P F' + Q``. The same ``F`` the simulator uses
        to propagate truth (:func:`mstt.sim.motion.constant_velocity_transition`), so
        the filter's model and the world's model are visibly the same object in the
        one case where they agree.

        Prediction never reduces uncertainty: ``F`` has unit determinant, so it
        reshapes the uncertainty region without shrinking it, and ``Q`` then adds to
        it. A track coasting through missed detections therefore grows steadily less
        certain until the next measurement arrives, which is the correct behaviour and
        is what makes the gain large when it does.
        """
        transition = constant_velocity_transition(dt_s)
        noise = process_noise_cv(dt_s, self.process_noise_intensity_mps3)

        self._state = transition @ self._state
        self._covariance = transition @ self._covariance @ transition.T + noise
        self._symmetrize()

    def update(
        self,
        measurement: np.ndarray,
        measurement_matrix: np.ndarray,
        measurement_covariance: np.ndarray,
    ) -> UpdateReport:
        """Fold one measurement into the estimate.

        Args:
            measurement: The ``(m,)`` measurement vector ``z``.
            measurement_matrix: The ``(m, 4)`` matrix ``H`` mapping state to
                measurement space.
            measurement_covariance: The ``(m, m)`` sensor covariance ``R``.

        Returns:
            Diagnostics for this update, including the NIS.

        Raises:
            ValueError: On any shape mismatch between the three arguments. A silent
                broadcast here would produce a numerically valid but meaningless
                update, which is the hardest kind of bug to find in a filter.
        """
        measurement = np.asarray(measurement, dtype=np.float64)
        measurement_matrix = np.asarray(measurement_matrix, dtype=np.float64)
        measurement_covariance = np.asarray(measurement_covariance, dtype=np.float64)

        if measurement_matrix.ndim != 2 or measurement_matrix.shape[1] != STATE_DIM:
            raise ValueError(
                f"measurement_matrix must have shape (m, {STATE_DIM}), "
                f"got {measurement_matrix.shape}"
            )
        dim = measurement_matrix.shape[0]
        if measurement.shape != (dim,):
            raise ValueError(f"measurement must have shape ({dim},), got {measurement.shape}")
        if measurement_covariance.shape != (dim, dim):
            raise ValueError(
                f"measurement_covariance must have shape ({dim}, {dim}), "
                f"got {measurement_covariance.shape}"
            )

        return self.update_with_innovation(
            measurement - measurement_matrix @ self._state,
            measurement_matrix,
            measurement_covariance,
        )

    def update_with_innovation(
        self,
        innovation: np.ndarray,
        measurement_matrix: np.ndarray,
        measurement_covariance: np.ndarray,
    ) -> UpdateReport:
        """Fold in a measurement whose innovation the caller has already formed.

        This is the update both filters share. The linear filter's innovation is
        ``z - H x``; the extended filter's (V0.9) is ``z - h(x)`` with ``H`` the
        Jacobian of ``h`` at the prediction, and for an angle it must also be wrapped,
        which only the measurement model knows to do. Everything after the innovation
        -- gain, state, Joseph-form covariance -- is identical, so it is written once.
        :meth:`update` is this method with ``nu = z - H x``, which is what makes an
        extended update with a linear model reproduce the linear one exactly rather
        than within a tolerance.

        Args:
            innovation: The ``(m,)`` innovation ``nu``.
            measurement_matrix: The ``(m, 4)`` matrix ``H``, or for a nonlinear model
                its Jacobian evaluated at the predicted state.
            measurement_covariance: The ``(m, m)`` sensor covariance ``R``.

        Raises:
            ValueError: On any shape mismatch, as for :meth:`update`.
        """
        innovation = np.asarray(innovation, dtype=np.float64)
        measurement_matrix = np.asarray(measurement_matrix, dtype=np.float64)
        measurement_covariance = np.asarray(measurement_covariance, dtype=np.float64)

        if measurement_matrix.ndim != 2 or measurement_matrix.shape[1] != STATE_DIM:
            raise ValueError(
                f"measurement_matrix must have shape (m, {STATE_DIM}), "
                f"got {measurement_matrix.shape}"
            )
        dim = measurement_matrix.shape[0]
        if innovation.shape != (dim,):
            raise ValueError(f"innovation must have shape ({dim},), got {innovation.shape}")
        if measurement_covariance.shape != (dim, dim):
            raise ValueError(
                f"measurement_covariance must have shape ({dim}, {dim}), "
                f"got {measurement_covariance.shape}"
            )

        innovation_covariance = (
            measurement_matrix @ self._covariance @ measurement_matrix.T + measurement_covariance
        )

        # Solved rather than inverted. np.linalg.solve factorizes S and back-substitutes,
        # which is both cheaper and better conditioned than forming S^-1 explicitly and
        # multiplying. The distinction matters here because S is nearly singular whenever
        # the sensor is far more precise than the prior along one axis -- exactly the
        # situation a camera creates in V0.9.
        gain = np.linalg.solve(innovation_covariance, measurement_matrix @ self._covariance.T).T

        self._state = self._state + gain @ innovation

        # Joseph form, rather than the shorter P = (I - K H) P.
        #
        # The two are algebraically identical only when K is exactly the optimal gain
        # and the arithmetic is exact. In floating point the short form loses symmetry
        # step by step and can produce a negative variance on the diagonal, at which
        # point the Mahalanobis gating distance of V0.5 is meaningless and the filter
        # can diverge with nothing raised. Both terms below are symmetric and
        # positive-semidefinite by construction, so rounding degrades the result
        # gracefully instead of destroying it. The cost is two extra matrix products.
        # See ADR-011.
        residual = np.eye(STATE_DIM) - gain @ measurement_matrix
        self._covariance = (
            residual @ self._covariance @ residual.T + gain @ measurement_covariance @ gain.T
        )
        self._symmetrize()

        return UpdateReport(
            innovation=innovation,
            innovation_covariance=innovation_covariance,
            nis=normalized_innovation_squared(innovation, innovation_covariance),
        )

    def _symmetrize(self) -> None:
        """Force exact symmetry of P.

        The Joseph form keeps P symmetric to within rounding, not exactly: the two
        halves of each off-diagonal pair are computed by different sequences of
        operations and can differ in their last bits. Averaging costs nothing and
        means a later Cholesky factorization or symmetric eigendecomposition cannot
        fail on an asymmetry that carries no information.
        """
        self._covariance = 0.5 * (self._covariance + self._covariance.T)
