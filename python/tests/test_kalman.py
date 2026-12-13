"""Tests for the reference Kalman filter.

Written against hand-derived values and analytic invariants rather than against the
filter's own output. A test that asserts the filter still produces what it produced
yesterday detects a regression but cannot detect that the mathematics was wrong from
the start, and the mathematics is the part worth checking here.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from mstt.sim.motion import (
    IDX_VX,
    IDX_VY,
    IDX_X,
    IDX_Y,
    STATE_DIM,
    constant_velocity_transition,
    propagate,
)
from mstt.tracking.association import gate_threshold
from mstt.tracking.kalman import (
    NEES_DOF,
    NIS_DOF_POSITION,
    KalmanFilter,
    chi_squared_interval,
    chi_squared_two_dof_interval,
    chi_squared_two_dof_truncated_moments,
    initial_covariance,
    normalized_estimation_error_squared,
    normalized_innovation_squared,
    process_noise_cv,
)
from mstt.tracking.radar_model import POSITION_MEASUREMENT_MATRIX


def make_filter(position_var=25.0, velocity_var=25.0, intensity=0.0) -> KalmanFilter:
    """A filter with an uncorrelated diagonal covariance, for gain arithmetic."""
    covariance = np.diag([position_var, position_var, velocity_var, velocity_var])
    return KalmanFilter(np.zeros(STATE_DIM), covariance, intensity)


# --------------------------------------------------------------------------- Q


def test_process_noise_matches_hand_computed_values():
    """q = 1, dt = 2: position 8/3, cross 2, velocity 2. Worked by hand from the integral."""
    noise = process_noise_cv(dt_s=2.0, intensity_mps3=1.0)

    assert noise[IDX_X, IDX_X] == pytest.approx(8.0 / 3.0)
    assert noise[IDX_Y, IDX_Y] == pytest.approx(8.0 / 3.0)
    assert noise[IDX_X, IDX_VX] == pytest.approx(2.0)
    assert noise[IDX_Y, IDX_VY] == pytest.approx(2.0)
    assert noise[IDX_VX, IDX_VX] == pytest.approx(2.0)
    assert noise[IDX_VY, IDX_VY] == pytest.approx(2.0)


def test_process_noise_couples_only_within_an_axis():
    """x must not be correlated with vy. The axes are driven independently."""
    noise = process_noise_cv(dt_s=0.7, intensity_mps3=3.0)

    assert noise[IDX_X, IDX_Y] == 0.0
    assert noise[IDX_X, IDX_VY] == 0.0
    assert noise[IDX_Y, IDX_VX] == 0.0
    assert noise[IDX_VX, IDX_VY] == 0.0


def test_process_noise_is_symmetric_and_positive_definite():
    noise = process_noise_cv(dt_s=0.1, intensity_mps3=0.5)

    assert noise == pytest.approx(noise.T)
    assert np.all(np.linalg.eigvalsh(noise) > 0.0)


def test_process_noise_is_invariant_to_how_the_interval_is_split():
    """The property that selected this model over the discrete one (ADR-010).

    Predicting one 0.2 s step must give exactly the same covariance as predicting two
    0.1 s steps. Under ADR-001 the engine updates once per measurement, so the
    interval varies with missed detections and with sensor rate; a Q that depended on
    how the timeline happened to be divided would make identical physics produce
    different uncertainties.
    """
    intensity = 1.7
    whole = process_noise_cv(0.2, intensity)

    half = process_noise_cv(0.1, intensity)
    transition = constant_velocity_transition(0.1)
    split = transition @ half @ transition.T + half

    assert split == pytest.approx(whole, abs=1e-15)


@pytest.mark.parametrize("pieces", [2, 3, 5, 10])
def test_process_noise_is_invariant_to_any_number_of_pieces(pieces):
    """Not just halves. Accumulated over n steps of dt/n, Q must still match Q(dt)."""
    total_dt_s = 0.5
    intensity = 2.3
    step_dt_s = total_dt_s / pieces
    transition = constant_velocity_transition(step_dt_s)
    step_noise = process_noise_cv(step_dt_s, intensity)

    accumulated = np.zeros((STATE_DIM, STATE_DIM))
    for _ in range(pieces):
        accumulated = transition @ accumulated @ transition.T + step_noise

    assert accumulated == pytest.approx(process_noise_cv(total_dt_s, intensity), abs=1e-14)


def test_the_discrete_model_would_not_be_invariant_and_differs_by_a_factor_of_1_6():
    """Demonstrates the rejected alternative rather than asserting its failure in prose.

    The discrete piecewise-constant-acceleration model holds one random acceleration
    fixed across a step, giving Q = q * [[dt^4/4, dt^3/2], [dt^3/2, dt^2]] per axis.
    Computed here directly so the 1.6 figure quoted in ADR-010 is a measured
    consequence of the formula and not a remembered number.
    """

    def discrete_position_variance(dt_s: float) -> float:
        return dt_s**4 / 4.0

    def discrete_block(dt_s: float) -> np.ndarray:
        return np.array([[dt_s**4 / 4.0, dt_s**3 / 2.0], [dt_s**3 / 2.0, dt_s**2]])

    whole = discrete_position_variance(0.2)

    transition = np.array([[1.0, 0.1], [0.0, 1.0]])
    half = discrete_block(0.1)
    split = transition @ half @ transition.T + half

    assert whole / split[0, 0] == pytest.approx(1.6)


@pytest.mark.parametrize("dt_s", [0.0, -0.1])
def test_process_noise_rejects_non_positive_dt(dt_s):
    with pytest.raises(ValueError, match="strictly positive"):
        process_noise_cv(dt_s, 1.0)


def test_process_noise_rejects_negative_intensity():
    """A negative intensity yields a matrix that is not a covariance."""
    with pytest.raises(ValueError, match="non-negative"):
        process_noise_cv(0.1, -1.0)


# --------------------------------------------------------------------- predict


def test_predict_state_matches_the_simulator_motion_model():
    """The filter's prediction of the mean is the simulator's propagation, exactly.

    They share constant_velocity_transition, and this asserts that sharing rather
    than assuming it: a filter whose motion model drifted from the simulator's would
    produce a plausible but unexplainable bias.
    """
    initial = np.array([-400.0, 200.0, 8.0, 4.0])
    kf = KalmanFilter(initial, np.eye(STATE_DIM), 0.0)

    kf.predict(0.1)

    assert kf.state == pytest.approx(propagate(initial, constant_velocity_transition(0.1)))


def test_predict_never_reduces_any_uncertainty():
    """F reshapes the uncertainty region; Q adds to it. Neither can shrink it."""
    kf = make_filter(position_var=4.0, velocity_var=1.0, intensity=0.5)
    before = np.diag(kf.covariance).copy()

    kf.predict(0.1)

    assert np.all(np.diag(kf.covariance) >= before)
    assert np.linalg.det(kf.covariance) > np.linalg.det(np.diag(before))


def test_predict_creates_position_velocity_correlation():
    """How velocity becomes observable from position measurements alone.

    P starts diagonal: the filter believes position and velocity errors are
    unrelated. One predict step creates the off-diagonal term, which is the statement
    "if I am wrong about velocity I will be wrong about position next time". K
    inherits it, and that is the only reason a position-only sensor can correct
    velocity.
    """
    kf = make_filter(intensity=0.0)
    assert kf.covariance[IDX_X, IDX_VX] == 0.0

    kf.predict(0.5)

    assert kf.covariance[IDX_X, IDX_VX] > 0.0
    assert kf.covariance[IDX_Y, IDX_VY] > 0.0


def test_predict_with_zero_process_noise_is_exactly_f_p_ft():
    kf = make_filter(intensity=0.0)
    covariance = kf.covariance
    transition = constant_velocity_transition(0.3)

    kf.predict(0.3)

    assert kf.covariance == pytest.approx(transition @ covariance @ transition.T)


# ---------------------------------------------------------------------- update


def test_update_reproduces_the_scalar_blend():
    """The one-dimensional case, which is the entire idea.

    P = 25, R = 4, prediction 100, measurement 110 gives K = 25/29 = 0.862069,
    estimate 108.62069, posterior variance 100/29 = 3.448276. With an uncorrelated
    diagonal P and a diagonal R the 4-state filter must reproduce that per axis.
    """
    kf = KalmanFilter(np.array([100.0, 100.0, 0.0, 0.0]), np.diag([25.0, 25.0, 25.0, 25.0]), 0.0)

    report = kf.update(
        np.array([110.0, 110.0]),
        POSITION_MEASUREMENT_MATRIX,
        np.diag([4.0, 4.0]),
    )

    assert report.innovation == pytest.approx([10.0, 10.0])
    assert report.innovation_covariance == pytest.approx(np.diag([29.0, 29.0]))
    assert kf.state[IDX_X] == pytest.approx(100.0 + (25.0 / 29.0) * 10.0)
    assert kf.state[IDX_X] == pytest.approx(108.620689655172, abs=1e-10)
    assert kf.covariance[IDX_X, IDX_X] == pytest.approx(100.0 / 29.0)
    assert kf.covariance[IDX_X, IDX_X] == pytest.approx(3.448275862069, abs=1e-10)


def test_posterior_variance_is_below_both_inputs():
    """Combining two honest estimates beats the better one alone: P R / (P + R).

    This is the arithmetic that makes sensor fusion worth doing at V0.9, stated here
    where it can be checked.
    """
    position_var, measurement_var = 25.0, 4.0
    kf = make_filter(position_var=position_var)

    kf.update(np.zeros(2), POSITION_MEASUREMENT_MATRIX, np.diag([measurement_var] * 2))

    posterior = kf.covariance[IDX_X, IDX_X]
    assert posterior < position_var
    assert posterior < measurement_var
    assert posterior == pytest.approx(
        position_var * measurement_var / (position_var + measurement_var)
    )


def test_update_does_not_change_velocity_when_p_is_uncorrelated():
    """Without correlation there is nothing to transfer the position surprise through.

    The contrast with the next test is the point: velocity is learned from P, not
    from H.
    """
    kf = make_filter()

    kf.update(np.array([50.0, 50.0]), POSITION_MEASUREMENT_MATRIX, np.diag([4.0, 4.0]))

    assert kf.state[IDX_VX] == pytest.approx(0.0)
    assert kf.state[IDX_VY] == pytest.approx(0.0)


def test_update_corrects_velocity_once_p_is_correlated():
    """A position-only sensor correcting velocity, which is the surprising part."""
    kf = make_filter(intensity=1.0)
    kf.predict(1.0)
    assert kf.covariance[IDX_X, IDX_VX] > 0.0

    kf.update(np.array([50.0, 50.0]), POSITION_MEASUREMENT_MATRIX, np.diag([4.0, 4.0]))

    assert kf.state[IDX_VX] > 0.0, "a target found further along than predicted is faster"
    assert kf.state[IDX_VY] > 0.0


def test_a_very_precise_sensor_is_almost_fully_believed():
    kf = make_filter(position_var=100.0)

    kf.update(np.array([7.0, -3.0]), POSITION_MEASUREMENT_MATRIX, np.diag([1e-9, 1e-9]))

    assert kf.state[IDX_X] == pytest.approx(7.0, abs=1e-6)
    assert kf.state[IDX_Y] == pytest.approx(-3.0, abs=1e-6)


def test_a_useless_sensor_is_almost_entirely_ignored():
    kf = make_filter(position_var=1.0)
    before = kf.state

    kf.update(np.array([1e4, 1e4]), POSITION_MEASUREMENT_MATRIX, np.diag([1e12, 1e12]))

    assert kf.state == pytest.approx(before, abs=1e-6)


# ----------------------------------------------------------------- Joseph form


def test_covariance_stays_symmetric_and_positive_definite_over_many_updates():
    """The property the Joseph form exists to protect (ADR-011).

    A negative diagonal entry makes the Mahalanobis gating distance of V0.5
    meaningless, and the filter can then diverge with nothing raised.
    """
    rng = np.random.default_rng(4)
    kf = KalmanFilter(np.array([-400.0, 200.0, 8.0, 4.0]), np.eye(STATE_DIM) * 100.0, 0.3)

    for _ in range(2000):
        kf.predict(0.1)
        measurement = kf.state[:2] + rng.normal(0.0, 2.0, size=2)
        kf.update(measurement, POSITION_MEASUREMENT_MATRIX, np.diag([4.0, 4.0]))

        covariance = kf.covariance
        assert covariance == pytest.approx(covariance.T, abs=0.0), "P lost symmetry"
        assert np.all(np.linalg.eigvalsh(covariance) > 0.0), "P lost positive definiteness"


def test_joseph_form_agrees_with_the_short_form_at_the_optimal_gain():
    """The two are algebraically identical with the optimal K and exact arithmetic.

    Asserting the agreement proves the longer expression was transcribed correctly;
    the reason to prefer it is numerical, not algebraic.
    """
    covariance = np.array(
        [
            [30.0, 5.0, 2.0, 1.0],
            [5.0, 28.0, 1.0, 3.0],
            [2.0, 1.0, 12.0, 0.5],
            [1.0, 3.0, 0.5, 11.0],
        ]
    )
    measurement_covariance = np.diag([4.0, 9.0])
    kf = KalmanFilter(np.zeros(STATE_DIM), covariance, 0.0)

    kf.update(np.array([1.0, -2.0]), POSITION_MEASUREMENT_MATRIX, measurement_covariance)

    innovation_covariance = (
        POSITION_MEASUREMENT_MATRIX @ covariance @ POSITION_MEASUREMENT_MATRIX.T
        + measurement_covariance
    )
    gain = covariance @ POSITION_MEASUREMENT_MATRIX.T @ np.linalg.inv(innovation_covariance)
    short_form = (np.eye(STATE_DIM) - gain @ POSITION_MEASUREMENT_MATRIX) @ covariance

    assert kf.covariance == pytest.approx(0.5 * (short_form + short_form.T), abs=1e-12)


# ------------------------------------------------------------------------- NIS


def test_nis_of_a_one_sigma_innovation_is_one_per_dimension():
    assert normalized_innovation_squared(np.array([2.0]), np.array([[4.0]])) == pytest.approx(1.0)
    assert normalized_innovation_squared(
        np.array([2.0, 3.0]), np.diag([4.0, 9.0])
    ) == pytest.approx(2.0)


def test_nis_is_invariant_to_the_units_of_the_measurement():
    """Scaling z and R consistently must not change the statistic.

    This is what makes NIS comparable between a radar in metres and a camera in
    radians, and why SYS-006 can be one requirement rather than one per sensor.
    """
    innovation = np.array([1.5, -0.4])
    covariance = np.array([[4.0, 1.0], [1.0, 2.0]])
    scale = 1000.0

    assert normalized_innovation_squared(innovation * scale, covariance * scale**2) == (
        pytest.approx(normalized_innovation_squared(innovation, covariance))
    )


def test_chi_squared_two_dof_interval_matches_the_closed_form():
    lower, upper = chi_squared_two_dof_interval(0.95)

    assert lower == pytest.approx(0.0506356, abs=1e-7)
    assert upper == pytest.approx(7.3777589, abs=1e-7)


def test_chi_squared_interval_rejects_impossible_confidence():
    with pytest.raises(ValueError, match=r"\(0, 1\)"):
        chi_squared_two_dof_interval(1.0)


def test_nis_averages_two_when_the_filter_matches_the_truth_model():
    """The honesty check, run against truth generated by the filter's own assumptions.

    Truth is propagated with exactly the process noise the filter assumes and
    measured with exactly the noise it is told about, so a correct filter must produce
    NIS samples averaging 2 (the measurement dimension). Chi-squared with 2 degrees
    of freedom has variance 4, so the standard error over n samples is 2/sqrt(n);
    with 8000 samples that is 0.022, and the 0.15 tolerance below is roughly seven
    standard errors -- loose enough never to fail by chance, tight enough to catch a
    Q or R that is wrong by more than a few percent.

    A filter with Q too small would score well above 2: overconfident, innovations
    larger than S admits.
    """
    rng = np.random.default_rng(20260915)
    dt_s = 0.1
    intensity = 0.4
    measurement_covariance = np.diag([4.0, 4.0])
    transition = constant_velocity_transition(dt_s)
    noise = process_noise_cv(dt_s, intensity)

    samples: list[float] = []
    for _ in range(20):
        truth = np.array([-400.0, 200.0, 8.0, 4.0])
        kf = KalmanFilter(truth.copy(), np.diag([4.0, 4.0, 1.0, 1.0]), intensity)

        for _ in range(400):
            truth = transition @ truth + rng.multivariate_normal(np.zeros(STATE_DIM), noise)
            kf.predict(dt_s)
            measurement = truth[:2] + rng.multivariate_normal(np.zeros(2), measurement_covariance)
            samples.append(
                kf.update(measurement, POSITION_MEASUREMENT_MATRIX, measurement_covariance).nis
            )

    mean_nis = float(np.mean(samples))
    lower, upper = chi_squared_two_dof_interval(0.95)
    inside = float(np.mean([lower <= s <= upper for s in samples]))

    assert len(samples) == 8000
    assert mean_nis == pytest.approx(2.0, abs=0.15), f"mean NIS {mean_nis:.4f}"
    assert inside > 0.93, f"only {inside:.4f} of samples inside the 95% interval"


def test_an_underestimated_process_noise_shows_up_as_an_inflated_nis():
    """The failure mode NIS is meant to catch, injected deliberately.

    The filter is told the target is nearly ballistic while truth manoeuvres. Without
    NIS this produces a track that still looks plausible on a plot.
    """
    rng = np.random.default_rng(11)
    dt_s = 0.1
    truth_intensity = 20.0
    transition = constant_velocity_transition(dt_s)
    noise = process_noise_cv(dt_s, truth_intensity)
    measurement_covariance = np.diag([4.0, 4.0])

    truth = np.array([-400.0, 200.0, 8.0, 4.0])
    kf = KalmanFilter(truth.copy(), np.diag([4.0, 4.0, 1.0, 1.0]), truth_intensity / 1000.0)

    samples = []
    for _ in range(600):
        truth = transition @ truth + rng.multivariate_normal(np.zeros(STATE_DIM), noise)
        kf.predict(dt_s)
        measurement = truth[:2] + rng.multivariate_normal(np.zeros(2), measurement_covariance)
        samples.append(
            kf.update(measurement, POSITION_MEASUREMENT_MATRIX, measurement_covariance).nis
        )

    assert float(np.mean(samples)) > 10.0, "a badly tuned filter must fail the NIS check"


# ------------------------------------------------------------- initialization


def test_initial_covariance_places_the_measurement_block_and_a_velocity_prior():
    position_covariance = np.array([[15.385, 22.769], [22.769, 49.539]])

    covariance = initial_covariance(position_covariance, velocity_sigma_mps=10.0)

    assert covariance[np.ix_([IDX_X, IDX_Y], [IDX_X, IDX_Y])] == pytest.approx(position_covariance)
    assert covariance[IDX_VX, IDX_VX] == pytest.approx(100.0)
    assert covariance[IDX_VY, IDX_VY] == pytest.approx(100.0)


def test_initial_covariance_has_no_position_velocity_correlation():
    """A single measurement says nothing about velocity, so it cannot imply a correlation.

    The filter creates that correlation itself on the first predict step.
    """
    covariance = initial_covariance(np.diag([4.0, 4.0]), 10.0)

    assert covariance[IDX_X, IDX_VX] == 0.0
    assert covariance[IDX_Y, IDX_VY] == 0.0


def test_initial_covariance_rejects_a_known_velocity():
    with pytest.raises(ValueError, match="strictly positive"):
        initial_covariance(np.diag([4.0, 4.0]), 0.0)


def test_initial_covariance_rejects_a_misshaped_position_block():
    with pytest.raises(ValueError, match=r"\(2, 2\)"):
        initial_covariance(np.eye(3), 10.0)


# -------------------------------------------------------------------- guarding


@pytest.mark.parametrize(
    "state, covariance",
    [
        (np.zeros(3), np.eye(STATE_DIM)),
        (np.zeros(STATE_DIM), np.eye(3)),
    ],
)
def test_constructor_rejects_misshaped_inputs(state, covariance):
    with pytest.raises(ValueError, match="shape"):
        KalmanFilter(state, covariance, 0.0)


def test_constructor_rejects_negative_process_noise():
    with pytest.raises(ValueError, match="non-negative"):
        KalmanFilter(np.zeros(STATE_DIM), np.eye(STATE_DIM), -1.0)


@pytest.mark.parametrize(
    "measurement, matrix, covariance",
    [
        (np.zeros(3), POSITION_MEASUREMENT_MATRIX, np.eye(2)),
        (np.zeros(2), POSITION_MEASUREMENT_MATRIX, np.eye(3)),
        (np.zeros(2), np.eye(2), np.eye(2)),
    ],
)
def test_update_rejects_mismatched_shapes(measurement, matrix, covariance):
    """A silent numpy broadcast here would give a valid-looking, meaningless update."""
    kf = make_filter()

    with pytest.raises(ValueError, match="shape"):
        kf.update(measurement, matrix, covariance)


def test_state_and_covariance_properties_hand_out_copies():
    """A caller holding filter.state must get a snapshot, not a live view."""
    kf = make_filter()
    snapshot_state = kf.state
    snapshot_covariance = kf.covariance

    kf.predict(1.0)

    assert snapshot_state is not kf.state
    assert np.all(snapshot_state == 0.0)
    assert snapshot_covariance[IDX_X, IDX_VX] == 0.0


def test_mutating_a_returned_array_cannot_corrupt_the_filter():
    kf = make_filter()
    borrowed = kf.covariance
    borrowed[0, 0] = -1.0

    assert kf.covariance[0, 0] == 25.0


# ------------------------------------------------------------ NEES (V0.4)


def test_nees_of_a_one_sigma_error_is_one_per_dimension():
    assert normalized_estimation_error_squared(
        np.array([2.0, 3.0]), np.diag([4.0, 9.0])
    ) == pytest.approx(2.0)
    assert normalized_estimation_error_squared(
        np.array([1.0, 1.0, 1.0, 1.0]), np.eye(4)
    ) == pytest.approx(4.0)


def test_nees_accounts_for_correlation_in_the_covariance():
    """An error along a direction the filter considers likely scores lower than the
    same-sized error across it. Treating P as diagonal would lose exactly that, which
    is the same mistake as treating the radar's R as diagonal in x and y.
    """
    covariance = np.array([[4.0, 3.6], [3.6, 4.0]])
    along = np.array([1.0, 1.0])
    across = np.array([1.0, -1.0])

    assert normalized_estimation_error_squared(across, covariance) > (
        10.0 * normalized_estimation_error_squared(along, covariance)
    )


def test_nees_measures_something_nis_cannot():
    """The V0.4 finding, in miniature.

    A filter whose estimate is displaced by three sigma has a NEES of 9 per dimension
    while reporting a covariance that says it should be 1. No amount of innovation
    checking sees this: NIS compares a one-step prediction against S, and a
    systematically lagging estimate can keep producing innovations of the expected
    size while sitting well away from the truth.
    """
    covariance = np.eye(2)
    displaced = np.array([3.0, 0.0])

    assert normalized_estimation_error_squared(displaced, covariance) == pytest.approx(9.0)


def test_nees_dof_is_the_state_dimension():
    assert NEES_DOF == STATE_DIM == 4


# ------------------------------------------------ general chi-squared interval


def test_the_general_interval_reproduces_the_analytic_two_dof_result():
    """The analytic result is the check on the iterative one.

    chi_squared_two_dof_interval has a closed form and needs no iteration;
    chi_squared_interval bisects a series. They must agree, or one of them is wrong.
    """
    analytic = chi_squared_two_dof_interval(0.95)
    bisected = chi_squared_interval(2, 0.95)

    assert bisected[0] == pytest.approx(analytic[0], abs=1e-12)
    assert bisected[1] == pytest.approx(analytic[1], abs=1e-12)


def test_the_four_dof_interval_matches_published_tables():
    """The interval NEES is judged against. Checked against a value from outside this
    project, because a self-consistent wrong implementation would be invisible."""
    lower, upper = chi_squared_interval(4, 0.95)

    assert lower == pytest.approx(0.4844, abs=1e-4)
    assert upper == pytest.approx(11.1433, abs=1e-4)


@pytest.mark.parametrize("dof, lower, upper", [(6, 1.2373, 14.4494), (8, 2.1797, 17.5345)])
def test_higher_even_dof_intervals_match_published_tables(dof, lower, upper):
    computed = chi_squared_interval(dof, 0.95)

    assert computed[0] == pytest.approx(lower, abs=1e-3)
    assert computed[1] == pytest.approx(upper, abs=1e-3)


def test_a_wider_confidence_gives_a_wider_interval():
    narrow = chi_squared_interval(4, 0.50)
    wide = chi_squared_interval(4, 0.99)

    assert wide[0] < narrow[0] < narrow[1] < wide[1]


@pytest.mark.parametrize("dof", [0, -2, 3])
def test_the_general_interval_rejects_odd_or_non_positive_dof(dof):
    """Odd degrees of freedom would need the incomplete gamma function and a
    dependency to go with it, and nothing in this project has an odd statistic."""
    with pytest.raises(ValueError, match="positive and even"):
        chi_squared_interval(dof, 0.95)


# ------------------------------------------- truncated chi-squared under a gate


def test_truncated_moments_match_the_closed_form():
    """The values a perfectly consistent gated filter should report.

    At p = 0.99 a perfect filter's mean NIS is 1.906966, not 2.0, and the variance is
    3.134472, not 2 * dof = 4. Both are load-bearing: V0.6 judges SYS-006 against them.
    """
    mean, variance = chi_squared_two_dof_truncated_moments(0.99)
    assert mean == pytest.approx(1.9069662588689273, abs=1e-12)
    assert variance == pytest.approx(3.1344723011156574, abs=1e-12)


def test_truncated_moments_approach_the_untruncated_ones_as_the_gate_opens():
    previous_mean = 0.0
    for probability in (0.5, 0.9, 0.99, 0.999, 0.9999, 0.999999):
        mean, variance = chi_squared_two_dof_truncated_moments(probability)
        assert mean > previous_mean, "a looser gate admits larger innovations"
        assert mean < NIS_DOF_POSITION, "truncation can only lower the mean"
        assert 0.0 < variance < 2.0 * NIS_DOF_POSITION
        previous_mean = mean

    mean, variance = chi_squared_two_dof_truncated_moments(1.0 - 1e-12)
    assert mean == pytest.approx(2.0, abs=1e-9)
    assert variance == pytest.approx(4.0, abs=1e-8)


def test_truncated_moments_agree_with_numerical_quadrature():
    """An independent check of the integration done by hand in the closed form.

    A chi-squared variable with 2 degrees of freedom is exponential with mean 2, so
    the truncated moments are integrals of ``x^k e^(-x/2) / 2`` over ``[0, t]``. These
    are integrated numerically here and analytically in the implementation; agreeing
    to eight decimals establishes that the by-parts algebra was done correctly, which
    no amount of self-consistency in the formula would.
    """
    for probability in (0.5, 0.9, 0.99, 0.999, 0.9999):
        threshold = -2.0 * math.log(1.0 - probability)
        grid = np.linspace(0.0, threshold, 400_001)
        density = 0.5 * np.exp(-grid / 2.0)
        mass = np.trapezoid(density, grid)
        quad_mean = np.trapezoid(grid * density, grid) / mass
        quad_second = np.trapezoid(grid * grid * density, grid) / mass

        mean, variance = chi_squared_two_dof_truncated_moments(probability)

        assert mean == pytest.approx(quad_mean, abs=1e-8)
        assert variance == pytest.approx(quad_second - quad_mean**2, abs=1e-7)


def test_truncated_moments_agree_with_a_sampled_distribution():
    """A third check, against samples rather than against another integral.

    Quadrature verifies the algebra; sampling verifies that the quantity being
    integrated is the one the gate actually produces -- that is, the distribution of
    NIS values conditioned on passing the test, rather than something adjacent to it.
    """
    rng = np.random.default_rng(20260915)
    samples = rng.exponential(scale=2.0, size=2_000_000)

    for probability in (0.9, 0.99, 0.999):
        threshold = -2.0 * math.log(1.0 - probability)
        kept = samples[samples <= threshold]
        mean, variance = chi_squared_two_dof_truncated_moments(probability)

        # Tolerance from the standard error of the sample mean, generously widened.
        assert mean == pytest.approx(float(kept.mean()), abs=0.01)
        assert variance == pytest.approx(float(kept.var()), abs=0.02)


def test_truncated_moments_reject_a_probability_outside_the_open_interval():
    """A gate of 0 accepts nothing and a gate of 1 has no threshold at all. Neither is
    a run, and neither should quietly produce a number.
    """
    for probability in (0.0, 1.0, -0.5, 1.5):
        with pytest.raises(ValueError, match="gate_probability"):
            chi_squared_two_dof_truncated_moments(probability)


def test_the_gate_threshold_is_the_point_the_truncation_happens_at():
    """Ties the two halves together: the quantile the gate uses to accept a
    measurement is the same threshold these moments integrate up to. If one were ever
    changed without the other, the expectation would describe a gate the tracker is
    not using.
    """
    for probability in (0.9, 0.99, 0.999):
        assert gate_threshold(probability) == pytest.approx(
            -2.0 * math.log(1.0 - probability), abs=1e-12
        )
