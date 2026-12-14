"""Accuracy and consistency metrics for a tracker run (SYS-005, SYS-006, SYS-012).

Every number here is computed from files on disk -- `truth.csv` written by the
simulator and `tracks.jsonl` written by the C++ engine -- and never from anything held
in memory by the process that produced them. That is what makes a figure in
test-results.md a measurement of the engine rather than of the tooling.

Two distinct questions are answered, and conflating them is a common mistake:

**Is the estimate accurate?** RMSE against ground truth. Requires truth, so it can
only ever be computed in simulation.

**Does the filter know how accurate it is?** The NIS consistency check. Requires no
truth at all -- it compares each innovation against the size the filter itself
predicted -- so it is the only one of the two that could run against real sensor data.
A filter can be accurate and overconfident at the same time, and only the second check
would notice.
"""

from __future__ import annotations

import json
import math
from collections.abc import Collection, Iterable, Sequence
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from mstt.analysis.association import AssociationMetrics, association_metrics
from mstt.analysis.continuity import ContinuityMetrics, continuity_metrics
from mstt.io.measurement_jsonl import (
    FALSE_ALARM_TARGET_ID,
    read_measurement_truth_csv,
    read_measurements_jsonl,
)
from mstt.io.track_jsonl import TrackEstimate, read_tracks_jsonl
from mstt.io.tracker_config import TrackerConfig, read_tracker_config
from mstt.tracking.association import UNASSIGNED, solve_assignment
from mstt.tracking.kalman import (
    NEES_DOF,
    NIS_DOF_POSITION,
    chi_squared_interval,
    chi_squared_one_dof_truncated_moments,
    chi_squared_two_dof_interval,
    chi_squared_two_dof_truncated_moments,
    normalized_estimation_error_squared,
)
from mstt.tracking.radar_model import convert_radar_measurement

NORMAL_95 = 1.959963984540054
"""z for a two-sided 95% interval under the central limit theorem."""

MIN_SAMPLES_FOR_NORMAL_APPROXIMATION = 30
"""Below this, the interval on a mean is not trustworthy and the check refuses to run.

Reporting an interval computed from an approximation that does not hold would be worse
than reporting nothing: it would look like a measurement.
"""

PHASE_ALL = "all"
PHASE_STRAIGHT = "straight"
PHASE_MANOEUVRING = "manoeuvring"

TIME_DECIMALS = 6
"""Decimals used to join a track estimate to a truth row.

Both files are written at this resolution (docs/conventions.md 6.1 and 6.4), so
rounding to it makes the join exact. Comparing float timestamps directly would fail
intermittently on a value that printed identically.
"""

DEFAULT_SETTLING_S = 5.0
"""Seconds excluded from the steady-state figures.

A track is initiated with zero velocity and a wide velocity prior, so its early
velocity error is on the order of the prior itself and has nothing to do with the
filter's steady-state accuracy. Reporting only the whole-run figure would let that
transient dominate the velocity RMSE; reporting only the steady-state figure would
hide how long convergence takes. Both are reported, and the window is stated rather
than chosen to flatter the result.
"""


@dataclass(frozen=True)
class ErrorMetrics:
    """Accuracy of one track against one target."""

    samples: int
    position_rmse_m: float
    velocity_rmse_mps: float
    position_max_error_m: float
    position_bias_m: tuple[float, float]
    """Mean signed position error.

    Separated from the RMSE because they fail differently. A bias means the estimate is
    systematically displaced -- a frame error, a sensor position error, or the
    conversion bias of ADR-004. Zero-mean scatter of the same magnitude means the
    filter is simply noisy. The remedies have nothing in common.
    """


@dataclass(frozen=True)
class ConsistencyMetrics:
    """How honest the filter's own uncertainty is (SYS-006)."""

    samples: int
    degrees_of_freedom: int
    gate_probability: float | None
    """The gate the run was tracked with, or ``None`` if the NIS was not gated.

    Recorded because every other figure here depends on it: a gate truncates the
    distribution being measured, so both the expected mean and its standard error are
    the truncated ones. Reporting the statistics without saying which gate produced
    them would make two runs look comparable when they are not.
    """
    mean_nis: float
    expected_mean_nis: float
    """The mean a perfectly consistent filter would report **under this gate**.

    Not ``2.0`` whenever a gate is in force. A validation gate accepts a measurement
    only when its NIS is below ``-2 ln(1 - p)``, so the large innovations are not
    merely absent from the average: they were rejected by the mechanism being
    measured. At ``p = 0.99`` a perfect filter reports 1.906966, not 2.0. Judging it
    against 2.0 reports a defect that is purely an artefact of gating.
    """
    mean_nis_standard_error: float
    """Standard error of the mean NIS, ``sqrt(variance / n)``.

    Ungated, a chi-squared variable with k degrees of freedom has variance 2k, so the
    mean of n samples has standard error ``sqrt(2k/n)``. Under a gate the variance is
    the truncated one and is *smaller* -- 3.134472 rather than 4 at ``p = 0.99`` --
    so using the nominal figure would understate how far a measured mean has strayed.

    Reported because a measured mean of 1.87 against an expected 2.0 looks like a
    discrepancy and usually is not: judging it requires knowing how far it should
    wander. Eyeballing a statistic without its standard error is how a correct filter
    gets retuned into an incorrect one -- the same mistake V0.2 avoided with scenario
    E's detection rate.
    """
    mean_nis_deviation_se: float
    """Signed deviation of the mean from its expectation, in standard errors."""
    fraction_inside_interval: float
    fraction_standard_error: float
    """Binomial standard error of that fraction, ``sqrt(p(1-p)/n)`` at ``p = confidence``."""
    fraction_deviation_se: float
    interval: tuple[float, float]
    confidence: float

    @property
    def meets_sys_006(self) -> bool:
        """SYS-006: at least 90% of samples inside the 95% chi-squared interval.

        A perfectly consistent filter puts 95% inside by construction, so the 90%
        threshold allows for finite-sample variation without accepting a filter that is
        meaningfully mistuned.
        """
        return self.fraction_inside_interval >= 0.90


def load_truth(path: Path | str) -> dict[tuple[int, float], np.ndarray]:
    """Load ``truth.csv`` as a lookup from ``(target_id, rounded t_s)`` to state."""
    import csv

    truth: dict[tuple[int, float], np.ndarray] = {}
    with Path(path).open() as handle:
        for row in csv.DictReader(handle):
            key = (int(row["target_id"]), round(float(row["t_s"]), TIME_DECIMALS))
            truth[key] = np.array(
                [
                    float(row["x_m"]),
                    float(row["y_m"]),
                    float(row["vx_mps"]),
                    float(row["vy_mps"]),
                ]
            )
    if not truth:
        raise ValueError(f"{path} contains no truth rows")
    return truth


def assign_tracks_to_targets(
    estimates: Sequence[TrackEstimate],
    target_ids: Iterable[int],
    truth: dict[tuple[int, float], np.ndarray] | None = None,
    confirmed_only: bool = True,
) -> dict[int, int]:
    """Map each ``track_id`` to the ``target_id`` it is scored against.

    ``track_id`` is invented by the tracker and is never equal to a ``target_id`` by
    assumption (docs/conventions.md section 5), so scoring requires an explicit
    assignment computed after the run. Indexing truth by ``track_id`` would measure
    nothing at all.

    **The assignment is itself solved globally** (V0.5), by the same algorithm the
    tracker uses to associate measurements: cost is a track's mean position error
    against a candidate target over the samples they share, and the total is minimised
    under a one-to-one constraint. Pairing each track with whichever target it happens
    to be nearest would be greedy assignment wearing a different hat, with the same
    failure -- two tracks claiming one target, and a flattering RMSE from a mapping
    nobody checked.

    **Only confirmed tracks are candidates (V0.6).** A tentative track is one the
    tracker had not committed to, and on ``F_false_alarms`` 2418 are initiated and
    2408 deleted; letting them compete for a target would hand the assignment to
    whichever piece of clutter happened to sit nearest.

    **Unequal counts are allowed, and the leftovers are returned to the caller by
    omission.** Until V0.6 this function refused them, on the grounds that scoring the
    remainder would quietly report on a subset. That refusal assumed a tracker whose
    track count matched the target count by construction, which is exactly what track
    management stopped being true: a run now routinely ends with more confirmed tracks
    than targets, because a track can be dropped and the target picked up again under
    a new identity. Refusing would have left the scenarios this version exists to
    handle as the only ones that cannot be scored.

    The subset problem is real and is answered by reporting it rather than by
    refusing: ``evaluate_run`` records how many confirmed tracks went unassigned and
    what fraction of the run the assigned ones cover. Counting them *as* continuity
    and false-track metrics is still SYS-012 at V0.8.

    Args:
        estimates: The tracker's output.
        target_ids: Every target in the truth file.
        truth: Required when there is more than one of either. Omitting it for the
            one-to-one case keeps every V0.3 and V0.4 call site working unchanged.
        confirmed_only: Restrict candidates to confirmed tracks. Set false only to
            characterise the tentative population deliberately.

    Returns:
        ``track_id -> target_id`` for each track that was assigned. A confirmed track
        with no target left to claim is absent from the mapping.

    Raises:
        ValueError: If there are no candidate tracks, if truth is needed and absent,
            or if a track and a target share no sample and so cannot be compared.
    """
    candidates = [e for e in estimates if e.is_confirmed] if confirmed_only else list(estimates)
    track_ids = sorted({estimate.track_id for estimate in candidates})
    targets = sorted(set(target_ids))

    if not track_ids:
        raise ValueError(
            "no confirmed tracks to assign" if confirmed_only else "no tracks to assign"
        )

    if len(track_ids) == 1 and len(targets) == 1:
        return {track_ids[0]: targets[0]}

    if truth is None:
        raise ValueError(
            "truth is required to assign more than one track; without it there is "
            "nothing to compute an assignment cost from"
        )

    by_track: dict[int, list[TrackEstimate]] = {}
    for estimate in candidates:
        by_track.setdefault(estimate.track_id, []).append(estimate)

    cost = np.zeros((len(track_ids), len(targets)))
    for row, track_id in enumerate(track_ids):
        for column, target_id in enumerate(targets):
            errors = [
                float(
                    np.linalg.norm(
                        estimate.state[:2]
                        - truth[(target_id, round(estimate.t_s, TIME_DECIMALS))][:2]
                    )
                )
                for estimate in by_track[track_id]
                if (target_id, round(estimate.t_s, TIME_DECIMALS)) in truth
            ]
            if not errors:
                raise ValueError(
                    f"track {track_id} and target {target_id} share no timestamp, so "
                    "no assignment cost can be computed between them"
                )
            cost[row, column] = float(np.mean(errors))

    solution, _ = solve_assignment(cost)
    return {
        track_ids[row]: targets[column]
        for row, column in enumerate(solution)
        if column != UNASSIGNED
    }


def error_metrics(
    estimates: Sequence[TrackEstimate],
    truth: dict[tuple[int, float], np.ndarray],
    assignment: dict[int, int],
    since_s: float = 0.0,
) -> ErrorMetrics:
    """Position and velocity accuracy over the estimates at or after ``since_s``.

    Estimates belonging to a track the assignment left out are skipped -- see
    :func:`assign_tracks_to_targets` for why a run may now hold more confirmed tracks
    than targets, and ``evaluate_run`` for where that count is reported.

    Raises:
        ValueError: If any estimate has no matching truth row. A missing match means
            the two files describe different runs, and silently scoring the overlap
            would report a number for a comparison that was never made.
    """
    errors = []
    for estimate in estimates:
        if estimate.t_s < since_s:
            continue
        if estimate.track_id not in assignment:
            # A confirmed track the assignment had no target left for, or a tentative
            # one. Skipped rather than scored against someone else's target; how many
            # there were is reported by evaluate_run instead of hidden here.
            continue
        if estimate.is_delete:
            # A delete row's state is the same estimate the row before it already
            # recorded, carried forward to say the track ended. Counting it would
            # weight that one instant twice.
            continue
        key = (assignment[estimate.track_id], round(estimate.t_s, TIME_DECIMALS))
        if key not in truth:
            raise ValueError(
                f"no truth row for target {key[0]} at t = {key[1]}; "
                "truth.csv and tracks.jsonl are not from the same run"
            )
        errors.append(estimate.state - truth[key])

    if not errors:
        raise ValueError(f"no estimates at or after t = {since_s} s")

    error = np.array(errors)
    position_error = error[:, :2]
    velocity_error = error[:, 2:]

    return ErrorMetrics(
        samples=len(errors),
        # RMSE over the position *vector*: the root mean of the squared distance, not
        # the per-axis value. A per-axis RMSE understates the error a tracker actually
        # makes by a factor of about sqrt(2) and is not comparable to a published
        # figure.
        position_rmse_m=float(np.sqrt(np.mean(np.sum(position_error**2, axis=1)))),
        velocity_rmse_mps=float(np.sqrt(np.mean(np.sum(velocity_error**2, axis=1)))),
        position_max_error_m=float(np.max(np.linalg.norm(position_error, axis=1))),
        position_bias_m=(
            float(np.mean(position_error[:, 0])),
            float(np.mean(position_error[:, 1])),
        ),
    )


def consistency_metrics(
    estimates: Sequence[TrackEstimate],
    confidence: float = 0.95,
    gate_probability: float | None = None,
    confirmed_only: bool = True,
    degrees_of_freedom: int = NIS_DOF_POSITION,
    sensor_ids: Collection[str] | None = None,
) -> ConsistencyMetrics:
    """NIS statistics over the update estimates (SYS-006).

    Init rows are excluded. An init row carries no innovation, so its recorded NIS of
    zero is not a chi-squared sample and including it would bias the mean downward and
    push one sample outside the lower bound. Delete rows are excluded for the same
    reason.

    Args:
        estimates: Rows read from ``tracks.jsonl``.
        confidence: Central mass of the per-sample interval SYS-006 counts against.
        gate_probability: The gate the run was tracked with, from
            ``tracker_config.json``. When given, the expected mean and the standard
            error are the *truncated* ones -- see
            :func:`~mstt.tracking.kalman.chi_squared_two_dof_truncated_moments`.
            ``None`` means the NIS was not gated, which from V0.6 is only true of
            hand-built data in tests.
        confirmed_only: Restrict to rows whose track had confirmed. Default true, and
            the default matters: on ``F_false_alarms`` 2418 tracks are initiated and
            2408 deleted, so a statistic over every row would average the filter's
            performance against targets together with its performance against clutter
            and describe neither. Set false only to characterise the tentative
            population deliberately.
        degrees_of_freedom: The measurement dimension of the sensors scored: 2 for a
            radar's converted position, 1 for a camera's pixel column (V0.9). Every
            expectation here depends on it.
        sensor_ids: Score only updates from these sensors. ``None`` scores every
            update, which is only meaningful when all sensors share one measurement
            dimension -- averaging a 2-dof NIS with a 1-dof NIS gives a number whose
            expectation is a mixture nobody asked for. Measured on I_radar_camera:
            1.4833 against a 2-dof expectation of 1.9862, -8.7 standard errors, from a
            filter whose radar and camera NIS are each on target.
    """
    if degrees_of_freedom not in (1, NIS_DOF_POSITION):
        raise ValueError(f"degrees_of_freedom must be 1 or 2, got {degrees_of_freedom!r}")
    rows = [estimate for estimate in estimates if estimate.is_update]
    if sensor_ids is not None:
        rows = [estimate for estimate in rows if estimate.sensor_id in sensor_ids]
    if confirmed_only:
        rows = [estimate for estimate in rows if estimate.is_confirmed]
    samples = [estimate.nis for estimate in rows]
    if not samples:
        raise ValueError(
            "no confirmed update estimates to compute NIS over"
            if confirmed_only
            else "no update estimates to compute NIS over"
        )

    two_dof = degrees_of_freedom == NIS_DOF_POSITION
    # The 2-dof route is the closed form it has always been, so radar-only runs score
    # to the same bits as before V0.9.
    lower, upper = (
        chi_squared_two_dof_interval(confidence)
        if two_dof
        else chi_squared_interval(degrees_of_freedom, confidence)
    )
    inside = [lower <= value <= upper for value in samples]

    count = len(samples)
    mean_nis = float(np.mean(samples))

    if gate_probability is None:
        expected_mean = float(degrees_of_freedom)
        variance = 2.0 * degrees_of_freedom
    elif two_dof:
        expected_mean, variance = chi_squared_two_dof_truncated_moments(gate_probability)
    else:
        expected_mean, variance = chi_squared_one_dof_truncated_moments(gate_probability)

    mean_se = math.sqrt(variance / count)
    fraction = float(np.mean(inside))
    fraction_se = math.sqrt(confidence * (1.0 - confidence) / count)

    return ConsistencyMetrics(
        samples=count,
        degrees_of_freedom=degrees_of_freedom,
        gate_probability=gate_probability,
        mean_nis=mean_nis,
        expected_mean_nis=expected_mean,
        mean_nis_standard_error=mean_se,
        mean_nis_deviation_se=(mean_nis - expected_mean) / mean_se,
        fraction_inside_interval=fraction,
        fraction_standard_error=fraction_se,
        fraction_deviation_se=(fraction - confidence) / fraction_se,
        interval=(lower, upper),
        confidence=confidence,
    )


class TooFewSamplesError(ValueError):
    """A phase has too few NEES samples for the interval on its mean to mean anything.

    Its own type so that :func:`evaluate_run` can record the phase as unscored and
    score the rest of the run, while any other ValueError -- files from different runs,
    an unknown phase -- still stops it.
    """

    def __init__(self, phase: str, samples: int) -> None:
        super().__init__(
            f"phase {phase!r} has only {samples} sample(s); at least "
            f"{MIN_SAMPLES_FOR_NORMAL_APPROXIMATION} are needed for the interval on "
            f"the mean to be meaningful"
        )
        self.phase = phase
        self.samples = samples


@dataclass(frozen=True)
class EstimationConsistency:
    """How honest the filter's covariance is about its own *estimate* (NEES).

    The companion to :class:`ConsistencyMetrics`, and not a duplicate of it. NIS asks
    whether each one-step prediction was as wrong as the filter expected, in
    measurement space. NEES asks whether the estimate itself is as wrong as P claims,
    in state space. **A filter can pass the first and fail the second**, and at V0.4 it
    does: through a turn, NIS reads 2.09 against an expected 2.0 while NEES reads 9.19
    against an expected 4.0. The innovations are honest; the estimate is not.

    NEES needs ground truth and so cannot run on real sensor data, which is why
    SYS-006 is written around NIS. In simulation the truth is available, so there is no
    reason not to check it -- and SYS-006 alone would have let this pass unnoticed.
    """

    phase: str
    """``all``, ``straight``, or ``manoeuvring``."""
    samples: int
    degrees_of_freedom: int
    mean_nees: float
    expected_mean_nees: float
    mean_nees_standard_error: float
    mean_nees_deviation_se: float
    interval_on_the_mean: tuple[float, float]
    """Two-sided 95% interval the *time-averaged* NEES should fall in.

    ``k +/- z * sqrt(2k/n)``, the central-limit interval on the mean of n chi-squared
    samples, each with variance ``2k``. The exact interval would be that of
    ``chi2(n*k)/n``, but evaluating its CDF directly overflows a double once ``n*k``
    reaches a few hundred -- the series term peaks near ``e^(n*k/2)``. At the sample
    counts here the normal approximation is accurate to well under the width of the
    interval, and it is honest about being an approximation; a closed form computed in
    log space would be more code for no difference in the conclusion.
    """
    fraction_inside_per_sample_interval: float
    """Fraction of individual samples inside the per-sample chi-squared interval.

    Reported as context, not as the criterion. It is a weak test: a distribution
    shifted well off its expectation can still place most of its mass inside a wide
    interval, which is exactly what a mean NEES of 1.87 against 4.0 does.
    """
    per_sample_interval: tuple[float, float]
    confidence: float

    @property
    def is_consistent(self) -> bool:
        """True when the time-averaged NEES falls inside its 95% interval."""
        lower, upper = self.interval_on_the_mean
        return lower <= self.mean_nees <= upper

    @property
    def verdict(self) -> str:
        if self.is_consistent:
            return "consistent"
        return "overconfident" if self.mean_nees > self.expected_mean_nees else "underconfident"


def estimation_consistency(
    estimates: Sequence[TrackEstimate],
    truth: dict[tuple[int, float], np.ndarray],
    assignment: dict[int, int],
    since_s: float = 0.0,
    phase: str = PHASE_ALL,
    manoeuvre_intervals: Sequence[tuple[float, float]] = (),
    confidence: float = 0.95,
) -> EstimationConsistency:
    """NEES statistics over the update estimates, optionally restricted to one phase.

    Args:
        estimates: The tracker's output.
        truth: Ground truth, from :func:`load_truth`.
        assignment: Track-to-target mapping, from :func:`assign_tracks_to_targets`.
        since_s: Samples before this time are excluded, as for :func:`error_metrics`.
        phase: ``all``, ``straight``, or ``manoeuvring``. The split is what makes the
            V0.4 finding visible: averaged over a run that is mostly straight, a
            serious inconsistency during the turns is diluted into something that
            looks tolerable.
        manoeuvre_intervals: ``(start_s, end_s)`` pairs, half-open, from the run
            summary. Required for anything but ``all``.

    Raises:
        ValueError: On an unknown phase, a phase other than ``all`` with no intervals,
            or too few samples for the interval on the mean to mean anything.
    """
    if phase not in (PHASE_ALL, PHASE_STRAIGHT, PHASE_MANOEUVRING):
        raise ValueError(f"unknown phase {phase!r}")
    if phase != PHASE_ALL and not manoeuvre_intervals:
        raise ValueError(f"phase {phase!r} requires manoeuvre_intervals")

    def in_a_manoeuvre(t_s: float) -> bool:
        return any(start <= t_s < end for start, end in manoeuvre_intervals)

    samples = []
    for estimate in estimates:
        if not estimate.is_update or estimate.t_s < since_s:
            continue
        if estimate.track_id not in assignment:
            # A tentative track, or a confirmed one the assignment had no target left
            # for. The same rule error_metrics applies, and for the same reason: NEES
            # against someone else's target is not a statistic about anything.
            continue
        if phase == PHASE_STRAIGHT and in_a_manoeuvre(estimate.t_s):
            continue
        if phase == PHASE_MANOEUVRING and not in_a_manoeuvre(estimate.t_s):
            continue

        key = (assignment[estimate.track_id], round(estimate.t_s, TIME_DECIMALS))
        if key not in truth:
            raise ValueError(
                f"no truth row for target {key[0]} at t = {key[1]}; "
                "truth.csv and tracks.jsonl are not from the same run"
            )
        samples.append(
            normalized_estimation_error_squared(estimate.state - truth[key], estimate.covariance)
        )

    count = len(samples)
    if count < MIN_SAMPLES_FOR_NORMAL_APPROXIMATION:
        raise TooFewSamplesError(phase, count)

    mean_nees = float(np.mean(samples))
    standard_error = math.sqrt(2.0 * NEES_DOF / count)
    half_width = NORMAL_95 * standard_error
    lower, upper = chi_squared_interval(NEES_DOF, confidence)

    return EstimationConsistency(
        phase=phase,
        samples=count,
        degrees_of_freedom=NEES_DOF,
        mean_nees=mean_nees,
        expected_mean_nees=float(NEES_DOF),
        mean_nees_standard_error=standard_error,
        mean_nees_deviation_se=(mean_nees - NEES_DOF) / standard_error,
        interval_on_the_mean=(NEES_DOF - half_width, NEES_DOF + half_width),
        fraction_inside_per_sample_interval=float(
            np.mean([lower <= value <= upper for value in samples])
        ),
        per_sample_interval=(lower, upper),
        confidence=confidence,
    )


def read_sensor_positions_for_plot(run_dir: Path | str) -> dict[str, tuple[float, float]]:
    """Sensor positions from a run's summary, keyed by sensor id.

    A measurement is expressed relative to its own sensor, so anything converting one
    to world coordinates needs this. The C++ engine reads the same field for the same
    reason; the name carries ``for_plot`` only to keep it distinct from the engine's
    own reader, which lives on the other side of the language boundary.
    """
    summary_path = Path(run_dir) / "run_summary.json"
    if not summary_path.is_file():
        return {}
    summary = json.loads(summary_path.read_text())
    return {
        sensor_id: (float(position[0]), float(position[1]))
        for sensor_id, position in summary.get("sensor_positions", {}).items()
    }


def read_manoeuvre_intervals(run_dir: Path | str) -> tuple[tuple[float, float], ...]:
    """Read ``(start_s, end_s)`` pairs from a run's summary, across all targets.

    Returns an empty tuple for a run with no manoeuvres, which is every scenario
    before V0.4 and is why the field is optional.
    """
    summary_path = Path(run_dir) / "run_summary.json"
    if not summary_path.is_file():
        return ()
    summary = json.loads(summary_path.read_text())
    return tuple(
        (float(segment["start_s"]), float(segment["end_s"]))
        for segments in summary.get("manoeuvre_intervals", {}).values()
        for segment in segments
    )


@dataclass(frozen=True)
class MeasurementBaseline:
    """Accuracy of the raw converted measurements, with no filtering at all.

    The figure the filter has to beat, and the only honest way to state what the filter
    is worth. A position RMSE quoted on its own says nothing: on this geometry a single
    radar return already locates the target to within a few metres along range, and to
    within several more across it. Without the baseline, "1.8 m RMSE" could describe
    either a filter that halved the sensor's error or one that made it worse.

    Computed by joining measurements.jsonl to truth.csv through measurement_truth.csv.
    Using the evaluation key here is correct: that file exists for scoring, and this is
    scoring. What would not be legitimate is letting the *tracker* read it.
    """

    samples: int
    """Measurements that came from a target. False alarms are not samples of anything.
    """
    false_alarms_skipped: int
    """Measurements that came from nothing, excluded from the figures above (V0.6).

    Reported rather than merely dropped, because the ratio is the difficulty of the
    scenario: on ``F_false_alarms`` it is 2459 against 601, so four measurements in
    five correspond to no target at all. A baseline RMSE quoted without it would make
    F look as easy as B.
    """
    position_rmse_m: float
    position_max_error_m: float

    @property
    def false_alarm_fraction(self) -> float:
        total = self.samples + self.false_alarms_skipped
        return self.false_alarms_skipped / total if total else 0.0


def measurement_baseline(run_dir: Path | str) -> MeasurementBaseline:
    """RMSE of the converted radar measurements against truth, before filtering.

    Radar rows only. A camera's pixel column has no range, so it cannot be converted
    to a position and has no position error; camera rows are skipped (V0.9).

    False alarms are skipped and counted, not scored. A false alarm has no true
    position, so there is no error to compute for it -- the baseline is the accuracy of
    the returns that *did* come from a target, which is exactly the figure the filter
    has to beat.

    **This refused a cluttered run until V0.6**, raising rather than skipping, on the
    grounds that a clutter-free scenario should be used instead. That was defensible
    while no cluttered scenario could be tracked at all. It stopped being defensible
    the moment track management made ``B_single_noisy`` and ``F_false_alarms``
    trackable: the rule would have left the two scenarios this version exists to
    handle as the only two that could not be scored.

    Raises:
        ValueError: If the run contains no measurement from a target at all, which
            leaves nothing to compare the filter against.
    """
    import csv

    run_dir = Path(run_dir)
    truth = load_truth(run_dir / "truth.csv")

    with (run_dir / "measurement_truth.csv").open() as handle:
        key = {int(row["meas_id"]): int(row["target_id"]) for row in csv.DictReader(handle)}

    sensor_positions = json.loads((run_dir / "run_summary.json").read_text())["sensor_positions"]

    errors = []
    false_alarms = 0
    for measurement in read_measurements_jsonl(run_dir / "measurements.jsonl"):
        if measurement.frame != "polar":
            continue
        target_id = key[measurement.meas_id]
        if target_id == FALSE_ALARM_TARGET_ID:
            false_alarms += 1
            continue
        position, _ = convert_radar_measurement(
            measurement, tuple(sensor_positions[measurement.sensor_id])
        )
        truth_key = (target_id, round(measurement.t_s, TIME_DECIMALS))
        errors.append(position - truth[truth_key][:2])

    if not errors:
        raise ValueError(
            f"{run_dir}/measurements.jsonl contains no measurement from a target"
            + (f" ({false_alarms} false alarms)" if false_alarms else "")
        )

    error = np.array(errors)
    return MeasurementBaseline(
        samples=len(errors),
        false_alarms_skipped=false_alarms,
        position_rmse_m=float(np.sqrt(np.mean(np.sum(error**2, axis=1)))),
        position_max_error_m=float(np.max(np.linalg.norm(error, axis=1))),
    )


@dataclass(frozen=True)
class RunMetrics:
    """Everything measured about one tracker run."""

    scenario_name: str
    tracker_config: TrackerConfig
    """How the run was tracked. Carried so that a recorded figure can never be read
    without the settings that produced it -- the gate in particular, since it changes
    what a consistent mean NIS even is."""
    track_count: int
    """Confirmed tracks that were assigned a target, and so are scored below."""
    confirmed_track_count: int
    """Confirmed tracks in the run (V0.6)."""
    unassigned_confirmed_tracks: int
    """Confirmed tracks the assignment had no target left for (V0.6).

    **Not a false-track count, and should not be read as one.** It cannot tell a track
    following clutter from a second identity on a real target. ``continuity`` can, from
    the evaluation key: on ``F_false_alarms`` the two unassigned tracks here are one of
    each.
    """
    initiated_track_count: int
    """Tracks initiated over the run, confirmed or not (V0.6). On a cluttered run this
    is dominated by clutter the lifecycle went on to discard."""
    scored_scan_fraction: float
    """Fraction of the run's scans at which a scored track has an estimate (V0.6).

    The honest qualifier on every accuracy figure here. When a target is handed from
    one identity to another, only one of them is assigned a target, so the RMSE below
    describes that one track and not the whole run.

    Counted over distinct timestamps, not as a ratio of first-to-last spans. A span
    ratio cannot see a hole: a track present at the first scan and the last and absent
    for the thirty seconds between them would read as complete coverage.
    """
    continuity: ContinuityMetrics
    """SYS-012's track continuity and false-track count, from measurement provenance
    (V0.8, ADR-019). Simulation only: it needs the evaluation key."""
    association: AssociationMetrics
    """Time to confirm, missed targets and association rates, from the same provenance
    (V1.0). Simulation only, for the same reason."""
    estimate_count: int
    update_count: int
    settling_s: float
    whole_run: ErrorMetrics
    steady_state: ErrorMetrics
    consistency: ConsistencyMetrics
    """SYS-006 over the two-dimensional (radar) sensors together: exactly the figure
    every run before V0.9 reported, so radar-only runs compare across versions."""
    consistency_by_sensor: dict[str, ConsistencyMetrics]
    """SYS-006 per sensor, each against its own degrees of freedom (V0.9). A camera's
    NIS has one, a radar's two; see :func:`consistency_metrics` for what pooling them
    does."""
    estimation: tuple[EstimationConsistency, ...]
    """NEES by phase: ``all`` always, plus ``straight`` and ``manoeuvring`` when the
    run contains a manoeuvre -- each only if it has enough samples."""
    unscored_phases: dict[str, int]
    """Phases with too few samples to score, and how many they had (V1.0).

    A track broken mid-turn leaves the turn with few scored samples, since the
    assignment scores one track per target. Until V1.0 that aborted the whole
    evaluation, and with it the RMSE and the continuity figures that record the break;
    now the phase is named here and everything else is scored."""
    baseline: MeasurementBaseline
    improvement_factor: float
    """Baseline position RMSE divided by the filter's steady-state position RMSE.

    What the filter is worth, as one number. Greater than one means the filter beats a
    single measurement; below one would mean it is adding error, which a plot would not
    necessarily show.
    """

    @property
    def meets_sys_006(self) -> bool:
        """SYS-006 holds for every sensor separately; one passing sensor cannot carry
        another that fails."""
        return all(block.meets_sys_006 for block in self.consistency_by_sensor.values())

    def as_dict(self) -> dict:
        data = asdict(self)
        # The headline figures are properties, which asdict does not see.
        data["continuity"] = self.continuity.as_dict()
        data["association"] = self.association.as_dict()
        data["consistency"]["meets_sys_006"] = self.consistency.meets_sys_006
        for sensor_id, block in self.consistency_by_sensor.items():
            data["consistency_by_sensor"][sensor_id]["meets_sys_006"] = block.meets_sys_006
        for recorded, computed in zip(data["estimation"], self.estimation, strict=True):
            recorded["is_consistent"] = computed.is_consistent
            recorded["verdict"] = computed.verdict
        return data


def measurement_dimensions(run_dir: Path | str) -> dict[str, int]:
    """Each sensor's measurement dimension, read from its own rows (V0.9).

    Taken from measurements.jsonl rather than inferred from sensor_type, so that a
    sensor is scored by what it actually reported. A sensor whose rows disagree with
    one another is a defect in the file and is refused.
    """
    dimensions: dict[str, int] = {}
    for measurement in read_measurements_jsonl(Path(run_dir) / "measurements.jsonl"):
        dimension = len(measurement.values)
        if dimensions.setdefault(measurement.sensor_id, dimension) != dimension:
            raise ValueError(
                f"sensor {measurement.sensor_id!r} reports measurements of more than one "
                f"dimension ({dimensions[measurement.sensor_id]} and {dimension})"
            )
    return dimensions


def evaluate_run(
    run_dir: Path | str,
    scenario_name: str | None = None,
    settling_s: float = DEFAULT_SETTLING_S,
) -> RunMetrics:
    """Score a run directory: ``truth.csv`` against ``tracks.jsonl``."""
    run_dir = Path(run_dir)
    estimates = list(read_tracks_jsonl(run_dir / "tracks.jsonl"))
    if not estimates:
        raise ValueError(f"{run_dir}/tracks.jsonl contains no estimates")

    tracker_config = read_tracker_config(run_dir)
    truth = load_truth(run_dir / "truth.csv")
    target_ids = {target_id for target_id, _ in truth}
    assignment = assign_tracks_to_targets(estimates, target_ids, truth)

    steady_state = error_metrics(estimates, truth, assignment, since_s=settling_s)
    baseline = measurement_baseline(run_dir)
    sensor_dofs = measurement_dimensions(run_dir)

    intervals = read_manoeuvre_intervals(run_dir)
    phases = [PHASE_ALL] + ([PHASE_STRAIGHT, PHASE_MANOEUVRING] if intervals else [])
    scored, unscored_phases = [], {}
    for phase in phases:
        try:
            scored.append(
                estimation_consistency(
                    estimates,
                    truth,
                    assignment,
                    since_s=settling_s,
                    phase=phase,
                    manoeuvre_intervals=intervals,
                )
            )
        except TooFewSamplesError as error:
            unscored_phases[error.phase] = error.samples
    estimation = tuple(scored)

    key = read_measurement_truth_csv(run_dir / "measurement_truth.csv")
    continuity = continuity_metrics(estimates, key)
    times = {m.meas_id: m.t_s for m in read_measurements_jsonl(run_dir / "measurements.jsonl")}

    confirmed_ids = {e.track_id for e in estimates if e.is_confirmed}
    run_scans = {round(e.t_s, TIME_DECIMALS) for e in estimates}
    scored_scans = {
        round(e.t_s, TIME_DECIMALS)
        for e in estimates
        if e.track_id in assignment and not e.is_delete
    }

    return RunMetrics(
        scenario_name=scenario_name or run_dir.name,
        track_count=len(set(assignment)),
        confirmed_track_count=len(confirmed_ids),
        unassigned_confirmed_tracks=len(confirmed_ids - set(assignment)),
        initiated_track_count=len({e.track_id for e in estimates}),
        scored_scan_fraction=(len(scored_scans) / len(run_scans)) if run_scans else 0.0,
        continuity=continuity,
        association=association_metrics(estimates, key, times, continuity),
        estimate_count=len(estimates),
        update_count=sum(1 for estimate in estimates if estimate.is_update),
        settling_s=settling_s,
        whole_run=error_metrics(estimates, truth, assignment),
        steady_state=steady_state,
        consistency=consistency_metrics(
            estimates,
            gate_probability=tracker_config.gate_probability,
            sensor_ids={s for s, dof in sensor_dofs.items() if dof == NIS_DOF_POSITION},
        ),
        consistency_by_sensor={
            sensor_id: consistency_metrics(
                estimates,
                gate_probability=tracker_config.gate_probability,
                degrees_of_freedom=dof,
                sensor_ids={sensor_id},
            )
            for sensor_id, dof in sorted(sensor_dofs.items())
            if any(e.is_update and e.is_confirmed and e.sensor_id == sensor_id for e in estimates)
        },
        tracker_config=tracker_config,
        estimation=estimation,
        unscored_phases=unscored_phases,
        baseline=baseline,
        improvement_factor=baseline.position_rmse_m / steady_state.position_rmse_m,
    )
