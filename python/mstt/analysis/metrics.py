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
from collections.abc import Iterable, Sequence
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from mstt.io.measurement_jsonl import FALSE_ALARM_TARGET_ID, read_measurements_jsonl
from mstt.io.track_jsonl import TrackEstimate, read_tracks_jsonl
from mstt.tracking.association import UNASSIGNED, solve_assignment
from mstt.tracking.kalman import (
    NEES_DOF,
    NIS_DOF_POSITION,
    chi_squared_interval,
    chi_squared_two_dof_interval,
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
    mean_nis: float
    expected_mean_nis: float
    mean_nis_standard_error: float
    """Standard error of the mean NIS, ``sqrt(2 * dof / n)``.

    A chi-squared variable with k degrees of freedom has variance 2k, so the mean of n
    samples has standard error ``sqrt(2k/n)``. Reported because a measured mean of 1.87
    against an expected 2.0 looks like a discrepancy and usually is not: judging it
    requires knowing how far it should wander. Eyeballing a statistic without its
    standard error is how a correct filter gets retuned into an incorrect one -- the
    same mistake V0.2 avoided with scenario E's detection rate.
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

    Args:
        estimates: The tracker's output.
        target_ids: Every target in the truth file.
        truth: Required when there is more than one of either. Omitting it for the
            one-to-one case keeps every V0.3 and V0.4 call site working unchanged.

    Raises:
        ValueError: If the counts differ, if truth is needed and absent, or if a
            track and a target share no sample and so cannot be compared.
    """
    track_ids = sorted({estimate.track_id for estimate in estimates})
    targets = sorted(set(target_ids))

    if len(track_ids) == 1 and len(targets) == 1:
        return {track_ids[0]: targets[0]}

    if len(track_ids) != len(targets):
        # Unequal counts mean a missed or spurious track, and scoring the remainder
        # would quietly report on a subset. Counting those is track continuity and
        # false-track rate -- SYS-012 at V0.8, which needs the track management of
        # V0.6 before either number means anything.
        raise ValueError(
            f"cannot assign {len(track_ids)} track(s) to {len(targets)} target(s): the "
            "counts must match. Unequal counts are track continuity and false-track "
            "rate, which are SYS-012 at V0.8."
        )
    if truth is None:
        raise ValueError(
            "truth is required to assign more than one track; without it there is "
            "nothing to compute an assignment cost from"
        )

    by_track: dict[int, list[TrackEstimate]] = {}
    for estimate in estimates:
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

    Raises:
        ValueError: If any estimate has no matching truth row. A missing match means
            the two files describe different runs, and silently scoring the overlap
            would report a number for a comparison that was never made.
    """
    errors = []
    for estimate in estimates:
        if estimate.t_s < since_s:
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
    estimates: Sequence[TrackEstimate], confidence: float = 0.95
) -> ConsistencyMetrics:
    """NIS statistics over the update estimates (SYS-006).

    Init rows are excluded. An init row carries no innovation, so its recorded NIS of
    zero is not a chi-squared sample and including it would bias the mean downward and
    push one sample outside the lower bound.
    """
    samples = [estimate.nis for estimate in estimates if estimate.is_update]
    if not samples:
        raise ValueError("no update estimates to compute NIS over")

    lower, upper = chi_squared_two_dof_interval(confidence)
    inside = [lower <= value <= upper for value in samples]

    count = len(samples)
    mean_nis = float(np.mean(samples))
    mean_se = math.sqrt(2.0 * NIS_DOF_POSITION / count)
    fraction = float(np.mean(inside))
    fraction_se = math.sqrt(confidence * (1.0 - confidence) / count)

    return ConsistencyMetrics(
        samples=count,
        degrees_of_freedom=NIS_DOF_POSITION,
        mean_nis=mean_nis,
        expected_mean_nis=float(NIS_DOF_POSITION),
        mean_nis_standard_error=mean_se,
        mean_nis_deviation_se=(mean_nis - NIS_DOF_POSITION) / mean_se,
        fraction_inside_interval=fraction,
        fraction_standard_error=fraction_se,
        fraction_deviation_se=(fraction - confidence) / fraction_se,
        interval=(lower, upper),
        confidence=confidence,
    )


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
        raise ValueError(
            f"phase {phase!r} has only {count} sample(s); at least "
            f"{MIN_SAMPLES_FOR_NORMAL_APPROXIMATION} are needed for the interval on "
            f"the mean to be meaningful"
        )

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
    position_rmse_m: float
    position_max_error_m: float


def measurement_baseline(run_dir: Path | str) -> MeasurementBaseline:
    """RMSE of the converted radar measurements against truth, before filtering.

    Raises:
        ValueError: If the run has no measurements, or if any measurement is a false
            alarm. A false alarm has no true position, so including it would score the
            filter against clutter. Scenario G is clutter-free for exactly this reason;
            a cluttered run must be scored with the data association of V0.5.
    """
    import csv

    run_dir = Path(run_dir)
    truth = load_truth(run_dir / "truth.csv")

    with (run_dir / "measurement_truth.csv").open() as handle:
        key = {int(row["meas_id"]): int(row["target_id"]) for row in csv.DictReader(handle)}

    sensor_positions = json.loads((run_dir / "run_summary.json").read_text())["sensor_positions"]

    errors = []
    for measurement in read_measurements_jsonl(run_dir / "measurements.jsonl"):
        target_id = key[measurement.meas_id]
        if target_id == FALSE_ALARM_TARGET_ID:
            raise ValueError(
                f"{run_dir} contains false alarms; a measurement-only baseline is "
                "defined only for clutter-free runs"
            )
        position, _ = convert_radar_measurement(
            measurement, tuple(sensor_positions[measurement.sensor_id])
        )
        truth_key = (target_id, round(measurement.t_s, TIME_DECIMALS))
        errors.append(position - truth[truth_key][:2])

    if not errors:
        raise ValueError(f"{run_dir}/measurements.jsonl contains no measurements")

    error = np.array(errors)
    return MeasurementBaseline(
        samples=len(errors),
        position_rmse_m=float(np.sqrt(np.mean(np.sum(error**2, axis=1)))),
        position_max_error_m=float(np.max(np.linalg.norm(error, axis=1))),
    )


@dataclass(frozen=True)
class RunMetrics:
    """Everything measured about one tracker run."""

    scenario_name: str
    track_count: int
    estimate_count: int
    update_count: int
    settling_s: float
    whole_run: ErrorMetrics
    steady_state: ErrorMetrics
    consistency: ConsistencyMetrics
    estimation: tuple[EstimationConsistency, ...]
    """NEES by phase: ``all`` always, plus ``straight`` and ``manoeuvring`` when the
    run contains a manoeuvre."""
    baseline: MeasurementBaseline
    improvement_factor: float
    """Baseline position RMSE divided by the filter's steady-state position RMSE.

    What the filter is worth, as one number. Greater than one means the filter beats a
    single measurement; below one would mean it is adding error, which a plot would not
    necessarily show.
    """

    def as_dict(self) -> dict:
        data = asdict(self)
        data["consistency"]["meets_sys_006"] = self.consistency.meets_sys_006
        for recorded, computed in zip(data["estimation"], self.estimation, strict=True):
            recorded["is_consistent"] = computed.is_consistent
            recorded["verdict"] = computed.verdict
        return data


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

    truth = load_truth(run_dir / "truth.csv")
    target_ids = {target_id for target_id, _ in truth}
    assignment = assign_tracks_to_targets(estimates, target_ids, truth)

    steady_state = error_metrics(estimates, truth, assignment, since_s=settling_s)
    baseline = measurement_baseline(run_dir)

    intervals = read_manoeuvre_intervals(run_dir)
    phases = [PHASE_ALL] + ([PHASE_STRAIGHT, PHASE_MANOEUVRING] if intervals else [])
    estimation = tuple(
        estimation_consistency(
            estimates,
            truth,
            assignment,
            since_s=settling_s,
            phase=phase,
            manoeuvre_intervals=intervals,
        )
        for phase in phases
    )

    return RunMetrics(
        scenario_name=scenario_name or run_dir.name,
        track_count=len(set(assignment)),
        estimate_count=len(estimates),
        update_count=sum(1 for estimate in estimates if estimate.is_update),
        settling_s=settling_s,
        whole_run=error_metrics(estimates, truth, assignment),
        steady_state=steady_state,
        consistency=consistency_metrics(estimates),
        estimation=estimation,
        baseline=baseline,
        improvement_factor=baseline.position_rmse_m / steady_state.position_rmse_m,
    )
