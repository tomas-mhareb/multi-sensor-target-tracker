"""How soon each target was confirmed, which were missed, and how many measurements
were associated (V1.0; the specification's section 17).

From the same provenance join as continuity (ADR-019): ``tracks.jsonl`` says which
track consumed each measurement and in what status, and ``measurement_truth.csv`` says
which target produced it. So, like continuity, these are simulation-only.

**Credited, not merely confirmed.** A detection counts as *correctly* associated when
it is consumed by a confirmed track that continuity credits with the same target --
the target that supplied most of the track's real measurements. Counting any
confirmed track would let a mis-association pass as tracking: where two targets cross
(``D_crossing``) the first detection of one can be taken by the other's confirmed
track, and the target would read as confirmed with no delay at all.

**Definitions.** For each target, with ``t`` the measurement time:

- **Time to confirm** (the tracking latency): ``t`` of the first of its detections
  consumed by a confirmed track credited with it, minus ``t`` of its first detection.
  The detections a track takes while tentative do not count, so the confirmation rule
  is inside the figure: that delay is the price of not reporting clutter.
- **Missed**: detected, but never consumed by a confirmed track credited with it. A
  target no sensor ever detected is the sensor's miss, not the tracker's, and is not in
  the evaluation key at all.

And over the run:

- **Associated**: target detections consumed by any confirmed track, over all target
  detections.
- **Correctly associated**: those consumed by a confirmed track credited with their own
  target. Associated minus correctly associated is the mis-association rate.
- **False alarms associated**: false alarms consumed by a confirmed track, over all false
  alarms. Absent, not zero, when a run has no false alarms.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass

from mstt.analysis.continuity import ContinuityMetrics, consumed_by
from mstt.io.measurement_jsonl import FALSE_ALARM_TARGET_ID
from mstt.io.track_jsonl import CONFIRMED_STATUS, TrackEstimate


@dataclass(frozen=True)
class TargetLatency:
    """When one target was first detected, and first confirmed by its own track."""

    target_id: int
    first_detection_s: float
    first_confirmed_s: float | None
    """``None`` when no confirmed track credited with this target ever consumed one of
    its detections."""

    @property
    def missed(self) -> bool:
        return self.first_confirmed_s is None

    @property
    def time_to_confirm_s(self) -> float | None:
        if self.first_confirmed_s is None:
            return None
        return self.first_confirmed_s - self.first_detection_s


@dataclass(frozen=True)
class AssociationMetrics:
    """Tracking latency, missed targets and association rates for one run."""

    targets: tuple[TargetLatency, ...]
    detections: int
    associated: int
    correctly_associated: int
    false_alarms: int
    false_alarms_associated: int

    @property
    def missed_targets(self) -> int:
        return sum(1 for target in self.targets if target.missed)

    def _latencies(self) -> list[float]:
        return [t.time_to_confirm_s for t in self.targets if t.time_to_confirm_s is not None]

    @property
    def mean_time_to_confirm_s(self) -> float | None:
        latencies = self._latencies()
        return sum(latencies) / len(latencies) if latencies else None

    @property
    def max_time_to_confirm_s(self) -> float | None:
        latencies = self._latencies()
        return max(latencies) if latencies else None

    @property
    def associated_fraction(self) -> float:
        return self.associated / self.detections

    @property
    def correctly_associated_fraction(self) -> float:
        return self.correctly_associated / self.detections

    @property
    def false_alarms_associated_fraction(self) -> float | None:
        if self.false_alarms == 0:
            return None
        return self.false_alarms_associated / self.false_alarms

    def as_dict(self) -> dict:
        return {
            "missed_targets": self.missed_targets,
            "mean_time_to_confirm_s": self.mean_time_to_confirm_s,
            "max_time_to_confirm_s": self.max_time_to_confirm_s,
            "detections": self.detections,
            "associated": self.associated,
            "associated_fraction": self.associated_fraction,
            "correctly_associated": self.correctly_associated,
            "correctly_associated_fraction": self.correctly_associated_fraction,
            "false_alarms": self.false_alarms,
            "false_alarms_associated": self.false_alarms_associated,
            "false_alarms_associated_fraction": self.false_alarms_associated_fraction,
            "targets": [
                {
                    "target_id": t.target_id,
                    "first_detection_s": t.first_detection_s,
                    "first_confirmed_s": t.first_confirmed_s,
                    "time_to_confirm_s": t.time_to_confirm_s,
                }
                for t in self.targets
            ],
        }


def association_metrics(
    estimates: Sequence[TrackEstimate],
    key: Mapping[int, int],
    times: Mapping[int, float],
    continuity: ContinuityMetrics,
) -> AssociationMetrics:
    """Latency, missed targets and association rates, from provenance.

    Args:
        estimates: Every row of ``tracks.jsonl``.
        key: ``meas_id -> target_id`` from ``measurement_truth.csv``.
        times: ``meas_id -> t_s`` from ``measurements.jsonl``.
        continuity: The same run's continuity, for which target each track is
            credited with.

    Raises:
        ValueError: If a measurement in the key has no time -- the files are from
            different runs -- or the key holds no target.
    """
    missing = [meas_id for meas_id in key if meas_id not in times]
    if missing:
        raise ValueError(
            f"{len(missing)} measurement(s) in the evaluation key, meas_id {missing[0]} "
            "first, are not in measurements.jsonl: the files are from different runs"
        )
    consumption = consumed_by(estimates, key)
    credited = {track.track_id: track.label for track in continuity.tracks}

    def confirmed_track(meas_id: int) -> int | None:
        row = consumption.get(meas_id)
        if row is None or row.status != CONFIRMED_STATUS:
            return None
        return row.track_id

    detection_times: dict[int, list[float]] = {}
    confirmed_times: dict[int, list[float]] = {}
    associated = correct = false_alarms = false_alarms_associated = 0
    for meas_id, target_id in key.items():
        track_id = confirmed_track(meas_id)
        if target_id == FALSE_ALARM_TARGET_ID:
            false_alarms += 1
            false_alarms_associated += track_id is not None
            continue
        detection_times.setdefault(target_id, []).append(times[meas_id])
        if track_id is None:
            continue
        associated += 1
        if credited.get(track_id) == target_id:
            correct += 1
            confirmed_times.setdefault(target_id, []).append(times[meas_id])
    if not detection_times:
        raise ValueError("the evaluation key attributes no measurement to any target")

    targets = tuple(
        TargetLatency(
            target_id=target_id,
            first_detection_s=min(detection_times[target_id]),
            first_confirmed_s=min(confirmed_times[target_id])
            if target_id in confirmed_times
            else None,
        )
        for target_id in sorted(detection_times)
    )
    return AssociationMetrics(
        targets=targets,
        detections=sum(len(v) for v in detection_times.values()),
        associated=associated,
        correctly_associated=correct,
        false_alarms=false_alarms,
        false_alarms_associated=false_alarms_associated,
    )
