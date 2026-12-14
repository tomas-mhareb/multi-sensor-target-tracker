"""Track continuity and false-track count from measurement provenance (V0.8, SYS-012).

Both metrics need the same thing first: at every moment, *which track was following
which target*. This module answers it from **measurement provenance** rather than from
distance, and the choice is the substance of ADR-019.

Every ``init`` and ``update`` row in ``tracks.jsonl`` names the measurement it
consumed, and the simulator's evaluation key, ``measurement_truth.csv``, says which
target produced each measurement or that none did. Joined, they say exactly which
target each track was being fed, with no threshold to tune. A distance rule -- pair a
track with whichever target is within some radius -- has to choose that radius, and in
``D_crossing``, where the targets pass at zero separation, no radius can tell them
apart at the crossing: it would record identity switches the tracker never made.

The cost of exactness is scope. The key exists only for simulated runs, so these
metrics are simulation-only, as SYS-014's are. And they judge *association*, not
*estimation*: a track fed the right measurements is following the right target, but
how well it estimates that target is the position and velocity RMSE's business.

**Definitions.** For each target, take its detections -- the measurements the key
attributes to it -- and ask which *confirmed* track consumed each one. A track's status
is read from the row that consumed the measurement, so the detections a track takes
while still tentative count as uncovered: that is real initiation lag, and hiding it
would flatter the tracker.

- **Coverage**: detections consumed by a confirmed track, over all detections. Counted
  in detections rather than time, so a scan the sensor missed is not charged to the
  tracker.
- **Identity switches**: in time order over the covered detections, how often the
  consuming track changes. One handover is one switch; a swap and a swap back is two.
- **Continuity**: detections consumed by the target's single most frequent confirmed
  track, over all detections. 1.0 means one identity held the target throughout.

For each track that was ever confirmed, take everything it consumed over its whole
life. It is a **false track** when clutter supplied at least half of it -- ties count
as false, so a track is never credited with a target it did not mostly follow.
Otherwise it is **credited** with the target that supplied most of its real
detections. A credited track that is not its target's most frequent track is
**redundant**: a duplicate, or a fragment left by a handover. Those are kept apart from
false tracks because they fail differently -- one reports something that is not there,
the other reports something twice.

"False" is defined by clutter rather than by the absence of a majority target, and the
difference is deliberate. A track that followed one target for half its life and
another for the rest has no majority target, but it was never following nothing: it
swapped identities, and the identity-switch count already records that. Calling it
false would count the same failure twice under two names.
"""

from __future__ import annotations

from collections import Counter
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from itertools import pairwise

from mstt.io.measurement_jsonl import FALSE_ALARM_TARGET_ID
from mstt.io.track_jsonl import (
    CONFIRMED_STATUS,
    INIT_KIND,
    NO_MEAS_ID,
    UPDATE_KIND,
    TrackEstimate,
)

NO_TRACK = -1
"""A target's longest track when no confirmed track ever consumed its detections."""


@dataclass(frozen=True)
class TargetContinuity:
    """How one target was followed over the run.

    Attributes:
        target_id: From the evaluation key.
        detections: Measurements the key attributes to this target.
        covered: Of those, how many a confirmed track consumed.
        identity_switches: Changes of consuming track, in time order over the covered
            detections.
        longest_track_id: The confirmed track that consumed most of this target's
            detections, or :data:`NO_TRACK`.
        longest_count: How many it consumed.
    """

    target_id: int
    detections: int
    covered: int
    identity_switches: int
    longest_track_id: int
    longest_count: int

    @property
    def coverage(self) -> float:
        return self.covered / self.detections

    @property
    def continuity(self) -> float:
        return self.longest_count / self.detections


@dataclass(frozen=True)
class TrackProvenance:
    """What one ever-confirmed track was fed over its whole life.

    Attributes:
        track_id: Assigned by the tracker.
        consumed: Measurements it consumed, its initiating one included.
        label: The target credited, or :data:`FALSE_ALARM_TARGET_ID` for a false track.
        from_majority: How many of ``consumed`` came from its label: the credited
            target, or clutter for a false track.
        redundant: Credited with a target that another track followed for longer.
    """

    track_id: int
    consumed: int
    label: int
    from_majority: int
    redundant: bool

    @property
    def purity(self) -> float:
        return self.from_majority / self.consumed

    @property
    def is_false(self) -> bool:
        return self.label == FALSE_ALARM_TARGET_ID


@dataclass(frozen=True)
class ContinuityMetrics:
    """SYS-012's continuity and false-track figures for one run."""

    targets: tuple[TargetContinuity, ...]
    tracks: tuple[TrackProvenance, ...]

    @property
    def identity_switches(self) -> int:
        return sum(target.identity_switches for target in self.targets)

    @property
    def false_tracks(self) -> int:
        return sum(1 for track in self.tracks if track.is_false)

    @property
    def redundant_tracks(self) -> int:
        return sum(1 for track in self.tracks if track.redundant)

    @property
    def min_continuity(self) -> float:
        return min(target.continuity for target in self.targets)

    @property
    def mean_continuity(self) -> float:
        return sum(target.continuity for target in self.targets) / len(self.targets)

    @property
    def min_coverage(self) -> float:
        return min(target.coverage for target in self.targets)

    def as_dict(self) -> dict:
        return {
            "identity_switches": self.identity_switches,
            "false_tracks": self.false_tracks,
            "redundant_tracks": self.redundant_tracks,
            "min_continuity": self.min_continuity,
            "mean_continuity": self.mean_continuity,
            "min_coverage": self.min_coverage,
            "targets": [
                {
                    "target_id": t.target_id,
                    "detections": t.detections,
                    "covered": t.covered,
                    "coverage": t.coverage,
                    "identity_switches": t.identity_switches,
                    "continuity": t.continuity,
                    "longest_track_id": t.longest_track_id,
                }
                for t in self.targets
            ],
            "tracks": [
                {
                    "track_id": t.track_id,
                    "consumed": t.consumed,
                    "label": t.label,
                    "purity": t.purity,
                    "false": t.is_false,
                    "redundant": t.redundant,
                }
                for t in self.tracks
            ],
        }


def consumed_by(
    estimates: Sequence[TrackEstimate], key: Mapping[int, int]
) -> dict[int, TrackEstimate]:
    """The provenance join: each consumed ``meas_id`` -> the row that consumed it.

    The row, not only the track, because the track's status *at that moment* is what
    says whether a confirmed track or a tentative one took the measurement.

    Raises:
        ValueError: If a consumed ``meas_id`` is absent from the key, or one is consumed
            twice: either the two files are not from the same run, or the tracker broke
            its one-to-one rule.
    """
    consumption: dict[int, TrackEstimate] = {}
    for estimate in estimates:
        if estimate.kind not in (INIT_KIND, UPDATE_KIND) or estimate.meas_id == NO_MEAS_ID:
            continue
        if estimate.meas_id not in key:
            raise ValueError(
                f"track {estimate.track_id} consumed meas_id {estimate.meas_id}, which is "
                "not in the evaluation key: the tracks and the key are from different runs"
            )
        if estimate.meas_id in consumption:
            raise ValueError(
                f"meas_id {estimate.meas_id} consumed by tracks "
                f"{consumption[estimate.meas_id].track_id} and {estimate.track_id}; "
                "association is one-to-one, so this is a tracker defect"
            )
        consumption[estimate.meas_id] = estimate
    return consumption


def continuity_metrics(
    estimates: Sequence[TrackEstimate], key: Mapping[int, int]
) -> ContinuityMetrics:
    """Track continuity and false-track count, from provenance.

    Args:
        estimates: Every row of ``tracks.jsonl``, all statuses -- a track's tentative
            life is part of its provenance.
        key: ``meas_id -> target_id`` from ``measurement_truth.csv``.

    Raises:
        ValueError: If the run and the key disagree -- a consumed ``meas_id`` absent
            from the key, or one measurement consumed twice -- since either means the
            two files are not from the same run, or the tracker broke its one-to-one
            rule; or if the key holds no target at all, which leaves continuity
            undefined rather than perfect.
    """
    consumption = consumed_by(estimates, key)

    detections_of: dict[int, list[int]] = {}
    for meas_id, target_id in key.items():
        if target_id != FALSE_ALARM_TARGET_ID:
            detections_of.setdefault(target_id, []).append(meas_id)
    if not detections_of:
        raise ValueError("the evaluation key attributes no measurement to any target")

    targets = []
    for target_id in sorted(detections_of):
        covered_rows = sorted(
            (
                consumption[meas_id]
                for meas_id in detections_of[target_id]
                if meas_id in consumption and consumption[meas_id].status == CONFIRMED_STATUS
            ),
            # Time first; meas_id only to make equal times deterministic.
            key=lambda row: (row.t_s, row.meas_id),
        )
        sequence = [row.track_id for row in covered_rows]
        switches = sum(1 for before, after in pairwise(sequence) if before != after)
        if sequence:
            # Most frequent; ties to the lowest track_id, so the answer never depends
            # on dictionary order.
            counts = Counter(sequence)
            longest_track_id = min(counts, key=lambda track_id: (-counts[track_id], track_id))
            longest_count = counts[longest_track_id]
        else:
            longest_track_id, longest_count = NO_TRACK, 0
        targets.append(
            TargetContinuity(
                target_id=target_id,
                detections=len(detections_of[target_id]),
                covered=len(sequence),
                identity_switches=switches,
                longest_track_id=longest_track_id,
                longest_count=longest_count,
            )
        )

    longest_by_target = {t.target_id: t.longest_track_id for t in targets}
    ever_confirmed = sorted(
        {estimate.track_id for estimate in estimates if estimate.status == CONFIRMED_STATUS}
    )
    sources: dict[int, Counter] = {track_id: Counter() for track_id in ever_confirmed}
    for meas_id, row in consumption.items():
        if row.track_id in sources:
            sources[row.track_id][key[meas_id]] += 1

    tracks = []
    for track_id in ever_confirmed:
        counts = sources[track_id]
        consumed = sum(counts.values())
        clutter = counts[FALSE_ALARM_TARGET_ID]
        if 2 * clutter >= consumed:
            label, from_label, redundant = FALSE_ALARM_TARGET_ID, clutter, False
        else:
            real = {source: n for source, n in counts.items() if source != FALSE_ALARM_TARGET_ID}
            # Most frequent target; ties to the lowest target_id, so the label never
            # depends on dictionary order.
            label = min(real, key=lambda source: (-real[source], source))
            from_label = real[label]
            redundant = longest_by_target.get(label) != track_id
        tracks.append(
            TrackProvenance(
                track_id=track_id,
                consumed=consumed,
                label=label,
                from_majority=from_label,
                redundant=redundant,
            )
        )

    return ContinuityMetrics(targets=tuple(targets), tracks=tuple(tracks))
