"""Reader for the track stream defined in docs/conventions.md section 6.4.

Read-only. The engine writes this file; Python scores and plots it. That direction is
deliberate and is the whole point of ADR-006: the metrics tooling consumes the
product's real output rather than re-running a Python copy of the filter, so a figure
in test-results.md is a measurement of the C++ engine and not of the reference.
"""

from __future__ import annotations

import json
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from mstt.sim.motion import STATE_DIM, STATE_FIELDS

INIT_KIND = "init"
UPDATE_KIND = "update"
DELETE_KIND = "delete"

#: ``meas_id`` on a row that incorporates no measurement. Negative, because
#: measurement ids are assigned from 0 upward. Mirrors ``mstt::io::kNoMeasId``.
NO_MEAS_ID = -1

TENTATIVE_STATUS = "tentative"
CONFIRMED_STATUS = "confirmed"
DELETED_STATUS = "deleted"


@dataclass(frozen=True)
class TrackEstimate:
    """One line of tracker output.

    Attributes:
        kind: ``init``, ``update``, or ``delete`` (V0.6). A ``delete`` row marks the
            scan on which the tracker ended the track's life; it carries no
            measurement and no innovation, and exists so that a track the tracker
            decided to end can be told apart from one whose records merely stop
            because the run did.
        status: ``tentative``, ``confirmed`` or ``deleted`` (V0.6): where the track
            stood after this scan. Present on every row, so a scorer can restrict
            itself to confirmed tracks without re-deriving the lifecycle.
        t_s: Simulation time of the measurement this estimate incorporates.
        track_id: Assigned by the tracker. **Never assume it equals a target_id.**
        meas_id: The measurement incorporated, or ``NO_MEAS_ID`` on a ``delete`` row.
        sensor_id: Which sensor produced that measurement.
        state: ``(4,)`` estimate ``[x_m, y_m, vx_mps, vy_mps]``.
        covariance: ``(4, 4)`` state covariance P.
        nis: Normalized innovation squared. **Meaningless when kind is ``init``**,
            because an init row carries no innovation; including it in the SYS-006
            statistic would add a value that is not a chi-squared sample at all.
    """

    kind: str
    status: str
    t_s: float
    track_id: int
    meas_id: int
    sensor_id: str
    state: np.ndarray
    covariance: np.ndarray
    nis: float

    @property
    def is_update(self) -> bool:
        return self.kind == UPDATE_KIND

    @property
    def is_delete(self) -> bool:
        return self.kind == DELETE_KIND

    @property
    def is_confirmed(self) -> bool:
        """Whether the track was confirmed as of this row.

        The predicate every accuracy figure should be filtered by. A tentative row
        describes a candidate the tracker had not committed to, and on a cluttered
        scenario the great majority of tentative tracks are clutter -- including them
        would average the filter's performance together with the performance of
        tracking nothing at all.
        """
        return self.status == CONFIRMED_STATUS

    @property
    def position_m(self) -> np.ndarray:
        return self.state[:2]

    @property
    def velocity_mps(self) -> np.ndarray:
        return self.state[2:]


def read_tracks_jsonl(path: Path | str) -> Iterator[TrackEstimate]:
    """Stream track estimates back from JSON Lines.

    Raises:
        ValueError: On malformed JSON, a missing field, or a misshaped covariance,
            with the file and line named. A scoring script that silently skipped
            records it could not read would report metrics over an unknown subset of
            the run.
    """
    path = Path(path)
    with path.open() as handle:
        for line_number, line in enumerate(handle, start=1):
            line = line.strip()
            if not line:
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError as exc:
                raise ValueError(f"{path}:{line_number}: invalid JSON: {exc}") from exc

            missing = {
                "kind",
                "status",
                "t_s",
                "track_id",
                "meas_id",
                "sensor_id",
                "state",
                "covariance",
                "nis",
            } - record.keys()
            if missing:
                raise ValueError(f"{path}:{line_number}: missing field(s) {sorted(missing)}")

            state_fields = set(STATE_FIELDS) - record["state"].keys()
            if state_fields:
                raise ValueError(f"{path}:{line_number}: state is missing {sorted(state_fields)}")

            covariance = np.array(record["covariance"], dtype=np.float64)
            if covariance.shape != (STATE_DIM, STATE_DIM):
                raise ValueError(
                    f"{path}:{line_number}: covariance must be "
                    f"({STATE_DIM}, {STATE_DIM}), got {covariance.shape}"
                )

            yield TrackEstimate(
                kind=record["kind"],
                status=record["status"],
                t_s=float(record["t_s"]),
                track_id=int(record["track_id"]),
                meas_id=int(record["meas_id"]),
                sensor_id=record["sensor_id"],
                # Built from the named fields in the state order fixed by
                # docs/conventions.md, not from dict iteration order. A JSON object's
                # key order is not a contract, and reading it as one is how a
                # position/velocity swap gets in.
                state=np.array(
                    [float(record["state"][name]) for name in STATE_FIELDS],
                    dtype=np.float64,
                ),
                covariance=covariance,
                nis=float(record["nis"]),
            )
