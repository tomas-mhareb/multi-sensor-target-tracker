"""Reader for a run's ``tracker_config.json`` (docs/conventions.md section 6.6).

Read-only, like every other reader here: the C++ engine writes this file and Python
scores from it. The direction is ADR-006's.

**Why the scoring tooling needs it.** From V0.6 the tracker gates at ``p = 0.99``, and
a validation gate truncates the very distribution SYS-006 measures -- every NIS a
gated tracker records is a sample from below the gate's threshold, so the expected
mean is not 2.0 but the truncated mean, which depends on the gate. Judging a correct
filter against 2.0 under a tight gate reports a defect that is an artefact of gating.

The alternative was a ``--gate`` flag on the evaluation script, matched by hand to
whatever the tracker was given. That produces numbers either way and nothing says when
they were computed against the wrong expectation.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

#: Fields required of the file. A missing one is an error rather than a default: every
#: one of them changes what a metric means, and a default would produce a figure that
#: looks like a measurement of the run in front of you and is not.
REQUIRED_FIELDS = (
    "process_noise_intensity_mps3",
    "initial_velocity_sigma_mps",
    "gate_probability",
    "confirm_hits",
    "confirm_window_scans",
    "delete_misses",
    "max_tracks",
)


@dataclass(frozen=True)
class TrackerConfig:
    """What a run was tracked with."""

    process_noise_intensity_mps3: float
    initial_velocity_sigma_mps: float
    gate_probability: float
    confirm_hits: int
    confirm_window_scans: int
    delete_misses: int
    max_tracks: int

    @property
    def lifecycle_summary(self) -> str:
        """``M/N/K``, for a report header."""
        return f"{self.confirm_hits}/{self.confirm_window_scans}/{self.delete_misses}"


def read_tracker_config(run_dir: Path | str) -> TrackerConfig:
    """Read ``<run_dir>/tracker_config.json``.

    Raises:
        FileNotFoundError: If the file is absent. A run tracked by V0.5 has none, and
            scoring it with V0.6's expectations would be wrong in both directions --
            the gate differed and the status field is missing too. Re-run the tracker.
        ValueError: On malformed JSON or a missing field, with the file named.
    """
    path = Path(run_dir) / "tracker_config.json"
    if not path.exists():
        raise FileNotFoundError(
            f"{path} not found. It is written by the tracker from V0.6; re-run "
            f"`tracker --run {run_dir}` to produce it."
        )

    try:
        document = json.loads(path.read_text())
    except json.JSONDecodeError as exc:
        raise ValueError(f"{path}: invalid JSON: {exc}") from exc

    missing = set(REQUIRED_FIELDS) - document.keys()
    if missing:
        raise ValueError(f"{path}: missing field(s) {sorted(missing)}")

    return TrackerConfig(
        process_noise_intensity_mps3=float(document["process_noise_intensity_mps3"]),
        initial_velocity_sigma_mps=float(document["initial_velocity_sigma_mps"]),
        gate_probability=float(document["gate_probability"]),
        confirm_hits=int(document["confirm_hits"]),
        confirm_window_scans=int(document["confirm_window_scans"]),
        delete_misses=int(document["delete_misses"]),
        max_tracks=int(document["max_tracks"]),
    )
