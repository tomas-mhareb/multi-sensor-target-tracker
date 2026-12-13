"""Replay the association golden vectors through the reference (V0.5).

The Python half of ADR-008. This asserts the reference still produces the committed
file; tests/unit/test_association_golden_vectors.cpp asserts the C++ engine produces
the same, and together they close the loop.

Each case carries ``log_determinants``, one ``ln|S|`` per track, from which the cost is
rebuilt here rather than read from the file -- so the replay checks ADR-018's cost
function and not only the solver downstream of it. Cases predating V0.7 carry zeros,
which makes the cost identically the NIS.

What is compared is governed by ADR-015: total cost and pair count always, because
both are invariant across equally optimal assignments, and the pairing itself only for
the cases marked as having a unique optimum. Comparing pairings everywhere would fail
on correct code the moment two costs tied.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from mstt.tracking.association import associate, association_cost

GOLDEN = Path(__file__).resolve().parents[2] / "tests" / "data" / "golden" / "association.csv"
TOLERANCE = 1e-12


def load_cases():
    import csv

    with GOLDEN.open(newline="") as handle:
        return list(csv.DictReader(handle))


def matrix_of(row) -> np.ndarray:
    rows, columns = int(row["tracks"]), int(row["measurements"])
    if rows == 0 or columns == 0:
        return np.zeros((rows, columns))
    values = [float(v) for v in row["nis"].split(";")]
    return np.array(values).reshape(rows, columns)


def log_determinants_of(row) -> np.ndarray:
    rows = int(row["tracks"])
    if rows == 0 or not row["log_determinants"]:
        return np.zeros(rows)
    return np.array([float(v) for v in row["log_determinants"].split(";")])


def cost_of(row) -> np.ndarray | None:
    """The quantity minimised, rebuilt from the physical inputs."""
    nis = matrix_of(row)
    if nis.size == 0:
        return None
    return association_cost(nis, log_determinants_of(row))


def replay(row):
    return associate(matrix_of(row), float(row["gate_threshold"]), cost_of(row))


def pairs_of(row) -> tuple[tuple[int, int], ...]:
    if not row["pairs"]:
        return ()
    return tuple(
        (int(part.split(":")[0]), int(part.split(":")[1])) for part in row["pairs"].split(";")
    )


CASES = load_cases()
IDS = [row["case"] for row in CASES]


def test_the_golden_file_exists_and_is_not_empty():
    assert GOLDEN.is_file(), f"missing {GOLDEN}; run scripts/generate_association_golden_vectors.py"
    assert len(CASES) >= 12


def test_the_file_covers_both_the_unique_and_the_tied_case():
    """A suite of only-unique cases would never exercise the tie handling, and a
    suite of only-tied cases could not check a pairing at all."""
    unique = sum(1 for row in CASES if row["unique_optimum"] == "1")

    assert unique > 0
    assert unique < len(CASES)


def test_the_file_covers_both_rectangular_orientations():
    shapes = {(int(r["tracks"]), int(r["measurements"])) for r in CASES}

    assert any(t > m for t, m in shapes), "no case with more tracks than measurements"
    assert any(m > t for t, m in shapes), "no case with more measurements than tracks"


@pytest.mark.parametrize("row", CASES, ids=IDS)
def test_total_cost_matches_the_golden_file(row):
    result = replay(row)

    assert result.total_cost == pytest.approx(float(row["total_cost"]), abs=TOLERANCE)


@pytest.mark.parametrize("row", CASES, ids=IDS)
def test_pair_count_matches_the_golden_file(row):
    """Invariant for the reason recorded in ADR-015: within one matrix the sentinel is
    a single constant and every admissible cost is below it, so a total decomposes
    uniquely into admissible costs plus a fixed number of sentinels."""
    result = replay(row)

    assert len(result.pairs) == int(row["pair_count"])


@pytest.mark.parametrize(
    "row",
    [r for r in CASES if r["unique_optimum"] == "1"],
    ids=[r["case"] for r in CASES if r["unique_optimum"] == "1"],
)
def test_the_exact_pairing_matches_where_the_optimum_is_unique(row):
    """The cases that would catch a solver reaching the right cost by a wrong route."""
    result = replay(row)

    assert result.pairs == pairs_of(row)


@pytest.mark.parametrize("row", CASES, ids=IDS)
def test_every_index_appears_at_most_once(row):
    result = replay(row)

    tracks = [t for t, _ in result.pairs]
    measurements = [m for _, m in result.pairs]
    assert len(tracks) == len(set(tracks))
    assert len(measurements) == len(set(measurements))


@pytest.mark.parametrize("row", CASES, ids=IDS)
def test_no_pair_exceeds_its_gate(row):
    """The property gating exists for. A solver forced into a pair must not have that
    pair survive into the result."""
    nis = matrix_of(row)
    threshold = float(row["gate_threshold"])

    for track, measurement in replay(row).pairs:
        assert nis[track, measurement] <= threshold


# ------------------------------------------------- the priced cases (V0.7, ADR-018)


def test_the_file_covers_both_priced_and_unpriced_cases():
    """A suite of only-zero determinants would pass with the cost term deleted, and a
    suite of only-priced ones would not show that V0.5's recorded answers survived."""
    priced = [
        r for r in CASES if any(float(v) != 0.0 for v in r["log_determinants"].split(";") if v)
    ]

    assert priced, "no case exercises ln|S|"
    assert len(priced) < len(CASES), "no case keeps the pre-V0.7 cost"


def test_a_tracks_log_determinant_is_recorded_once_per_track():
    for row in CASES:
        assert len(log_determinants_of(row)) == int(row["tracks"]), f"case {row['case']}"


def test_the_isolating_pair_of_cases_disagrees_on_the_winner():
    """The whole point of ADR-018, read straight off the committed file.

    ``outbid_mature_nis_only`` and ``outbid_mature_priced`` hold the *same* NIS matrix
    and differ only in whether each track is charged for the area of its own
    uncertainty ellipse. If the file ever shows them agreeing, either the cost term has
    stopped working or the two cases have drifted apart, and both are defects.
    """
    by_name = {row["case"]: row for row in CASES}
    on_nis = by_name["outbid_mature_nis_only"]
    priced = by_name["outbid_mature_priced"]

    assert on_nis["nis"] == priced["nis"], "the cases no longer isolate the cost term"
    assert pairs_of(on_nis) == ((1, 0),), "the NIS alone should favour the fresh track"
    assert pairs_of(priced) == ((0, 0),), "ln|S| should return it to the mature track"


def test_a_pair_survives_even_when_its_cost_exceeds_the_gate():
    """``log_determinant_exceeds_the_gate`` is the case a reader assumes cannot happen.

    The track's ln|S| is 13.8 against a gate of 9.21, so every cost in the matrix is
    above the threshold while every NIS is far below it. Admissibility must be decided
    by the NIS, so the pair stands.
    """
    row = {r["case"]: r for r in CASES}["log_determinant_exceeds_the_gate"]
    cost = cost_of(row)
    threshold = float(row["gate_threshold"])

    assert cost.min() > threshold, "this case no longer tests what it was built for"
    assert matrix_of(row).max() < threshold
    assert len(replay(row).pairs) == 1
