"""Replay the association golden vectors through the reference (V0.5).

The Python half of ADR-008. This asserts the reference still produces the committed
file; tests/unit/test_association_golden_vectors.cpp asserts the C++ engine produces
the same, and together they close the loop.

What is compared is governed by ADR-015: total cost and pair count always, because
both are invariant across equally optimal assignments, and the pairing itself only for
the cases marked as having a unique optimum. Comparing pairings everywhere would fail
on correct code the moment two costs tied.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from mstt.tracking.association import associate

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
    result = associate(matrix_of(row), float(row["gate_threshold"]))

    assert result.total_cost == pytest.approx(float(row["total_cost"]), abs=TOLERANCE)


@pytest.mark.parametrize("row", CASES, ids=IDS)
def test_pair_count_matches_the_golden_file(row):
    """Invariant for the reason recorded in ADR-015: within one matrix the sentinel is
    a single constant and every admissible cost is below it, so a total decomposes
    uniquely into admissible costs plus a fixed number of sentinels."""
    result = associate(matrix_of(row), float(row["gate_threshold"]))

    assert len(result.pairs) == int(row["pair_count"])


@pytest.mark.parametrize(
    "row",
    [r for r in CASES if r["unique_optimum"] == "1"],
    ids=[r["case"] for r in CASES if r["unique_optimum"] == "1"],
)
def test_the_exact_pairing_matches_where_the_optimum_is_unique(row):
    """The cases that would catch a solver reaching the right cost by a wrong route."""
    result = associate(matrix_of(row), float(row["gate_threshold"]))

    assert result.pairs == pairs_of(row)


@pytest.mark.parametrize("row", CASES, ids=IDS)
def test_every_index_appears_at_most_once(row):
    result = associate(matrix_of(row), float(row["gate_threshold"]))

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

    for track, measurement in associate(nis, threshold).pairs:
        assert nis[track, measurement] <= threshold
