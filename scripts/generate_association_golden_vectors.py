#!/usr/bin/env python3
"""Freeze the reference association's output as cross-language golden vectors (V0.5).

Writes tests/data/golden/association.csv, which both the Python and the C++ suites
replay. See ADR-008 for why the contract is verified from both sides.

**What is compared, and what deliberately is not.** ADR-015 records that the optimal
assignment is not unique while the optimal cost is: when costs tie, two correct
implementations return different pairings from the same matrix. Comparing pairings
across languages would therefore fail on correct code, so every case records the total
cost and the pair count, both of which are invariant.

The pair count is invariant for a reason worth writing down. Within one matrix the
sentinel is a single constant S, and every admissible cost is below S by construction,
so a total decomposes uniquely as (sum of admissible costs) + k*S. Two optimal
solutions with equal totals cannot differ in k.

Cases built to have a **unique** optimum additionally record the pairing itself, and
those are the cases that would catch a solver which found the right cost by the wrong
route. They are marked so the reader does not have to work out which is which.

Usage:
    python scripts/generate_association_golden_vectors.py
"""

from __future__ import annotations

import csv
import itertools
from pathlib import Path

import numpy as np

from mstt.tracking.association import associate, gate_threshold, solve_assignment

REPO_ROOT = Path(__file__).resolve().parents[1]
OUTPUT = REPO_ROOT / "tests" / "data" / "golden" / "association.csv"
PRECISION = 17
SEED = 20260915


def has_unique_optimum(cost: np.ndarray) -> bool:
    """True when exactly one assignment achieves the minimum. Brute force, so small
    matrices only -- which is all this is used on."""
    rows, columns = cost.shape
    if rows == 0 or columns == 0:
        return False
    if rows <= columns:
        totals = [
            sum(cost[i, order[i]] for i in range(rows))
            for order in itertools.permutations(range(columns), rows)
        ]
    else:
        totals = [
            sum(cost[order[j], j] for j in range(columns))
            for order in itertools.permutations(range(rows), columns)
        ]
    best = min(totals)
    return sum(1 for t in totals if t == best) == 1


def cases() -> list[tuple[str, np.ndarray, float]]:
    """(name, nis matrix, gate threshold)."""
    gate = gate_threshold()
    rng = np.random.default_rng(SEED)
    built: list[tuple[str, np.ndarray, float]] = [
        # The case greedy gets wrong. ADR-015's worked example.
        ("greedy_fails", np.array([[1.0, 2.0], [2.0, 9.0]]), gate),
        # Scenario D's crossing, reduced to the one scan that matters.
        ("crossing", np.array([[0.2, 2.0], [0.3, 9.0]]), gate),
        # Each track has its own obvious measurement.
        ("diagonal", np.array([[0.1, 8.0], [8.0, 0.2]]), gate),
        # Everything outside the gate: the solver assigns, the gate discards.
        ("all_gated_out", np.array([[500.0, 600.0], [700.0, 800.0]]), gate),
        # One track admissible, one not.
        ("partially_gated", np.array([[1.0, 2.0], [400.0, 500.0]]), gate),
        # More measurements than tracks -- the ordinary case with clutter present.
        ("wide", np.array([[0.4, 3.0, 1000.0]]), gate),
        # More tracks than measurements -- a missed detection.
        ("tall", np.array([[0.4], [0.9], [1.2]]), gate),
        # Exact ties. Cost is well defined, the pairing is not.
        ("ties", np.ones((3, 3)), gate),
        # A tight gate changes the answer on the same data as "diagonal".
        ("tight_gate", np.array([[0.1, 8.0], [8.0, 0.2]]), 1.0),
        ("single", np.array([[3.5]]), gate),
        # Exactly on the gate. Added after mutation testing: changing the gate's
        # comparison from <= to < passed every case here, because no case sat on the
        # boundary. A boundary rule that nothing tests is a rule in name only.
        ("gate_boundary", np.array([[gate, gate + 1e-9]]), gate),
        # The sentinel's size matters, and this case is why. Added after mutation
        # testing: replacing the size-derived sentinel with a fixed threshold + 1
        # passed every other case here.
        #
        # A hand-built attempt at this case did not reproduce the fault, and the
        # argument offered for why a small sentinel would be safe -- "swapping a
        # sentinel for an admissible pair always reduces the total" -- was wrong. It
        # compares one position at a time, where two assignments differ in several at
        # once. This matrix was found by brute force instead, and is a real
        # disagreement rather than a constructed one.
        #
        # With a sentinel of 10.21 the solver abandons track 2 altogether, taking two
        # cheap pairs for a total of 8.00, even though track 2 has a perfectly
        # admissible measurement at 8.13. With the size-derived sentinel all three
        # tracks are paired. Dropping a track that had an admissible measurement is
        # exactly the failure the sentinel exists to prevent.
        (
            "sentinel_pressure",
            np.array(
                [
                    [3.6925927, 7.4746779, 4.3964497],
                    [3.6062450, 7.1797186, 197.31398],
                    [273.61390, 725.17029, 8.1328227],
                ]
            ),
            gate,
        ),
        ("empty_tracks", np.zeros((0, 2)), gate),
        ("empty_measurements", np.zeros((2, 0)), gate),
    ]
    # Random cases with continuous costs: ties have probability zero, so these
    # exercise the unique-optimum path at sizes a reader cannot check by hand.
    for index in range(6):
        rows = int(rng.integers(2, 6))
        columns = int(rng.integers(2, 6))
        built.append((f"random_{index}", rng.uniform(0.0, 12.0, size=(rows, columns)), gate))
    return built


def main() -> None:
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    rows_written = 0

    with OUTPUT.open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(
            [
                "case",
                "tracks",
                "measurements",
                "gate_threshold",
                "nis",
                "total_cost",
                "pair_count",
                "unique_optimum",
                "pairs",
            ]
        )
        for name, nis, gate in cases():
            result = associate(nis, gate)
            unique = has_unique_optimum(nis) if nis.size else False
            writer.writerow(
                [
                    name,
                    nis.shape[0],
                    nis.shape[1],
                    f"{gate:.{PRECISION}g}",
                    # Row-major, semicolon separated: one cell keeps the schema flat
                    # and the file readable, and the shape columns say how to fold it.
                    ";".join(f"{v:.{PRECISION}g}" for v in nis.reshape(-1)),
                    f"{result.total_cost:.{PRECISION}g}",
                    len(result.pairs),
                    int(unique),
                    # Only meaningful when unique_optimum is 1; recorded always so the
                    # column is never empty, and ignored by the replay otherwise.
                    ";".join(f"{t}:{m}" for t, m in result.pairs),
                ]
            )
            rows_written += 1

    print(f"wrote {OUTPUT.relative_to(REPO_ROOT)}")
    print(f"  cases          : {rows_written}")
    unique_count = sum(1 for name, nis, _ in cases() if nis.size and has_unique_optimum(nis))
    print(f"  unique optimum : {unique_count} (pairings compared for these)")
    print(f"  gate threshold : {gate_threshold():.6f}")

    # A generator that cannot reproduce its own output is not a reference.
    check = solve_assignment(np.array([[1.0, 2.0], [2.0, 9.0]]))
    assert check[1] == 4.0, "self-check failed"


if __name__ == "__main__":
    main()
