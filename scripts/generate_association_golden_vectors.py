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

**The log_determinants column (V0.7).** ADR-018 separates the gating statistic from
the quantity minimised: gating stays on the NIS, while the cost is ``nis + ln|S|``. The
file records ``ln|S|`` rather than a cost matrix, because that is the physical input --
the determinant of an innovation covariance -- so a replay exercises ``association_cost``
and ``associate`` together rather than only the solver. Cases predating V0.7 carry
all-zero determinants, which makes the cost identically the NIS and leaves every value
they already recorded unchanged.

The column holds **either** ``tracks`` values, one per track and broadcast along the
row, **or** ``tracks * measurements`` values in row-major order, one per pair. A reader
tells them apart by counting, and the two readings coincide wherever they are ambiguous.
Both exist because which one is correct depends on the sensor: a fixed ``R`` makes
``S = H P H' + R`` a property of the track alone, while ADR-004's converted radar
measurement has ``|R_xy| = r^2 sigma_r^2 sigma_theta^2`` and therefore varies along the
row. On ``F_false_alarms``, where clutter is uniform in range, the measured spread in
``ln|R|`` is 19.447 against a gate of 18.421 -- so per-pair is not a refinement here, it
is the only correct reading.

Usage:
    python scripts/generate_association_golden_vectors.py
"""

from __future__ import annotations

import csv
import itertools
from pathlib import Path

import numpy as np

from mstt.tracking.association import (
    associate,
    association_cost,
    gate_threshold,
    solve_assignment,
)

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


# sigma_r = 2 m and sigma_theta = 1 degree, the radar shipped in every scenario.
# |R_xy| = r^2 sigma_r^2 sigma_theta^2, so ln|R| = 2 ln r + ln(sigma_r^2 sigma_theta^2).
RADAR_LOG_FACTOR = float(np.log(2.0**2 * np.radians(1.0) ** 2))


def radar_log_determinant(range_m: float) -> float:
    """``ln|R_xy|`` for a converted radar measurement at this range."""
    return 2.0 * float(np.log(range_m)) + RADAR_LOG_FACTOR


def cases() -> list[tuple[str, np.ndarray, float, np.ndarray]]:
    """(name, nis matrix, gate threshold, ln|S| per track or per pair)."""
    gate = gate_threshold()
    rng = np.random.default_rng(SEED)
    # Pre-V0.7 cases, all with ln|S| = 0 so that cost == nis and every recorded value
    # is the one V0.5 froze. Appended to below.
    built: list[tuple[str, np.ndarray, float, np.ndarray]] = [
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

    # Everything above predates V0.7 and gets a zero determinant per track.
    zeroed = [(name, nis, gate_, np.zeros(nis.shape[0])) for name, nis, gate_ in built]

    # ---------------------------------------------------- V0.7, ADR-018
    #
    # ADR-017's two tracks, reduced to the one scan that decides the outcome. A mature
    # track knows its target's position to about 2 m per axis; a track initiated one
    # scan ago still carries the full 20 m/s velocity prior. The measurement is 6 m
    # from the mature track's prediction -- inside its gate, but not by much -- and
    # 15 m from the fresh track's, which is simply wrong.
    mature_log_det = float(np.log(4.0 * 4.0))
    fresh_log_det = float(np.log(400.0 * 400.0))
    outbid_nis = np.array([[9.0], [0.5625]])

    with_costs: list[tuple[str, np.ndarray, float, np.ndarray]] = [
        # The pair of cases that isolates the ln|S| term: identical NIS, and the only
        # difference is whether a track is charged for its own uncertainty. Under the
        # NIS alone the newcomer takes the measurement; priced, the incumbent keeps it.
        # If these two ever agree, the cost term has stopped doing anything.
        ("outbid_mature_nis_only", outbid_nis, gate, np.zeros(2)),
        ("outbid_mature_priced", outbid_nis, gate, np.array([mature_log_det, fresh_log_det])),
        # Three tracks of different maturity competing for three measurements, which is
        # the shape the solver actually meets mid-run.
        (
            "mixed_maturity",
            np.array([[0.8, 7.5, 9.0], [6.0, 0.9, 8.0], [0.6, 0.7, 0.5]]),
            gate,
            np.array([mature_log_det, float(np.log(50.0 * 50.0)), fresh_log_det]),
        ),
        # |S| < 1 makes ln|S| negative, so the cost matrix is not sign-constrained.
        # V0.5's sentinel formula assumed admissible costs were bounded by the gate,
        # which is exactly what this case violates.
        (
            "negative_log_determinant",
            np.array([[1.0, 50.0], [3.0, 0.5]]),
            gate,
            np.array([float(np.log(0.01)), float(np.log(0.04))]),
        ),
        # The cheapest entry in the whole cost matrix is gated out. A cheap cost must
        # not rescue a pair the chi-squared test rejected: gating is on the NIS alone.
        (
            "cost_cannot_rescue_a_gated_pair",
            np.array([[500.0, 4.0], [4.0, 500.0]]),
            gate,
            np.array([float(np.log(1e-6)), 0.0]),
        ),
        # A track so uncertain that ln|S| alone exceeds the gate. The cost is then
        # larger than any NIS in the matrix while the pair stays perfectly admissible,
        # which is the case a reader is most likely to assume cannot happen.
        (
            "log_determinant_exceeds_the_gate",
            np.array([[0.1, 0.2]]),
            gate,
            np.array([float(np.log(1e6))]),
        ),
    ]
    # ------------------------------------------- per-pair determinants
    #
    # Three measurements at 10 m, 300 m and 900 m, which is the range spread
    # F_false_alarms actually produces: clutter is uniform across the radar's reach.
    # ln|R| alone then spans 9.0 units, so a per-track reading of this case would be
    # wrong by more than the gate.
    near = radar_log_determinant(10.0)
    middle = radar_log_determinant(300.0)
    far = radar_log_determinant(900.0)
    with_costs.extend(
        [
            (
                "per_pair_range_spread",
                np.array([[1.0, 1.2, 1.1], [2.0, 0.9, 1.3]]),
                gate,
                np.array([[near, middle, far], [near + 1.0, middle + 1.0, far + 1.0]]),
            ),
            # Identical NIS on both measurements, so only the measurement's own
            # precision can decide. The near one is 9.0 units cheaper and must win.
            (
                "per_pair_prefers_the_precise_measurement",
                np.array([[2.0, 2.0]]),
                gate,
                np.array([[near, far]]),
            ),
            # A mature track and a fresh one, each seeing a near and a far measurement:
            # the per-track and per-pair terms pull in different directions, which is
            # the situation the engine is actually in on every scan of F.
            (
                "per_pair_and_per_track_together",
                np.array([[6.0, 0.4], [0.5, 5.0]]),
                gate,
                np.array(
                    [
                        [np.log(4.0 * 4.0) + near, np.log(4.0 * 4.0) + far],
                        [np.log(400.0 * 400.0) + near, np.log(400.0 * 400.0) + far],
                    ]
                ),
            ),
        ]
    )
    for index in range(3):
        rows = int(rng.integers(2, 5))
        columns = int(rng.integers(2, 5))
        with_costs.append(
            (
                f"random_per_pair_{index}",
                rng.uniform(0.0, 12.0, size=(rows, columns)),
                gate,
                np.array(
                    [
                        [radar_log_determinant(r) for r in rng.uniform(20.0, 950.0, size=columns)]
                        for _ in range(rows)
                    ]
                ),
            )
        )

    # Random determinants over the range a real track spans, from a tight mature
    # covariance to a fresh one, at sizes a reader cannot check by hand.
    for index in range(6):
        rows = int(rng.integers(2, 6))
        columns = int(rng.integers(2, 6))
        with_costs.append(
            (
                f"random_priced_{index}",
                rng.uniform(0.0, 12.0, size=(rows, columns)),
                gate,
                rng.uniform(np.log(0.5), np.log(2.0e5), size=rows),
            )
        )
    return zeroed + with_costs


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
                "log_determinants",
                "total_cost",
                "pair_count",
                "unique_optimum",
                "pairs",
            ]
        )
        for name, nis, gate, log_determinants in cases():
            cost = association_cost(nis, log_determinants) if nis.size else nis
            result = associate(nis, gate, cost)
            # Uniqueness is a property of the quantity minimised, not of the gating
            # statistic. Identical to the V0.5 call while ln|S| is zero.
            unique = has_unique_optimum(cost) if nis.size else False
            writer.writerow(
                [
                    name,
                    nis.shape[0],
                    nis.shape[1],
                    f"{gate:.{PRECISION}g}",
                    # Row-major, semicolon separated: one cell keeps the schema flat
                    # and the file readable, and the shape columns say how to fold it.
                    ";".join(f"{v:.{PRECISION}g}" for v in nis.reshape(-1)),
                    # Either one per track in track order, or one per pair in
                    # row-major order. A reader folds by counting; see the module
                    # docstring for why both forms exist.
                    ";".join(
                        f"{v:.{PRECISION}g}" for v in np.asarray(log_determinants).reshape(-1)
                    ),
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
    unique_count = sum(
        1
        for _, nis, _, log_determinants in cases()
        if nis.size and has_unique_optimum(association_cost(nis, log_determinants))
    )
    priced = sum(1 for _, _, _, ld in cases() if np.any(ld != 0.0))
    per_pair = sum(1 for _, _, _, ld in cases() if np.asarray(ld).ndim == 2)
    print(f"  unique optimum : {unique_count} (pairings compared for these)")
    print(f"  priced by ln|S|: {priced}, of which per-pair: {per_pair}")
    print(f"  gate threshold : {gate_threshold():.6f}")

    # A generator that cannot reproduce its own output is not a reference.
    check = solve_assignment(np.array([[1.0, 2.0], [2.0, 9.0]]))
    assert check[1] == 4.0, "self-check failed"

    # The ln|S| term must actually change the answer, or the pair of cases that exists
    # to isolate it proves nothing. Asserted here so that a cost term which silently
    # stopped working could not produce a file that still looks reasonable.
    by_name = {name: (nis, gate, ld) for name, nis, gate, ld in cases()}
    nis, gate, _ = by_name["outbid_mature_nis_only"]
    on_nis = associate(nis, gate, association_cost(nis, np.zeros(2)))
    nis, gate, ld = by_name["outbid_mature_priced"]
    priced_result = associate(nis, gate, association_cost(nis, ld))
    assert on_nis.pairs == ((1, 0),), f"NIS alone should favour the fresh track: {on_nis.pairs}"
    assert priced_result.pairs == ((0, 0),), (
        f"ln|S| should return the measurement to the mature track: {priced_result.pairs}"
    )


if __name__ == "__main__":
    main()
