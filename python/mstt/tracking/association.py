"""Gating and global nearest-neighbour data association (V0.5).

Until now the tracker assumed every measurement belonged to its one track. With more
than one target that assumption is not merely approximate, it is the whole problem:
the filter mathematics of V0.3 is unchanged, and **all** of the difficulty at V0.5 is
deciding which measurement updates which track.

Two stages, in this order.

**Gating** asks, for one track and one measurement, *could this measurement have come
from this track?* The test is the Mahalanobis distance of the innovation, which is
exactly the NIS statistic of V0.3 -- same quantity, different question. As a
diagnostic, NIS asks whether the filter is honest. As a gate it asks whether a
measurement is admissible. A measurement whose NIS exceeds the threshold is rejected
outright, which bounds the assignment problem and stops an absurd pairing from being
chosen merely because nothing better was available.

**Assignment** asks, across all surviving track-measurement pairs, *which set of
pairings is best overall?* See ADR-015 for why this is solved globally rather than
greedily; in short, a target produces at most one detection per scan, that one-to-one
constraint is physical rather than convenient, and the case where greedy and global
disagree -- two targets crossing -- is the central case rather than a corner one.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from mstt.tracking.kalman import NIS_DOF_POSITION, chi_squared_quantile

GATE_DOF = NIS_DOF_POSITION
"""Degrees of freedom of the gating statistic: one per measured dimension."""

DEFAULT_GATE_PROBABILITY = 0.99
"""Probability that a correct measurement falls inside its own track's gate.

Not a free parameter, and the trade is sharper than it looks. Lowering it tightens the
gate, which rejects more clutter but also discards real detections whose noise
happened to be large -- and a track that stops being fed diverges, after which its
gate is in the wrong place and it never recovers. 0.99 means one correct detection in
a hundred is refused, which a track survives; 0.90 means one in ten, which it may not.
"""

UNASSIGNED = -1
"""Sentinel for a track or measurement that received no partner."""


def gate_threshold(probability: float = DEFAULT_GATE_PROBABILITY, dof: int = GATE_DOF) -> float:
    """The squared Mahalanobis distance a measurement must fall under to be admissible.

    One-sided, deliberately. A measurement that agrees with the prediction far better
    than expected is not suspicious, so only the upper tail gates.

    For two degrees of freedom: 0.95 gives 5.9915, 0.99 gives 9.2103.
    """
    return chi_squared_quantile(probability, dof)


@dataclass(frozen=True)
class Assignment:
    """The outcome of associating a set of measurements with a set of tracks.

    Attributes:
        pairs: ``(track_index, measurement_index)``, sorted by track index. Every
            index appears at most once on each side.
        unassigned_tracks: Tracks that got nothing this scan -- a missed detection, or
            every candidate gated out.
        unassigned_measurements: Measurements belonging to no track: clutter, or a new
            target. V0.5 cannot tell those apart; track initiation is V0.6.
        total_cost: Sum of the chosen pairs' costs. The quantity the solver minimises,
            and the one number that is well defined even when the assignment is not.
    """

    pairs: tuple[tuple[int, int], ...]
    unassigned_tracks: tuple[int, ...]
    unassigned_measurements: tuple[int, ...]
    total_cost: float

    @property
    def track_to_measurement(self) -> dict[int, int]:
        return dict(self.pairs)

    def measurement_for(self, track_index: int) -> int:
        """Measurement assigned to a track, or :data:`UNASSIGNED`."""
        return self.track_to_measurement.get(track_index, UNASSIGNED)


def gated_cost_matrix(
    nis_values: np.ndarray, threshold: float | None = None
) -> tuple[np.ndarray, np.ndarray]:
    """Turn a table of NIS values into a cost matrix plus an admissibility mask.

    Args:
        nis_values: ``(tracks, measurements)`` squared Mahalanobis distances.
        threshold: Gate. Defaults to :func:`gate_threshold`.

    Returns:
        ``(cost, admissible)``. ``cost`` is ``nis_values`` with inadmissible entries
        replaced by a large finite number rather than infinity -- the solver adds and
        subtracts matrix entries, and infinities propagate into NaN the moment two of
        them meet. ``admissible`` is the boolean mask, kept separately so that a pair
        chosen only because the solver had to choose something can be discarded
        afterwards.

    Note:
        The sentinel is scaled by the matrix's size rather than fixed, and the margin
        is load-bearing. It is tempting to argue that any value above the gate
        suffices, since swapping a sentinel for an admissible pair reduces the total.
        **That argument is wrong**: it compares one position at a time, where two
        assignments differ in several at once.

        A counterexample found by brute force, kept as the golden case
        "sentinel_pressure": with a gate of 9.2103 and a sentinel of 10.21, the solver
        abandons a track that has a perfectly admissible measurement at 8.13, because
        dropping it buys two cheaper pairs elsewhere for a lower total. The track is
        lost to arithmetic rather than to the gate. Scaled by the matrix size, no
        combination of admissible pairs can outweigh a single inadmissible one, and
        every track that *can* be paired *is*.
    """
    nis_values = np.asarray(nis_values, dtype=np.float64)
    if nis_values.ndim != 2:
        raise ValueError(f"nis_values must be 2-D, got shape {nis_values.shape}")
    if threshold is None:
        threshold = gate_threshold()

    admissible = nis_values <= threshold
    rows, columns = nis_values.shape
    sentinel = threshold * (min(rows, columns) + 1.0) + 1.0
    return np.where(admissible, nis_values, sentinel), admissible


def solve_assignment(cost: np.ndarray) -> tuple[np.ndarray, float]:
    """Minimum-cost one-to-one assignment of rows to columns.

    The Hungarian algorithm in its shortest-augmenting-path form, which runs in
    O(n^2 m) and, unlike the textbook matrix-manipulation version, needs no explicit
    zero-covering step. Rows are assigned one at a time; each is routed to a free
    column along the cheapest augmenting path, with dual potentials ``u`` and ``v``
    maintained so that every reduced cost stays non-negative. When the last row is
    placed, the assignment is optimal -- the potentials are the certificate.

    Args:
        cost: ``(rows, columns)``, finite. Use :func:`gated_cost_matrix` to produce it.

    Returns:
        ``(assignment, total)`` where ``assignment[i]`` is the column given to row
        ``i``, or :data:`UNASSIGNED` when there are more rows than columns and that
        row lost. ``total`` is the summed cost of the chosen pairs.

    Note:
        **The optimal assignment is not unique; the optimal cost is.** Two correct
        implementations can return different pairings for the same matrix whenever
        costs tie, which is not hypothetical here -- a symmetric geometry produces
        exact ties. Comparing assignments across implementations is therefore the
        wrong test and comparing total cost is the right one, and this is why the
        cross-language golden vectors record the cost. Within one implementation the
        result is still deterministic: ties resolve toward the lowest column index,
        because the search below takes the first strict improvement.
    """
    cost = np.asarray(cost, dtype=np.float64)
    if cost.ndim != 2:
        raise ValueError(f"cost must be 2-D, got shape {cost.shape}")
    if not np.all(np.isfinite(cost)):
        raise ValueError("cost must be finite; infinities break the dual potentials")

    rows, columns = cost.shape
    if rows == 0 or columns == 0:
        return np.full(rows, UNASSIGNED, dtype=int), 0.0

    # The algorithm needs at least as many columns as rows. Transposing is cheaper
    # and less error-prone than padding with dummy columns, which would need their
    # cost chosen carefully to avoid competing with real ones.
    transposed = rows > columns
    work = cost.T if transposed else cost
    n, m = work.shape

    # One-based internally: index 0 of each array is the sentinel the augmenting path
    # terminates on, which removes a special case from the inner loop.
    potential_row = np.zeros(n + 1)
    potential_column = np.zeros(m + 1)
    column_owner = np.zeros(m + 1, dtype=int)
    came_from = np.zeros(m + 1, dtype=int)

    for row in range(1, n + 1):
        column_owner[0] = row
        current_column = 0
        slack = np.full(m + 1, np.inf)
        visited = np.zeros(m + 1, dtype=bool)

        while True:
            visited[current_column] = True
            owner = column_owner[current_column]
            delta = np.inf
            next_column = 0

            for column in range(1, m + 1):
                if visited[column]:
                    continue
                reduced = (
                    work[owner - 1, column - 1] - potential_row[owner] - potential_column[column]
                )
                if reduced < slack[column]:
                    slack[column] = reduced
                    came_from[column] = current_column
                if slack[column] < delta:
                    delta = slack[column]
                    next_column = column

            # Shift the potentials so the chosen column's reduced cost reaches zero,
            # keeping every other reduced cost non-negative.
            for column in range(m + 1):
                if visited[column]:
                    potential_row[column_owner[column]] += delta
                    potential_column[column] -= delta
                else:
                    slack[column] -= delta

            current_column = next_column
            if column_owner[current_column] == 0:
                break

        # Walk the augmenting path back, flipping ownership as we go.
        while current_column:
            previous = came_from[current_column]
            column_owner[current_column] = column_owner[previous]
            current_column = previous

    assignment = np.full(n, UNASSIGNED, dtype=int)
    for column in range(1, m + 1):
        if column_owner[column]:
            assignment[column_owner[column] - 1] = column - 1

    if transposed:
        flipped = np.full(rows, UNASSIGNED, dtype=int)
        for column_index, row_index in enumerate(assignment):
            if row_index != UNASSIGNED:
                flipped[row_index] = column_index
        assignment = flipped

    total = float(sum(cost[i, j] for i, j in enumerate(assignment) if j != UNASSIGNED))
    return assignment, total


def associate(nis_values: np.ndarray, threshold: float | None = None) -> Assignment:
    """Gate, then globally assign.

    Args:
        nis_values: ``(tracks, measurements)`` squared Mahalanobis distances.
        threshold: Gate. Defaults to :func:`gate_threshold`.

    Returns:
        The :class:`Assignment`. Pairs whose cost exceeded the gate are dropped even
        though the solver placed them -- the solver must assign every row it can, and
        a pair it was forced into is not evidence of anything.
    """
    nis_values = np.asarray(nis_values, dtype=np.float64)
    if threshold is None:
        threshold = gate_threshold()
    cost, admissible = gated_cost_matrix(nis_values, threshold)
    assignment, _ = solve_assignment(cost)

    pairs: list[tuple[int, int]] = []
    for track_index, measurement_index in enumerate(assignment):
        if measurement_index == UNASSIGNED:
            continue
        if not admissible[track_index, measurement_index]:
            continue
        pairs.append((track_index, int(measurement_index)))

    taken_tracks = {t for t, _ in pairs}
    taken_measurements = {m for _, m in pairs}
    return Assignment(
        pairs=tuple(pairs),
        unassigned_tracks=tuple(i for i in range(nis_values.shape[0]) if i not in taken_tracks),
        unassigned_measurements=tuple(
            j for j in range(nis_values.shape[1]) if j not in taken_measurements
        ),
        total_cost=float(sum(nis_values[t, m] for t, m in pairs)),
    )
