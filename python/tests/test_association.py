"""Tests for gating and global nearest-neighbour association (V0.5).

The solver is checked against **brute force** -- every permutation, for matrices small
enough to enumerate. That is the strongest available verification and it needs no
dependency: a second library would only tell us two implementations agree, while
exhaustive enumeration tells us the answer is optimal. Anything the Hungarian
algorithm returns that brute force can beat is a defect, with no argument available.
"""

from __future__ import annotations

import itertools
import math

import numpy as np
import pytest

from mstt.tracking.association import (
    UNASSIGNED,
    Assignment,
    associate,
    association_cost,
    gate_threshold,
    gated_cost_matrix,
    solve_assignment,
)


def brute_force(cost: np.ndarray) -> float:
    """Optimal total cost by enumerating every assignment. Small matrices only."""
    rows, columns = cost.shape
    if rows == 0 or columns == 0:
        return 0.0
    if rows <= columns:
        return min(
            sum(cost[i, order[i]] for i in range(rows))
            for order in itertools.permutations(range(columns), rows)
        )
    return min(
        sum(cost[order[j], j] for j in range(columns))
        for order in itertools.permutations(range(rows), columns)
    )


# ------------------------------------------------------------------ the gate


def test_gate_threshold_matches_published_chi_squared_values():
    """Checked against values from outside this project. A self-consistent wrong
    threshold would gate wrongly and never announce it."""
    assert gate_threshold(0.95, 2) == pytest.approx(5.9915, abs=1e-4)
    assert gate_threshold(0.99, 2) == pytest.approx(9.2103, abs=1e-4)
    assert gate_threshold(0.999, 2) == pytest.approx(13.8155, abs=1e-4)


def test_the_gate_is_one_sided():
    """A measurement that agrees with the prediction better than expected is not
    suspicious, so only the upper tail gates. If this were the two-sided interval the
    lower bound would be 0.0506 and a near-perfect detection would be rejected."""
    threshold = gate_threshold(0.99, 2)
    almost_perfect_nis = 1e-6

    assert almost_perfect_nis <= threshold


def test_a_tighter_gate_is_a_smaller_threshold():
    assert gate_threshold(0.90, 2) < gate_threshold(0.99, 2) < gate_threshold(0.999, 2)


# ---------------------------------------------------------- the cost matrix


def test_inadmissible_entries_become_a_large_finite_sentinel():
    """Finite, not infinite: the solver adds and subtracts matrix entries, and two
    infinities meeting produce NaN, which would propagate silently."""
    cost, admissible = gated_cost_matrix(np.array([[1.0, 100.0], [100.0, 2.0]]), 9.21)

    assert np.all(np.isfinite(cost))
    assert admissible.tolist() == [[True, False], [False, True]]
    assert cost[0, 1] > 9.21


@pytest.mark.parametrize("size", [1, 2, 5, 10])
def test_an_admissible_solution_is_always_preferred_to_one_using_the_sentinel(size):
    """The property the sentinel exists to guarantee, asserted directly.

    A first attempt at this test compared a sentinel taken from a 1x1 matrix against
    a requirement about a 5x5 one, and failed. The sentinel is derived from the
    matrix's own size, so that comparison was meaningless -- the test was wrong, not
    the code. Asserting the property rather than the formula is both correct and
    stronger: it survives the formula being rewritten.

    Every admissible pair sits exactly at the gate's edge, which is the worst case.
    An all-admissible assignment then costs as much as it possibly can, so if one
    sentinel still outweighs the lot, the margin holds everywhere below.
    """
    threshold = 9.2103
    nis = np.full((size, size), threshold)
    cost, admissible = gated_cost_matrix(nis, threshold)

    assert np.all(admissible)
    assert cost.max() == pytest.approx(threshold)

    sentinel = gated_cost_matrix(np.full((size, size), 1e6), threshold)[0][0, 0]
    assert sentinel > size * threshold, (
        "one gated-out pair must cost more than every admissible pair combined, or "
        "the solver can prefer an impossible assignment to a possible one"
    )


def test_a_non_two_dimensional_cost_matrix_is_rejected():
    with pytest.raises(ValueError, match="2-D"):
        gated_cost_matrix(np.array([1.0, 2.0]))


# ------------------------------------------------------------- the solver


def test_the_case_greedy_nearest_neighbour_gets_wrong():
    """The reason ADR-015 chose a global solver.

    Row 0's cheapest column is 0, at cost 1. Taking it forces row 1 onto column 1 at
    cost 9, for 10. Giving row 0 its *second* choice costs 2 and frees column 0 for
    row 1 at 2, for 4. Greedy cannot see this because it commits before looking.
    """
    cost = np.array([[1.0, 2.0], [2.0, 9.0]])

    assignment, total = solve_assignment(cost)

    assert total == pytest.approx(4.0)
    assert assignment.tolist() == [1, 0]


@pytest.mark.parametrize("seed", range(40))
def test_the_solver_matches_brute_force_on_square_matrices(seed):
    rng = np.random.default_rng(seed)
    size = int(rng.integers(1, 7))
    cost = rng.uniform(0.0, 50.0, size=(size, size))

    _, total = solve_assignment(cost)

    assert total == pytest.approx(brute_force(cost), rel=1e-12)


@pytest.mark.parametrize("seed", range(40))
def test_the_solver_matches_brute_force_on_rectangular_matrices(seed):
    """Both orientations. More measurements than tracks is the ordinary case with
    clutter present; more tracks than measurements happens whenever the radar misses.
    """
    rng = np.random.default_rng(1000 + seed)
    rows = int(rng.integers(1, 6))
    columns = int(rng.integers(1, 6))
    cost = rng.uniform(0.0, 50.0, size=(rows, columns))

    assignment, total = solve_assignment(cost)

    assert total == pytest.approx(brute_force(cost), rel=1e-12)
    assert (assignment != UNASSIGNED).sum() == min(rows, columns)


def test_every_index_is_used_at_most_once():
    """The one-to-one constraint, which is the physical content of the model: a target
    produces at most one detection per scan."""
    rng = np.random.default_rng(7)
    cost = rng.uniform(0.0, 50.0, size=(6, 6))

    assignment, _ = solve_assignment(cost)
    taken = [j for j in assignment if j != UNASSIGNED]

    assert len(taken) == len(set(taken))


def test_a_matrix_with_ties_still_returns_the_optimal_cost():
    """The optimal assignment is not unique when costs tie; the optimal cost is. This
    is why the cross-language vectors record cost rather than pairings."""
    cost = np.ones((4, 4))

    assignment, total = solve_assignment(cost)

    assert total == pytest.approx(4.0)
    assert sorted(assignment.tolist()) == [0, 1, 2, 3]


def test_the_solver_is_deterministic():
    """Same input, same output, every time -- SYS-003 applies to the tracker as well
    as to the simulator."""
    rng = np.random.default_rng(99)
    cost = rng.uniform(0.0, 50.0, size=(5, 5))

    first, _ = solve_assignment(cost)
    second, _ = solve_assignment(cost)

    assert first.tolist() == second.tolist()


@pytest.mark.parametrize("shape", [(0, 0), (0, 3), (3, 0)])
def test_empty_inputs_are_handled(shape):
    """A scan in which the radar detected nothing, or a tracker holding no tracks.
    Both are ordinary, and neither should need a special case at the call site."""
    assignment, total = solve_assignment(np.zeros(shape))

    assert total == 0.0
    assert assignment.tolist() == [UNASSIGNED] * shape[0]


def test_infinite_costs_are_rejected_rather_than_silently_producing_nan():
    with pytest.raises(ValueError, match="finite"):
        solve_assignment(np.array([[1.0, np.inf], [2.0, 3.0]]))


def test_a_single_track_and_a_single_measurement():
    assignment, total = solve_assignment(np.array([[3.5]]))

    assert assignment.tolist() == [0]
    assert total == pytest.approx(3.5)


# ----------------------------------------------------- gate plus assignment


def test_association_pairs_each_track_with_its_own_measurement():
    result = associate(np.array([[0.5, 30.0], [30.0, 0.8]]))

    assert result.pairs == ((0, 0), (1, 1))
    assert result.unassigned_tracks == ()
    assert result.unassigned_measurements == ()
    assert result.total_cost == pytest.approx(1.3)


def test_a_measurement_outside_every_gate_is_left_unassigned():
    """Clutter, or a new target. V0.5 cannot tell those apart -- initiation is V0.6."""
    result = associate(np.array([[0.5, 500.0]]))

    assert result.pairs == ((0, 0),)
    assert result.unassigned_measurements == (1,)


def test_a_track_whose_candidates_are_all_gated_out_gets_nothing():
    """The solver must place every row it can, so it will return a pair here. That
    pair is not evidence of anything and is discarded after the fact."""
    result = associate(np.array([[500.0, 600.0]]))

    assert result.pairs == ()
    assert result.unassigned_tracks == (0,)
    assert result.unassigned_measurements == (0, 1)
    assert result.total_cost == 0.0


def test_gating_changes_the_answer_the_solver_would_otherwise_give():
    """Without the gate the solver would pair track 1 with the only column left, at a
    cost of 400, purely because it had to choose something."""
    nis = np.array([[1.0, 2.0], [400.0, 500.0]])

    ungated = solve_assignment(nis)[0]
    gated = associate(nis)

    assert ungated.tolist() == [1, 0], "ungated, the solver assigns both rows"
    assert gated.pairs == ((0, 0),)
    assert gated.unassigned_tracks == (1,)


def test_more_measurements_than_tracks_leaves_the_extras_unassigned():
    result = associate(np.array([[0.4, 8.0, 1000.0]]))

    assert len(result.pairs) == 1
    assert result.pairs[0] == (0, 0)
    assert set(result.unassigned_measurements) == {1, 2}


def test_more_tracks_than_measurements_leaves_the_extras_unassigned():
    """A missed detection. Every track still predicts; one of them simply has nothing
    to update with this scan."""
    result = associate(np.array([[0.4], [0.9], [1.2]]))

    assert len(result.pairs) == 1
    assert len(result.unassigned_tracks) == 2


def test_the_crossing_case_in_miniature():
    """Scenario D, reduced to one scan at the moment it matters.

    Two targets at nearly the same place. Track 0 is marginally closer to BOTH
    measurements, so a greedy pass over tracks takes measurement 0 and leaves track 1
    with measurement 1 at a cost of 9.0 -- total 9.2. The global solution swaps them
    for a total of 2.3. At a crossing this is the difference between two tracks that
    follow their own targets and two that swap identities.
    """
    nis = np.array([[0.2, 2.0], [0.3, 9.0]])

    greedy_total = nis[0, 0] + nis[1, 1]
    result = associate(nis)

    assert greedy_total == pytest.approx(9.2)
    assert result.total_cost == pytest.approx(2.3)
    assert result.pairs == ((0, 1), (1, 0))


def test_measurement_for_reports_unassigned_rather_than_raising():
    result = associate(np.array([[0.5, 500.0], [500.0, 500.0]]))

    assert result.measurement_for(0) == 0
    assert result.measurement_for(1) == UNASSIGNED


def test_an_assignment_with_no_tracks_is_well_formed():
    result = associate(np.zeros((0, 3)))

    assert result == Assignment((), (), (0, 1, 2), 0.0)


def test_total_cost_is_the_sum_of_the_chosen_pairs_only():
    """Not of the sentinel-filled matrix the solver actually worked on."""
    nis = np.array([[0.5, 1000.0], [1000.0, 1.5]])

    result = associate(nis)

    assert result.total_cost == pytest.approx(2.0)
    assert math.isfinite(result.total_cost)


# ------------------------------------------- the association cost (V0.7, ADR-018)


def test_the_cost_adds_each_tracks_own_log_determinant():
    nis = np.array([[1.0, 2.0], [3.0, 4.0]])

    cost = association_cost(nis, np.array([0.5, -0.5]))

    assert cost.tolist() == [[1.5, 2.5], [2.5, 3.5]]


def test_a_one_dimensional_determinant_is_broadcast_along_each_row():
    """The per-track form, which is correct only for a sensor whose ``R`` is fixed.

    Constant along a row, so it cancels when one track competes with itself across
    measurements and does not cancel when two tracks compete for one measurement --
    the case ADR-017 is about. **This engine does not use this form**: ADR-004's
    converted measurement makes ``|R_xy|`` proportional to the square of the
    measurement's range, so the engine passes a full matrix. The form is kept because
    it is the textbook one and the golden vectors exercise both.
    """
    nis = np.zeros((2, 4))

    cost = association_cost(nis, np.array([7.0, -3.0]))

    assert cost[0].tolist() == [7.0] * 4
    assert cost[1].tolist() == [-3.0] * 4


def test_a_two_dimensional_determinant_is_charged_per_pair():
    """What the engine actually passes, because ``S = H P H' + R_j`` depends on the
    measurement through ``R_j`` as well as on the track through ``P``."""
    cost = association_cost(np.zeros((2, 2)), np.array([[1.0, 2.0], [3.0, 4.0]]))

    assert cost.tolist() == [[1.0, 2.0], [3.0, 4.0]]


def test_a_per_pair_determinant_decides_between_two_equally_likely_measurements():
    """Two measurements at the same Mahalanobis distance from one track. Only their
    own precision can separate them, and the near one -- a smaller converted
    covariance -- is the more probable origin."""
    near = 2.0 * math.log(10.0) + math.log(2.0**2 * math.radians(1.0) ** 2)
    far = 2.0 * math.log(900.0) + math.log(2.0**2 * math.radians(1.0) ** 2)
    nis = np.array([[2.0, 2.0]])

    result = associate(nis, cost_values=association_cost(nis, np.array([[near, far]])))

    assert result.measurement_for(0) == 0, "the precise measurement should win"


def test_a_per_pair_determinant_of_the_wrong_shape_is_rejected():
    with pytest.raises(ValueError, match="expected"):
        association_cost(np.zeros((2, 3)), np.zeros((2, 4)))


def test_the_cost_is_negative_when_the_uncertainty_ellipse_is_small():
    """``ln|S|`` is negative whenever ``|S| < 1``, so the cost matrix is not
    sign-constrained and nothing downstream may assume it is."""
    cost = association_cost(np.zeros((1, 1)), np.array([math.log(0.01)]))

    assert cost[0, 0] < 0.0


@pytest.mark.parametrize(
    "nis, log_determinants, message",
    [
        (np.zeros(3), np.zeros(3), "must be 2-D"),
        (np.zeros((2, 2)), np.zeros((2, 2, 2)), "must be 1-D or 2-D"),
        (np.zeros((3, 2)), np.zeros(2), "entries for 3 tracks"),
        (np.full((1, 1), np.inf), np.zeros(1), "nis_values must be finite"),
        (np.zeros((1, 1)), np.array([np.nan]), "singular S is a bug"),
    ],
)
def test_malformed_cost_inputs_are_rejected(nis, log_determinants, message):
    with pytest.raises(ValueError, match=message):
        association_cost(nis, log_determinants)


# The two tracks of ADR-017, reduced to the one scan that decides the outcome.
#
# A mature track knows where its target is to about 2 m per axis. A freshly initiated
# track carries the full 20 m/s velocity prior, so after one step its position
# uncertainty is an order of magnitude wider. One measurement arrives, 6 m from the
# mature track's prediction -- inside its gate, but only just -- and 15 m from the
# fresh track's, which is simply wrong.
MATURE_S = np.diag([4.0, 4.0])
FRESH_S = np.diag([400.0, 400.0])
MATURE_INNOVATION = np.array([6.0, 0.0])
FRESH_INNOVATION = np.array([15.0, 0.0])


def _nis(innovation: np.ndarray, covariance: np.ndarray) -> float:
    return float(innovation @ np.linalg.solve(covariance, innovation))


def test_on_nis_alone_a_fresh_track_outbids_a_mature_one():
    """ADR-017's defect, reproduced as a unit test rather than inferred from a log.

    The fresh track's prediction is wrong by 15 m and the mature track's by 6 m, and
    the fresh track still wins -- 0.5625 against 9.0 -- because its covariance is wide
    enough to make any innovation look small. The measurement belongs to the mature
    track by every physical reading of the geometry, and global nearest neighbour on
    the NIS hands it to the newcomer, after which the mature track starves.
    """
    nis = np.array([[_nis(MATURE_INNOVATION, MATURE_S)], [_nis(FRESH_INNOVATION, FRESH_S)]])

    assert nis[0, 0] == pytest.approx(9.0)
    assert nis[1, 0] == pytest.approx(0.5625)
    assert nis[0, 0] < gate_threshold(), "the mature track's gate must admit it"

    result = associate(nis)

    assert result.measurement_for(1) == 0, "the fresh track takes it"
    assert result.measurement_for(0) == UNASSIGNED


def test_pricing_a_tracks_own_uncertainty_returns_the_measurement_to_the_mature_track():
    """ADR-018's fix, on exactly the data of the test above, changing only the cost.

    The fresh track's wide covariance costs it ``ln(400 * 400) = 11.98``, against the
    mature track's ``ln(4 * 4) = 2.77``. Totals of 12.55 and 11.77: the newcomer's
    9.44-unit head start on the NIS is more than paid back.
    """
    nis = np.array([[_nis(MATURE_INNOVATION, MATURE_S)], [_nis(FRESH_INNOVATION, FRESH_S)]])
    log_determinants = np.array(
        [math.log(np.linalg.det(MATURE_S)), math.log(np.linalg.det(FRESH_S))]
    )
    cost = association_cost(nis, log_determinants)

    assert cost[0, 0] == pytest.approx(11.7726, abs=1e-4)
    assert cost[1, 0] == pytest.approx(12.5454, abs=1e-4)

    result = associate(nis, cost_values=cost)

    assert result.measurement_for(0) == 0, "the mature track keeps its own measurement"
    assert result.measurement_for(1) == UNASSIGNED
    assert result.total_cost == pytest.approx(11.7726, abs=1e-4)


def test_the_gate_still_tests_the_nis_and_not_the_cost():
    """A chi-squared threshold applies to a chi-squared statistic. ``ln|S|`` would make
    a pair admissible or not depending on a quantity whose distribution the threshold
    knows nothing about, so a cheap cost must not rescue an ungateable pair."""
    nis = np.array([[1000.0]])
    cost = np.array([[-50.0]])

    result = associate(nis, cost_values=cost)

    assert result.pairs == ()
    assert result.unassigned_tracks == (0,)
    assert result.unassigned_measurements == (0,)


def test_the_cost_cannot_rescue_a_pair_the_gate_rejected_even_when_it_is_the_cheapest():
    """Same point from the other side: the rejected pair is the cheapest entry in the
    matrix, and the solver still does not get to keep it."""
    nis = np.array([[1000.0, 5.0], [5.0, 1000.0]])
    cost = np.array([[-99.0, 1.0], [1.0, 2.0]])

    result = associate(nis, cost_values=cost)

    assert result.pairs == ((0, 1), (1, 0))


def test_total_cost_sums_the_quantity_minimised_rather_than_the_gating_statistic():
    nis = np.array([[0.5, 1000.0], [1000.0, 1.5]])
    cost = np.array([[10.0, -1.0], [-1.0, 20.0]])

    result = associate(nis, cost_values=cost)

    assert result.pairs == ((0, 0), (1, 1))
    assert result.total_cost == pytest.approx(30.0)


def test_a_cost_matrix_of_the_wrong_shape_is_rejected():
    with pytest.raises(ValueError, match="expected"):
        associate(np.zeros((2, 3)), cost_values=np.zeros((3, 2)))


def test_a_non_finite_cost_matrix_is_rejected():
    with pytest.raises(ValueError, match="cost_values must be finite"):
        gated_cost_matrix(np.zeros((1, 1)), 9.21, np.full((1, 1), np.inf))


@pytest.mark.parametrize("seed", range(12))
def test_every_track_that_can_be_paired_is_paired_for_arbitrary_signed_costs(seed):
    """The sentinel invariant, re-verified for the case that broke V0.5's formula.

    That formula bounded admissible costs by the gate threshold, which is true of the
    NIS and false of anything else. Here the costs are large, shifted and signed, and
    unrelated to the gating statistic -- so if the margin were still derived from the
    threshold the solver would be free to abandon a pairable track. The number of
    pairs is compared against the largest matching brute force can find on the
    admissible entries alone.
    """
    rng = np.random.default_rng(seed)
    rows = int(rng.integers(1, 5))
    columns = int(rng.integers(1, 5))
    threshold = gate_threshold()
    nis = rng.uniform(0.0, 40.0, size=(rows, columns))
    cost = rng.uniform(-500.0, 500.0, size=(rows, columns))
    admissible = nis <= threshold

    result = associate(nis, threshold, cost)

    best = 0
    if rows <= columns:
        for order in itertools.permutations(range(columns), rows):
            best = max(best, sum(admissible[i, order[i]] for i in range(rows)))
    else:
        for order in itertools.permutations(range(rows), columns):
            best = max(best, sum(admissible[order[j], j] for j in range(columns)))

    assert len(result.pairs) == best, (
        "a track holding an admissible measurement was abandoned: the sentinel margin "
        "does not survive costs that the gate does not bound"
    )
