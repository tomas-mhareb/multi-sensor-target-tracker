"""Tests for the coordinated-turn model and manoeuvre schedules (V0.4).

The turn model is checked against closed-form circle geometry rather than against
itself. A manoeuvre model that is self-consistent and wrong would produce a smooth,
plausible trajectory, and every accuracy figure measured against it would be a
measurement of the wrong thing.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from mstt.sim.manoeuvre import ManoeuvreError, ManoeuvrePlan, TurnSegment
from mstt.sim.motion import (
    IDX_VX,
    IDX_VY,
    IDX_X,
    IDX_Y,
    constant_velocity_transition,
    coordinated_turn_transition,
    turn_radius_m,
)
from mstt.sim.target import Target
from mstt.sim.world import World


def advance(state, dt_s, turn_rate_radps, steps=1):
    transition = coordinated_turn_transition(dt_s, turn_rate_radps)
    state = np.asarray(state, dtype=np.float64)
    for _ in range(steps):
        state = transition @ state
    return state


# ------------------------------------------------------- the turn model itself


def test_a_quarter_turn_matches_closed_form_circle_geometry():
    """Starting at the origin heading East and turning left 90 degrees in one second.

    The arc is a quarter circle of radius r = v / w centred at (0, r), so the end
    point is (r, r) and the heading is due North. Every number here comes from the
    geometry, not from the implementation.
    """
    speed_mps = 10.0
    turn_rate_radps = math.radians(90.0)
    radius_m = speed_mps / turn_rate_radps

    state = advance([0.0, 0.0, speed_mps, 0.0], 1.0, turn_rate_radps)

    assert state[IDX_X] == pytest.approx(radius_m, abs=1e-12)
    assert state[IDX_Y] == pytest.approx(radius_m, abs=1e-12)
    assert state[IDX_VX] == pytest.approx(0.0, abs=1e-12)
    assert state[IDX_VY] == pytest.approx(speed_mps, abs=1e-12)


def test_speed_is_preserved_exactly():
    """The defining property of a coordinated turn: the velocity rotates, it does not
    grow or shrink. A model that changed speed would be an acceleration model wearing
    a turn model's name, and the lateral acceleration the scenario advertises would be
    wrong."""
    state = advance([100.0, -50.0, 8.0, 4.0], 0.1, math.radians(10.0), steps=200)

    assert math.hypot(state[IDX_VX], state[IDX_VY]) == pytest.approx(
        math.hypot(8.0, 4.0), rel=1e-12
    )


def test_a_full_revolution_returns_to_the_starting_state():
    """360 degrees of turn must close the circle, in position as well as heading.

    This is the strongest single check on the position terms: an error in the integral
    of the rotating velocity would leave a visible gap, and no amount of
    self-consistency would close it.
    """
    initial = np.array([37.0, -11.0, 6.0, 8.0])
    turn_rate_radps = math.radians(36.0)  # a full revolution in 10 s

    state = advance(initial, 0.1, turn_rate_radps, steps=100)

    assert state == pytest.approx(initial, abs=1e-9)


def test_a_zero_turn_rate_is_exactly_the_constant_velocity_matrix():
    """Not approximately. The two must be bit-identical, so that a scenario with a
    manoeuvre list that happens to be empty produces the same truth, byte for byte, as
    one without the key at all (SYS-003)."""
    assert np.array_equal(coordinated_turn_transition(0.1, 0.0), constant_velocity_transition(0.1))


@pytest.mark.parametrize("turn_rate_radps", [1e-6, 1e-9, 1e-12, -1e-9, 1e-300])
def test_very_small_turn_rates_stay_finite_and_approach_straight_smoothly(turn_rate_radps):
    """The numerical reason the model is written through sinc.

    Evaluated naively, sin(a)/w divides by zero at w = 0 and 1 - cos(a) cancels away
    every significant digit for small a -- at a = 1e-8 the subtraction discards every
    significant digit it had. A tolerance-based branch would avoid the division but
    make the model discontinuous at whatever the tolerance happened to be, which would
    appear as a step in the trajectory.

    The bound asserted is the mathematical one rather than a round number. Over one
    step the velocity rotates by a = w*dt, so every entry differs from the
    constant-velocity matrix by at most of order a: sin(a) ~ a in the velocity block,
    and (1 - cos a)/w ~ w*dt^2/2 in the position block. Asserting a fixed absolute
    tolerance here was wrong and caught a correct result as a failure -- at
    w = 1e-6 rad/s the difference of 1e-7 is the real turn, not noise.
    """
    dt_s = 0.1
    transition = coordinated_turn_transition(dt_s, turn_rate_radps)

    assert np.all(np.isfinite(transition))
    deviation = np.max(np.abs(transition - constant_velocity_transition(dt_s)))
    assert deviation <= 2.0 * abs(turn_rate_radps) * dt_s


def test_turn_direction_follows_the_angle_convention():
    """Positive is counter-clockwise, matching docs/conventions.md section 2.

    A sign error here is exactly the mirrored-track class of bug the conventions
    document exists to prevent: the trajectory would still be a plausible turn, in the
    wrong direction.
    """
    left = advance([0.0, 0.0, 10.0, 0.0], 1.0, math.radians(30.0))
    right = advance([0.0, 0.0, 10.0, 0.0], 1.0, math.radians(-30.0))

    assert left[IDX_Y] > 0.0, "a positive rate must turn toward North from East"
    assert right[IDX_Y] < 0.0
    assert left[IDX_X] == pytest.approx(right[IDX_X])
    assert left[IDX_Y] == pytest.approx(-right[IDX_Y])


def test_the_turn_follows_the_arc_and_not_the_chord():
    """One 1 s step must equal ten 0.1 s steps, to machine precision.

    The transition is the exact solution of the model over the interval, so
    subdividing changes nothing. A model that moved along the chord would disagree,
    and the disagreement would grow with the step size -- making truth depend on the
    simulation timestep, which SYS-003 cannot tolerate.
    """
    whole = advance([0.0, 0.0, 10.0, 0.0], 1.0, math.radians(45.0))
    split = advance([0.0, 0.0, 10.0, 0.0], 0.1, math.radians(45.0), steps=10)

    assert split == pytest.approx(whole, abs=1e-12)


def test_turn_radius_matches_speed_over_rate():
    assert turn_radius_m(20.0, math.radians(10.0)) == pytest.approx(114.5916, abs=1e-4)
    assert turn_radius_m(10.0, 0.0) == math.inf


def test_the_radius_the_model_produces_is_the_radius_the_helper_reports():
    """Pins the authoring helper to the model, so a scenario author who sizes a turn
    with turn_radius_m gets the turn they sized."""
    speed_mps, turn_rate_radps = 8.9442719, math.radians(10.0)
    # A quarter turn from the origin heading East ends at (r, r).
    state = advance([0.0, 0.0, speed_mps, 0.0], 9.0, turn_rate_radps)

    assert state[IDX_X] == pytest.approx(turn_radius_m(speed_mps, turn_rate_radps), rel=1e-9)


@pytest.mark.parametrize("dt_s", [0.0, -0.1])
def test_turn_transition_rejects_a_non_positive_timestep(dt_s):
    with pytest.raises(ValueError, match="strictly positive"):
        coordinated_turn_transition(dt_s, 0.1)


@pytest.mark.parametrize("turn_rate_radps", [float("nan"), float("inf")])
def test_turn_transition_rejects_a_non_finite_rate(turn_rate_radps):
    with pytest.raises(ValueError, match="finite"):
        coordinated_turn_transition(0.1, turn_rate_radps)


# ------------------------------------------------------------ turn segments


def test_a_segment_reports_the_rate_inside_its_interval():
    segment = TurnSegment(10.0, 20.0, 0.5)

    assert segment.contains(10.0)
    assert segment.contains(19.999)
    assert segment.duration_s == pytest.approx(10.0)


def test_the_segment_interval_is_half_open():
    """[start, end). Abutting segments must hand over with no step in both or neither.

    A closed interval would double-count the boundary step and shift the trajectory by
    one timestep's worth of turn relative to what the author wrote -- invisible on a
    plot, and enough to make truth depend on how the boundary is read.
    """
    first = TurnSegment(10.0, 20.0, 0.5)
    second = TurnSegment(20.0, 30.0, -0.5)

    assert first.contains(10.0) and not second.contains(10.0)
    assert not first.contains(20.0) and second.contains(20.0)


def test_a_segment_rejects_a_non_positive_duration():
    with pytest.raises(ManoeuvreError, match="end_s > start_s"):
        TurnSegment(20.0, 20.0, 0.5)
    with pytest.raises(ManoeuvreError, match="end_s > start_s"):
        TurnSegment(20.0, 10.0, 0.5)


def test_a_segment_rejects_a_start_before_time_zero():
    with pytest.raises(ManoeuvreError, match="before t = 0"):
        TurnSegment(-1.0, 10.0, 0.5)


# -------------------------------------------------------------- plans


def test_an_empty_plan_is_straight_and_reports_zero_everywhere():
    plan = ManoeuvrePlan()

    assert plan.is_straight
    assert plan.turn_rate_at(0.0) == 0.0
    assert plan.turn_rate_at(1e6) == 0.0
    assert plan.total_turn_rad() == 0.0


def test_a_plan_reports_the_rate_in_force_and_zero_between_segments():
    plan = ManoeuvrePlan((TurnSegment(10.0, 20.0, 0.5), TurnSegment(30.0, 40.0, -0.5)))

    assert plan.turn_rate_at(5.0) == 0.0
    assert plan.turn_rate_at(15.0) == 0.5
    assert plan.turn_rate_at(25.0) == 0.0
    assert plan.turn_rate_at(35.0) == -0.5
    assert plan.turn_rate_at(45.0) == 0.0
    assert not plan.is_straight


def test_a_plan_rejects_overlapping_segments():
    """Silently picking one would make the trajectory depend on the order the author
    happened to write them in, which is not a property truth may have."""
    with pytest.raises(ManoeuvreError, match="overlap"):
        ManoeuvrePlan((TurnSegment(10.0, 25.0, 0.5), TurnSegment(20.0, 30.0, -0.5)))


def test_a_plan_accepts_segments_in_any_order():
    """Overlap is checked after sorting, so a scenario file listing turns out of order
    is validated correctly rather than accidentally passing."""
    plan = ManoeuvrePlan((TurnSegment(30.0, 40.0, -0.5), TurnSegment(10.0, 20.0, 0.5)))

    assert plan.turn_rate_at(15.0) == 0.5
    assert plan.turn_rate_at(35.0) == -0.5


def test_a_plan_accepts_abutting_segments():
    """A turn that ends exactly where the next begins is a reversal, not an overlap."""
    plan = ManoeuvrePlan((TurnSegment(10.0, 20.0, 0.5), TurnSegment(20.0, 30.0, -0.5)))

    assert plan.turn_rate_at(20.0) == -0.5


def test_total_turn_reads_back_what_the_author_intended():
    """Ninety degrees at ten degrees per second for nine seconds."""
    plan = ManoeuvrePlan((TurnSegment(15.0, 24.0, math.radians(-10.0)),))

    assert math.degrees(plan.total_turn_rad()) == pytest.approx(-90.0)


# ---------------------------------------------------------- the world loop


def straight_world(plans=None, duration_s=10.0):
    return World(
        [Target.from_position_velocity(1, (0.0, 0.0), (10.0, 0.0))],
        dt_s=0.1,
        duration_s=duration_s,
        plans=plans,
    )


def test_a_world_without_plans_is_unchanged():
    """V0.4 must be additive: every scenario written before it produces the same truth.

    Compared against a world built with an explicitly empty plan, so the equality is
    asserted rather than assumed from the code path.
    """
    without = [s.targets[0].state.copy() for s in straight_world().run()]
    with_empty = [s.targets[0].state.copy() for s in straight_world({1: ManoeuvrePlan()}).run()]

    assert not straight_world().has_manoeuvres
    for a, b in zip(without, with_empty, strict=True):
        assert np.array_equal(a, b)


def test_a_world_turns_only_during_the_scheduled_interval():
    plan = ManoeuvrePlan((TurnSegment(2.0, 4.0, math.radians(45.0)),))
    states = list(straight_world({1: plan}).run())
    heading_deg = [math.degrees(s.targets[0].heading_rad) for s in states]

    assert straight_world({1: plan}).has_manoeuvres
    assert heading_deg[0] == pytest.approx(0.0, abs=1e-12)
    assert heading_deg[20] == pytest.approx(0.0, abs=1e-12), "turn has not started at t = 2.0"
    # Two seconds at 45 deg/s is 90 degrees, complete by t = 4.0.
    assert heading_deg[40] == pytest.approx(90.0, abs=1e-9)
    assert heading_deg[-1] == pytest.approx(90.0, abs=1e-9), "heading must hold after the turn"


def test_only_the_scheduled_target_manoeuvres():
    plan = ManoeuvrePlan((TurnSegment(1.0, 3.0, math.radians(45.0)),))
    world = World(
        [
            Target.from_position_velocity(1, (0.0, 0.0), (10.0, 0.0)),
            Target.from_position_velocity(2, (0.0, 100.0), (10.0, 0.0)),
        ],
        dt_s=0.1,
        duration_s=5.0,
        plans={1: plan},
    )

    final = list(world.run())[-1].targets
    turning = next(t for t in final if t.target_id == 1)
    straight = next(t for t in final if t.target_id == 2)

    assert math.degrees(turning.heading_rad) == pytest.approx(90.0, abs=1e-9)
    assert math.degrees(straight.heading_rad) == pytest.approx(0.0, abs=1e-12)
    assert straight.x_m == pytest.approx(50.0, abs=1e-9)


def test_a_world_rejects_a_plan_for_a_target_that_does_not_exist():
    """A typo in a target id would otherwise do nothing at all, leaving the author
    looking at a straight trajectory with no idea why."""
    with pytest.raises(ManoeuvreError, match="unknown target id"):
        straight_world({99: ManoeuvrePlan((TurnSegment(1.0, 2.0, 0.5),))})


def test_a_world_rejects_a_turn_scheduled_after_the_run_ends():
    with pytest.raises(ManoeuvreError, match="never happens"):
        straight_world({1: ManoeuvrePlan((TurnSegment(50.0, 55.0, 0.5),))}, duration_s=10.0)


def test_the_world_reports_its_schedule():
    plan = ManoeuvrePlan((TurnSegment(1.0, 3.0, 0.5),))
    world = straight_world({1: plan})

    assert world.manoeuvres == {1: plan}
    # A copy, so a caller cannot reach in and change the run mid-flight.
    world.manoeuvres[1] = ManoeuvrePlan()
    assert world.manoeuvres == {1: plan}
