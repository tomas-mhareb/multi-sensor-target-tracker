"""Scheduled manoeuvres: what a target does, and when (V0.4).

A manoeuvre plan belongs to the *world*, not to a :class:`~mstt.sim.target.Target`.
A Target is deliberately the target's state at one instant, frozen, with no memory of
where it has been or intention about where it is going; attaching a schedule to it
would make it a trajectory object wearing a state object's name. The World owns
simulation time, so the World owns the plan that is indexed by it.

Only one manoeuvre type exists at V0.4: a constant-rate turn. That is enough to answer
the question V0.4 is for -- how a constant-velocity filter copes with model error, and
what process noise intensity accounts for it honestly. Acceleration along track, climb
and descent, and waypoint following are not added speculatively.
"""

from __future__ import annotations

from dataclasses import dataclass


class ManoeuvreError(ValueError):
    """A manoeuvre schedule that cannot be executed as written."""


@dataclass(frozen=True)
class TurnSegment:
    """A constant-rate turn over a half-open time interval.

    Attributes:
        start_s: Simulation time the turn begins, inclusive.
        end_s: Simulation time the turn ends, **exclusive**.
        turn_rate_radps: Angular rate, positive counter-clockwise.

    Note:
        The interval is half-open, ``[start_s, end_s)``, and that is a decision rather
        than an accident. Each simulation step is propagated with the turn rate in
        force at the step's *start*, so two abutting segments -- one ending at 20 s and
        the next beginning at 20 s -- hand over cleanly with no step belonging to both
        and none to neither. A closed interval would double-count the boundary step,
        and the resulting trajectory would differ from the one the author described by
        exactly one timestep's worth of turn. That is far too small to notice on a plot
        and large enough to make truth irreproducible between two readings of the same
        scenario file.
    """

    start_s: float
    end_s: float
    turn_rate_radps: float

    def __post_init__(self) -> None:
        if not self.end_s > self.start_s:
            raise ManoeuvreError(
                f"turn segment must have end_s > start_s, got "
                f"start_s={self.start_s!r}, end_s={self.end_s!r}"
            )
        if self.start_s < 0.0:
            raise ManoeuvreError(f"turn segment cannot start before t = 0, got {self.start_s!r}")

    @property
    def duration_s(self) -> float:
        return self.end_s - self.start_s

    def contains(self, t_s: float) -> bool:
        return self.start_s <= t_s < self.end_s


@dataclass(frozen=True)
class ManoeuvrePlan:
    """What one target does over a run: zero or more non-overlapping turns.

    Outside every segment the target flies straight, so a plan with no segments is a
    constant-velocity target and is exactly what every scenario before V0.4 described.
    """

    segments: tuple[TurnSegment, ...] = ()

    def __post_init__(self) -> None:
        ordered = sorted(self.segments, key=lambda s: s.start_s)
        for earlier, later in zip(ordered, ordered[1:], strict=False):
            if later.start_s < earlier.end_s:
                raise ManoeuvreError(
                    f"turn segments overlap: [{earlier.start_s}, {earlier.end_s}) and "
                    f"[{later.start_s}, {later.end_s}). A target cannot turn at two "
                    f"rates at once, and silently picking one would make the "
                    f"trajectory depend on the order they were written in"
                )

    def turn_rate_at(self, t_s: float) -> float:
        """Turn rate in force at ``t_s``; zero when the target is flying straight."""
        for segment in self.segments:
            if segment.contains(t_s):
                return segment.turn_rate_radps
        return 0.0

    @property
    def is_straight(self) -> bool:
        """True when this plan never turns."""
        return not self.segments

    def total_turn_rad(self) -> float:
        """Total signed heading change, radians. Useful for checking a scenario reads
        as its author intended: a 90 degree turn should come out as +1.5708."""
        return sum(s.turn_rate_radps * s.duration_s for s in self.segments)
