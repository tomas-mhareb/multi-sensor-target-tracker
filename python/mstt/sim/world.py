"""The simulated world: a set of ground-truth targets advanced on a fixed clock."""

from __future__ import annotations

from collections.abc import Iterator, Mapping
from dataclasses import dataclass

import numpy as np

from mstt.sim.manoeuvre import ManoeuvreError, ManoeuvrePlan
from mstt.sim.motion import constant_velocity_transition, coordinated_turn_transition
from mstt.sim.target import Target


@dataclass(frozen=True)
class WorldState:
    """All ground-truth targets at a single simulation time."""

    t_s: float
    targets: tuple[Target, ...]


class World:
    """Advances a collection of targets on a fixed timestep.

    The world owns simulation time only. It has no knowledge of sensors, noise, or
    tracking; it answers exactly one question — where is everything, when. Keeping
    that boundary strict is what allows ground truth to be generated once and reused
    across any number of sensor configurations.
    """

    def __init__(
        self,
        targets: list[Target],
        dt_s: float,
        duration_s: float,
        plans: Mapping[int, ManoeuvrePlan] | None = None,
    ) -> None:
        """
        Args:
            targets: Initial ground-truth targets. Must be non-empty with unique IDs.
            dt_s: Simulation timestep in seconds, strictly positive.
            duration_s: Total simulated duration in seconds, non-negative.
            plans: Optional manoeuvre schedule per target id (V0.4). A target with no
                plan flies straight, which is what every scenario before V0.4
                described, so omitting this argument reproduces the earlier behaviour
                exactly.

        Raises:
            ValueError: On an empty target list, duplicate target IDs, or a
                non-positive timestep. These indicate a malformed scenario, which
                should fail at load time rather than produce a silently empty run.
            ManoeuvreError: On a plan for a target that does not exist, or a turn
                scheduled to begin at or after the end of the run. Both are typos
                rather than edge cases: the first does nothing at all, and the second
                describes a manoeuvre the run never reaches. Either would leave the
                author looking at a straight trajectory wondering why.
        """
        if not targets:
            raise ValueError("scenario must define at least one target")

        ids = [t.target_id for t in targets]
        duplicates = {i for i in ids if ids.count(i) > 1}
        if duplicates:
            raise ValueError(f"duplicate target ids in scenario: {sorted(duplicates)}")

        if dt_s <= 0.0:
            raise ValueError(f"dt_s must be strictly positive, got {dt_s!r}")
        if duration_s < 0.0:
            raise ValueError(f"duration_s must be non-negative, got {duration_s!r}")

        self._initial_targets = tuple(targets)
        self.dt_s = float(dt_s)
        self.duration_s = float(duration_s)
        self._transition = constant_velocity_transition(self.dt_s)
        self._plans = dict(plans or {})

        unknown = sorted(set(self._plans) - set(ids))
        if unknown:
            raise ManoeuvreError(f"manoeuvre plan for unknown target id(s): {unknown}")

        for target_id, plan in self._plans.items():
            for segment in plan.segments:
                if segment.start_s >= self.duration_s:
                    raise ManoeuvreError(
                        f"target {target_id}: turn scheduled at t = {segment.start_s} s "
                        f"but the run ends at {self.duration_s} s, so it never happens"
                    )

        # One transition matrix per distinct turn rate, built once. A run has at most a
        # handful of rates, and rebuilding a 4x4 matrix per target per step would be
        # the simulator's hot loop for no reason.
        self._transitions: dict[float, np.ndarray] = {0.0: self._transition}
        for plan in self._plans.values():
            for segment in plan.segments:
                self._transitions.setdefault(
                    segment.turn_rate_radps,
                    coordinated_turn_transition(self.dt_s, segment.turn_rate_radps),
                )

    @property
    def manoeuvres(self) -> dict[int, ManoeuvrePlan]:
        """The manoeuvre schedule, keyed by target id. Empty for a straight-line run."""
        return dict(self._plans)

    @property
    def has_manoeuvres(self) -> bool:
        """True when any target turns at some point in the run."""
        return any(not plan.is_straight for plan in self._plans.values())

    @property
    def step_count(self) -> int:
        """Number of timesteps the run will emit, including the initial state at t=0."""
        return int(round(self.duration_s / self.dt_s)) + 1

    def run(self) -> Iterator[WorldState]:
        """Yield the world state at each timestep, starting at t = 0.

        Simulation time is computed as ``step_index * dt_s`` rather than by
        accumulating ``t += dt_s``. Repeated addition of a value such as 0.1, which
        has no exact binary representation, accumulates rounding error that grows
        with run length — after 600 steps the drift is large enough to perturb the
        6-decimal output format and break the bit-identical reruns required by
        SYS-003. Multiplication introduces a single rounding, not six hundred.

        Each step is propagated with the turn rate in force at the step's *start*,
        which is the convention :class:`~mstt.sim.manoeuvre.TurnSegment` documents.
        """
        targets = self._initial_targets
        for step_index in range(self.step_count):
            t_s = step_index * self.dt_s
            yield WorldState(t_s=t_s, targets=targets)
            targets = tuple(self._advance(target, t_s) for target in targets)

    def _advance(self, target: Target, t_s: float) -> Target:
        """Advance one target over the step beginning at ``t_s``."""
        plan = self._plans.get(target.target_id)
        if plan is None:
            return target.advanced(self._transition)
        return target.advanced(self._transitions[plan.turn_rate_at(t_s)])
