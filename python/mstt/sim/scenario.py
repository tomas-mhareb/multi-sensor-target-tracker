"""Scenario configuration: loading, validation, and construction of a World.

Validation is deliberately strict. Unknown keys are rejected rather than ignored,
because a mistyped key in a lenient loader does not fail — it silently falls back
to a default. A scenario containing ``velocty_mps`` would produce a stationary
target, which is valid physics and therefore invisible at runtime. Failing at load
time turns a debugging session into an error message.
"""

from __future__ import annotations

import difflib
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from mstt.sensors.camera import CameraConfig, CameraSensor
from mstt.sensors.radar import RadarConfig, RadarSensor
from mstt.sim.manoeuvre import ManoeuvreError, ManoeuvrePlan, TurnSegment
from mstt.sim.target import Target
from mstt.sim.world import World

SensorConfig = RadarConfig | CameraConfig

SENSOR_BUILDERS = {"radar": RadarConfig, "camera": CameraConfig}
"""Maps a scenario's sensor ``type`` to its configuration class.

Adding a sensor means adding an entry here and a measurement model in the tracker,
not a new stage in the pipeline. See ADR-001.
"""


class ScenarioError(ValueError):
    """Raised when a scenario configuration is malformed.

    A distinct exception type so that callers — the CLI in particular — can report
    configuration problems as user errors with a clean message, rather than as an
    unhandled traceback that looks like a crash in the simulator.
    """


@dataclass(frozen=True)
class SimulationConfig:
    """Timing parameters for a scenario run."""

    duration_s: float
    timestep_s: float


@dataclass(frozen=True)
class Scenario:
    """A fully validated scenario, ready to be turned into a World and sensors."""

    name: str
    description: str
    simulation: SimulationConfig
    targets: tuple[Target, ...]
    sensors: tuple[SensorConfig, ...] = ()
    seed: int | None = None
    manoeuvres: tuple[tuple[int, ManoeuvrePlan], ...] = ()
    """Manoeuvre schedules as ``(target_id, plan)`` pairs (V0.4).

    Pairs rather than a tuple parallel to ``targets``, so the association is stated in
    the data instead of carried by index, and rather than a dict so the scenario stays
    immutable. Targets that fly straight are omitted entirely.
    """

    @classmethod
    def from_yaml(cls, path: Path | str) -> Scenario:
        """Load and validate a scenario from a YAML file."""
        path = Path(path)
        try:
            raw = yaml.safe_load(path.read_text())
        except FileNotFoundError as exc:
            raise ScenarioError(f"scenario file not found: {path}") from exc
        except yaml.YAMLError as exc:
            raise ScenarioError(f"{path}: invalid YAML: {exc}") from exc

        if not isinstance(raw, Mapping):
            raise ScenarioError(f"{path}: top level must be a mapping, got {_type_name(raw)}")

        return cls.from_mapping(raw, source=str(path))

    @classmethod
    def from_mapping(cls, raw: Mapping, source: str = "<config>") -> Scenario:
        """Validate an already-parsed mapping and build a Scenario.

        Separated from :meth:`from_yaml` so that validation can be unit-tested
        directly against in-memory dictionaries, without a temporary file per case.
        """
        _check_keys(
            raw,
            required={"name", "simulation", "targets"},
            optional={"description", "sensors", "seed"},
            context=source,
        )

        name = _require_str(raw, "name", source)
        description = str(raw.get("description", ""))

        sim_raw = raw["simulation"]
        if not isinstance(sim_raw, Mapping):
            raise ScenarioError(f"{source}: 'simulation' must be a mapping")
        _check_keys(
            sim_raw,
            required={"duration_s", "timestep_s"},
            optional=set(),
            context=f"{source}: simulation",
        )

        simulation = SimulationConfig(
            duration_s=_require_float(sim_raw, "duration_s", f"{source}: simulation"),
            timestep_s=_require_float(sim_raw, "timestep_s", f"{source}: simulation"),
        )
        if simulation.timestep_s <= 0.0:
            raise ScenarioError(
                f"{source}: simulation.timestep_s must be strictly positive, "
                f"got {simulation.timestep_s}"
            )
        if simulation.duration_s < 0.0:
            raise ScenarioError(
                f"{source}: simulation.duration_s must be non-negative, got {simulation.duration_s}"
            )

        targets_raw = raw["targets"]
        if not isinstance(targets_raw, list) or not targets_raw:
            raise ScenarioError(f"{source}: 'targets' must be a non-empty list")

        parsed_targets = [
            _parse_target(entry, f"{source}: targets[{i}]") for i, entry in enumerate(targets_raw)
        ]
        targets = tuple(target for target, _ in parsed_targets)
        manoeuvres = tuple(
            (target.target_id, plan)
            for target, plan in parsed_targets
            if plan is not None and not plan.is_straight
        )

        sensors = tuple(
            _parse_sensor(entry, f"{source}: sensors[{i}]")
            for i, entry in enumerate(raw.get("sensors", []) or [])
        )

        seed = raw.get("seed")
        if seed is not None and (isinstance(seed, bool) or not isinstance(seed, int)):
            raise ScenarioError(f"{source}: 'seed' must be an integer, got {seed!r}")

        # Randomness without a declared seed cannot satisfy SYS-003, and a silent
        # default would hide that. A scenario with sensors must state its seed.
        if sensors and seed is None:
            raise ScenarioError(
                f"{source}: 'seed' is required when 'sensors' are defined, so that "
                f"runs are reproducible"
            )

        return cls(
            name=name,
            description=description,
            simulation=simulation,
            targets=targets,
            sensors=sensors,
            seed=seed,
            manoeuvres=manoeuvres,
        )

    def build_world(self) -> World:
        """Construct the World this scenario describes."""
        return World(
            targets=list(self.targets),
            dt_s=self.simulation.timestep_s,
            duration_s=self.simulation.duration_s,
            plans=dict(self.manoeuvres),
        )

    def build_sensors(self) -> list[RadarSensor | CameraSensor]:
        """Construct the scenario's sensors, each with an independent random stream.

        Streams are derived from the scenario seed with ``SeedSequence.spawn`` rather
        than by offsetting the seed by hand. Spawning guarantees the streams are
        statistically independent; seeds that merely differ by one can produce
        correlated sequences, which would couple one sensor's missed detections to
        another's and quietly invalidate any fusion result measured from the run.
        """
        if not self.sensors:
            return []

        streams = np.random.SeedSequence(self.seed).spawn(len(self.sensors))
        return [
            (RadarSensor if isinstance(config, RadarConfig) else CameraSensor)(
                config, np.random.default_rng(stream)
            )
            for config, stream in zip(self.sensors, streams, strict=True)
        ]


def _parse_target(entry: object, context: str) -> tuple[Target, ManoeuvrePlan]:
    if not isinstance(entry, Mapping):
        raise ScenarioError(f"{context}: must be a mapping, got {_type_name(entry)}")

    _check_keys(
        entry,
        required={"id", "position_m", "velocity_mps"},
        optional={"manoeuvres"},
        context=context,
    )

    target_id = entry["id"]
    if not isinstance(target_id, int) or isinstance(target_id, bool):
        raise ScenarioError(f"{context}: 'id' must be an integer, got {target_id!r}")

    target = Target.from_position_velocity(
        target_id=target_id,
        position_m=_require_pair(entry, "position_m", context),
        velocity_mps=_require_pair(entry, "velocity_mps", context),
    )
    return target, _parse_manoeuvres(entry.get("manoeuvres"), context)


def _parse_manoeuvres(raw: object, context: str) -> ManoeuvrePlan:
    """Validate a target's optional manoeuvre list (V0.4).

    Turn rates are authored in **degrees per second** and converted to radians here.
    Degrees in files a human writes, radians internally -- docs/conventions.md section
    3. A turn rate is one of the few quantities where that rule earns its keep: nobody
    has an intuition for 0.17 rad/s, and everybody has one for 10 deg/s.
    """
    if raw is None:
        return ManoeuvrePlan()
    if not isinstance(raw, list):
        raise ScenarioError(f"{context}: 'manoeuvres' must be a list, got {_type_name(raw)}")

    segments = []
    for index, entry in enumerate(raw):
        where = f"{context}: manoeuvres[{index}]"
        if not isinstance(entry, Mapping):
            raise ScenarioError(f"{where}: must be a mapping, got {_type_name(entry)}")
        _check_keys(
            entry,
            required={"start_s", "end_s", "turn_rate_degps"},
            optional=set(),
            context=where,
        )
        try:
            segments.append(
                TurnSegment(
                    start_s=_require_float(entry, "start_s", where),
                    end_s=_require_float(entry, "end_s", where),
                    turn_rate_radps=float(
                        np.radians(_require_float(entry, "turn_rate_degps", where))
                    ),
                )
            )
        except ManoeuvreError as exc:
            raise ScenarioError(f"{where}: {exc}") from exc

    try:
        return ManoeuvrePlan(tuple(segments))
    except ManoeuvreError as exc:
        raise ScenarioError(f"{context}: {exc}") from exc


def _parse_sensor(entry: object, context: str) -> SensorConfig:
    """Validate one sensor entry and build its configuration.

    Dispatch is on the ``type`` field, so an unrecognized sensor fails at load with
    the supported types listed, rather than being skipped and leaving a scenario that
    silently produces no measurements.
    """
    if not isinstance(entry, Mapping):
        raise ScenarioError(f"{context}: must be a mapping, got {_type_name(entry)}")
    if "type" not in entry:
        raise ScenarioError(f"{context}: missing required key: 'type'")

    sensor_type = entry["type"]
    if sensor_type not in SENSOR_BUILDERS:
        raise ScenarioError(
            f"{context}: unknown sensor type {sensor_type!r}; "
            f"supported types are {sorted(SENSOR_BUILDERS)}"
        )

    sensor_id = entry.get("id")
    if not isinstance(sensor_id, str) or not sensor_id.strip():
        raise ScenarioError(f"{context}: 'id' must be a non-empty string")

    common = {"id", "type", "position_m", "update_rate_hz", "detection_probability"}
    common |= {"false_alarm_rate_per_scan", "max_range_m"}
    try:
        if sensor_type == "radar":
            _check_keys(
                entry,
                required=common | {"range_noise_m", "bearing_noise_deg"},
                optional=set(),
                context=context,
            )
            return RadarConfig(
                sensor_id=sensor_id,
                position_m=_require_pair(entry, "position_m", context),
                update_rate_hz=_require_float(entry, "update_rate_hz", context),
                range_noise_m=_require_float(entry, "range_noise_m", context),
                bearing_noise_deg=_require_float(entry, "bearing_noise_deg", context),
                detection_probability=_require_float(entry, "detection_probability", context),
                false_alarm_rate_per_scan=_require_float(
                    entry, "false_alarm_rate_per_scan", context
                ),
                max_range_m=_require_float(entry, "max_range_m", context),
            )
        _check_keys(
            entry,
            required=common
            | {
                "boresight_deg",
                "focal_length_px",
                "principal_point_px",
                "image_width_px",
                "column_noise_px",
            },
            optional=set(),
            context=context,
        )
        return CameraConfig(
            sensor_id=sensor_id,
            position_m=_require_pair(entry, "position_m", context),
            boresight_deg=_require_float(entry, "boresight_deg", context),
            focal_length_px=_require_float(entry, "focal_length_px", context),
            principal_point_px=_require_float(entry, "principal_point_px", context),
            image_width_px=_require_float(entry, "image_width_px", context),
            update_rate_hz=_require_float(entry, "update_rate_hz", context),
            column_noise_px=_require_float(entry, "column_noise_px", context),
            detection_probability=_require_float(entry, "detection_probability", context),
            false_alarm_rate_per_scan=_require_float(entry, "false_alarm_rate_per_scan", context),
            max_range_m=_require_float(entry, "max_range_m", context),
        )
    except ValueError as exc:
        if isinstance(exc, ScenarioError):
            raise
        # The config classes enforce physical validity; re-raise as a configuration
        # error so the CLI reports it as a user mistake rather than a crash.
        raise ScenarioError(f"{context}: {exc}") from exc


def _check_keys(mapping: Mapping, required: set[str], optional: set[str], context: str) -> None:
    """Reject missing required keys and any key that is not recognized.

    Both problems are reported together rather than bailing on the first. A typo
    produces both at once -- the intended key is missing *and* the misspelling is
    unrecognized -- and reporting only the missing half sends the reader looking for
    an absent key while the misspelled one sits in plain view. For the same reason a
    close match is suggested where one exists, which turns detection into diagnosis.
    """
    present = set(mapping.keys())
    allowed = sorted(required | optional)

    missing = required - present
    unknown = present - required - optional
    if not missing and not unknown:
        return

    problems = []
    if missing:
        problems.append(f"missing required key(s): {sorted(missing)}")
    if unknown:
        described = []
        for key in sorted(unknown):
            close = difflib.get_close_matches(str(key), allowed, n=1, cutoff=0.7)
            hint = f" (did you mean {close[0]!r}?)" if close else ""
            described.append(f"{key!r}{hint}")
        problems.append("unknown key(s): " + ", ".join(described))

    raise ScenarioError(f"{context}: {'; '.join(problems)}; allowed keys are {allowed}")


def _require_str(mapping: Mapping, key: str, context: str) -> str:
    value = mapping[key]
    if not isinstance(value, str) or not value.strip():
        raise ScenarioError(f"{context}: '{key}' must be a non-empty string, got {value!r}")
    return value


def _require_float(mapping: Mapping, key: str, context: str) -> float:
    value = mapping[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ScenarioError(f"{context}: '{key}' must be a number, got {value!r}")
    return float(value)


def _require_pair(mapping: Mapping, key: str, context: str) -> tuple[float, float]:
    value = mapping[key]
    if not isinstance(value, Iterable) or isinstance(value, (str, bytes)):
        raise ScenarioError(f"{context}: '{key}' must be a list of two numbers, got {value!r}")

    items = list(value)
    if len(items) != 2:
        raise ScenarioError(f"{context}: '{key}' must have exactly 2 elements, got {len(items)}")
    for item in items:
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            raise ScenarioError(f"{context}: '{key}' elements must be numbers, got {item!r}")
    return float(items[0]), float(items[1])


def _type_name(value: object) -> str:
    return type(value).__name__
