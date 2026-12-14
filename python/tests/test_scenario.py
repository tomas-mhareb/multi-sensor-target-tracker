"""Tests for scenario configuration loading and validation.

Verifies SYS-001 (scenarios defined by external configuration).
"""

import math
from pathlib import Path

import pytest

from mstt.sim.scenario import Scenario, ScenarioError

REPO_ROOT = Path(__file__).resolve().parents[2]
SCENARIO_A = REPO_ROOT / "config" / "scenarios" / "A_single_cv.yaml"


def valid_mapping(**overrides):
    base = {
        "name": "unit_test",
        "description": "fixture",
        "simulation": {"duration_s": 10.0, "timestep_s": 0.1},
        "targets": [{"id": 1, "position_m": [0.0, 0.0], "velocity_mps": [8.0, 4.0]}],
    }
    base.update(overrides)
    return base


def test_shipped_scenario_a_loads():
    """The scenario file committed to the repository must be valid."""
    scenario = Scenario.from_yaml(SCENARIO_A)

    assert scenario.name == "A_single_cv"
    assert scenario.simulation.duration_s == 10.0 * 6
    assert scenario.simulation.timestep_s == 0.1
    assert len(scenario.targets) == 1
    assert scenario.targets[0].target_id == 1
    assert scenario.targets[0].vx_mps == 8.0


def test_scenario_a_reaches_the_expected_endpoint():
    """Ground truth for Scenario A ends at (480, 240), as its header comment states.

    A target starting at the origin at (8, 4) m/s for 60 s travels 480 m East and
    240 m North. This guards the documentation against silently going stale.
    """
    world = Scenario.from_yaml(SCENARIO_A).build_world()
    final = list(world.run())[-1]

    assert final.t_s == pytest.approx(60.0)
    assert final.targets[0].x_m == pytest.approx(480.0, abs=1e-6)
    assert final.targets[0].y_m == pytest.approx(240.0, abs=1e-6)


def test_build_world_uses_configured_timing():
    scenario = Scenario.from_mapping(valid_mapping())
    world = scenario.build_world()

    assert world.dt_s == 0.1
    assert world.duration_s == 10.0
    assert world.step_count == 101


def test_unknown_top_level_key_rejected():
    """Unknown keys are errors, not warnings, so typos cannot silently take defaults."""
    with pytest.raises(ScenarioError, match="unknown key"):
        Scenario.from_mapping(valid_mapping(durations=5))


def test_mistyped_target_key_rejected():
    """The motivating case: 'velocty_mps' must fail loudly, not yield a still target."""
    bad = valid_mapping(targets=[{"id": 1, "position_m": [0.0, 0.0], "velocty_mps": [8.0, 4.0]}])
    with pytest.raises(ScenarioError, match="velocty_mps"):
        Scenario.from_mapping(bad)


@pytest.mark.parametrize("missing", ["name", "simulation", "targets"])
def test_missing_required_key_rejected(missing):
    mapping = valid_mapping()
    del mapping[missing]
    with pytest.raises(ScenarioError, match="missing required key"):
        Scenario.from_mapping(mapping)


@pytest.mark.parametrize("bad_timestep", [0.0, -0.1])
def test_non_positive_timestep_rejected(bad_timestep):
    bad = valid_mapping(simulation={"duration_s": 10.0, "timestep_s": bad_timestep})
    with pytest.raises(ScenarioError, match="timestep_s must be strictly positive"):
        Scenario.from_mapping(bad)


def test_negative_duration_rejected():
    bad = valid_mapping(simulation={"duration_s": -1.0, "timestep_s": 0.1})
    with pytest.raises(ScenarioError, match="duration_s must be non-negative"):
        Scenario.from_mapping(bad)


def test_empty_target_list_rejected():
    with pytest.raises(ScenarioError, match="non-empty list"):
        Scenario.from_mapping(valid_mapping(targets=[]))


@pytest.mark.parametrize(
    "bad_position",
    [[0.0], [0.0, 1.0, 2.0], "0,0", [None, 1.0], [True, 1.0]],
)
def test_malformed_position_rejected(bad_position):
    """Including bool, which Python would otherwise silently accept as a number."""
    bad = valid_mapping(targets=[{"id": 1, "position_m": bad_position, "velocity_mps": [1.0, 1.0]}])
    with pytest.raises(ScenarioError):
        Scenario.from_mapping(bad)


def test_non_integer_target_id_rejected():
    bad = valid_mapping(
        targets=[{"id": "one", "position_m": [0.0, 0.0], "velocity_mps": [1.0, 1.0]}]
    )
    with pytest.raises(ScenarioError, match="'id' must be an integer"):
        Scenario.from_mapping(bad)


def test_missing_file_reports_cleanly(tmp_path):
    """A missing file is a user error and must not surface as a bare OSError."""
    with pytest.raises(ScenarioError, match="not found"):
        Scenario.from_yaml(tmp_path / "does_not_exist.yaml")


def test_invalid_yaml_reports_cleanly(tmp_path):
    path = tmp_path / "broken.yaml"
    path.write_text("name: [unclosed\n")
    with pytest.raises(ScenarioError, match="invalid YAML"):
        Scenario.from_yaml(path)


def test_scenario_c_has_ten_targets():
    """Verifies SYS-002 at the configuration level."""
    scenario = Scenario.from_yaml(REPO_ROOT / "config" / "scenarios" / "C_multi_target.yaml")

    assert len(scenario.targets) == 10
    assert {t.target_id for t in scenario.targets} == set(range(1, 11))


def test_scenario_d_targets_actually_cross():
    """The crossing scenario is worthless unless the paths genuinely coincide.

    Both targets must occupy the same point at t = 20 s. Asserting it here means a
    later edit to the scenario cannot silently remove the crossing that V0.5's
    data-association tests depend on.
    """
    world = Scenario.from_yaml(REPO_ROOT / "config" / "scenarios" / "D_crossing.yaml").build_world()
    states = list(world.run())

    at_crossing = next(s for s in states if abs(s.t_s - 20.0) < 1e-9)
    first, second = sorted(at_crossing.targets, key=lambda t: t.target_id)

    assert first.x_m == pytest.approx(second.x_m, abs=1e-6)
    assert first.y_m == pytest.approx(second.y_m, abs=1e-6)
    assert (first.x_m, first.y_m) == pytest.approx((0.0, 300.0), abs=1e-6)

    # Away from the crossing they must be well separated, or the scenario is not
    # testing a crossing so much as two targets flying in formation.
    start = states[0].targets
    assert abs(start[0].x_m - start[1].x_m) > 100.0


# ------------------------------------------------------- sensor configuration (V0.2)


def test_scenario_b_loads_its_radar():
    scenario = Scenario.from_yaml(REPO_ROOT / "config" / "scenarios" / "B_single_noisy.yaml")

    assert scenario.seed == 20260915
    assert len(scenario.sensors) == 1
    radar = scenario.sensors[0]
    assert radar.sensor_id == "radar_0"
    assert radar.range_noise_m == 2.0
    assert radar.bearing_noise_deg == 1.0
    assert radar.detection_probability == 0.95


def test_sensors_require_a_seed():
    """Randomness without a declared seed cannot satisfy SYS-003."""
    mapping = valid_mapping(
        sensors=[
            {
                "id": "radar_0",
                "type": "radar",
                "position_m": [0.0, 0.0],
                "update_rate_hz": 10.0,
                "range_noise_m": 2.0,
                "bearing_noise_deg": 1.0,
                "detection_probability": 0.95,
                "false_alarm_rate_per_scan": 0.5,
                "max_range_m": 5000.0,
            }
        ]
    )
    with pytest.raises(ScenarioError, match="'seed' is required"):
        Scenario.from_mapping(mapping)


def test_unknown_sensor_type_rejected():
    """An unrecognized sensor must fail loudly, not be skipped."""
    mapping = valid_mapping(seed=1, sensors=[{"id": "lidar_0", "type": "lidar"}])
    with pytest.raises(ScenarioError, match="unknown sensor type"):
        Scenario.from_mapping(mapping)


def test_physically_invalid_sensor_reported_as_a_configuration_error():
    """RadarConfig's validation must surface as a user error, not a crash."""
    mapping = valid_mapping(
        seed=1,
        sensors=[
            {
                "id": "radar_0",
                "type": "radar",
                "position_m": [0.0, 0.0],
                "update_rate_hz": 10.0,
                "range_noise_m": 2.0,
                "bearing_noise_deg": 1.0,
                "detection_probability": 1.5,
                "false_alarm_rate_per_scan": 0.5,
                "max_range_m": 5000.0,
            }
        ],
    )
    with pytest.raises(ScenarioError, match="detection_probability"):
        Scenario.from_mapping(mapping)


def test_scenario_b_target_never_passes_over_the_radar():
    """Bearing is undefined at zero range, so the trajectory must stay clear of it.

    Asserting the clearance means a later edit to the scenario cannot silently
    reintroduce the degenerate geometry.
    """
    import math

    scenario = Scenario.from_yaml(REPO_ROOT / "config" / "scenarios" / "B_single_noisy.yaml")
    radar_x, radar_y = scenario.sensors[0].position_m

    closest = min(
        math.hypot(t.x_m - radar_x, t.y_m - radar_y)
        for state in scenario.build_world().run()
        for t in state.targets
    )

    assert closest > 100.0, f"target approaches within {closest:.1f} m of the radar"


# --------------------------------------------------- manoeuvre schema (V0.4)


def minimal_scenario(**overrides):
    """A one-target scenario with no sensors, so a seed is not required."""
    scenario = {
        "name": "T",
        "simulation": {"duration_s": 60.0, "timestep_s": 0.1},
        "targets": [{"id": 1, "position_m": [0.0, 0.0], "velocity_mps": [10.0, 0.0]}],
    }
    scenario.update(overrides)
    return scenario


def with_manoeuvres(manoeuvres):
    scenario = minimal_scenario()
    scenario["targets"][0]["manoeuvres"] = manoeuvres
    return scenario


def test_a_target_without_manoeuvres_has_no_schedule():
    """V0.4 is additive: a scenario written before it parses exactly as it did."""
    scenario = Scenario.from_mapping(minimal_scenario())

    assert scenario.manoeuvres == ()
    assert not scenario.build_world().has_manoeuvres


def test_manoeuvres_are_parsed_and_paired_with_their_target():
    scenario = Scenario.from_mapping(
        with_manoeuvres([{"start_s": 15.0, "end_s": 24.0, "turn_rate_degps": -10.0}])
    )

    assert len(scenario.manoeuvres) == 1
    target_id, plan = scenario.manoeuvres[0]
    assert target_id == 1
    assert len(plan.segments) == 1
    assert plan.segments[0].start_s == 15.0
    assert plan.segments[0].end_s == 24.0


def test_turn_rates_are_authored_in_degrees_and_stored_in_radians():
    """docs/conventions.md section 3: degrees in files a human writes, radians
    internally. A turn rate is where that rule earns its keep -- nobody has an
    intuition for 0.17 rad/s, and everybody has one for 10 deg/s.
    """
    scenario = Scenario.from_mapping(
        with_manoeuvres([{"start_s": 1.0, "end_s": 2.0, "turn_rate_degps": 90.0}])
    )

    _, plan = scenario.manoeuvres[0]
    assert plan.segments[0].turn_rate_radps == pytest.approx(math.pi / 2.0)


def test_an_empty_manoeuvre_list_is_not_recorded_as_a_schedule():
    """`manoeuvres: []` must be indistinguishable from omitting the key, so the same
    trajectory comes out either way (SYS-003)."""
    scenario = Scenario.from_mapping(with_manoeuvres([]))

    assert scenario.manoeuvres == ()


def test_an_unknown_key_inside_a_manoeuvre_is_rejected():
    """The same strictness as everywhere else. `turn_rate_dps` would otherwise be
    ignored and the required key reported missing a line later, or worse, defaulted.
    """
    with pytest.raises(ScenarioError, match="manoeuvres\\[0\\]"):
        Scenario.from_mapping(
            with_manoeuvres(
                [{"start_s": 1.0, "end_s": 2.0, "turn_rate_degps": 10.0, "radius_m": 50.0}]
            )
        )


@pytest.mark.parametrize("missing", ["start_s", "end_s", "turn_rate_degps"])
def test_a_manoeuvre_missing_a_required_key_is_rejected(missing):
    entry = {"start_s": 1.0, "end_s": 2.0, "turn_rate_degps": 10.0}
    del entry[missing]

    with pytest.raises(ScenarioError, match=missing):
        Scenario.from_mapping(with_manoeuvres([entry]))


def test_a_manoeuvre_that_is_not_a_list_is_rejected():
    with pytest.raises(ScenarioError, match="must be a list"):
        Scenario.from_mapping(
            with_manoeuvres({"start_s": 1.0, "end_s": 2.0, "turn_rate_degps": 10.0})
        )


def test_a_backwards_manoeuvre_interval_is_reported_as_a_scenario_error():
    """ManoeuvreError is translated to ScenarioError at the boundary, so the CLI
    reports a configuration problem rather than an unhandled traceback."""
    with pytest.raises(ScenarioError, match="end_s > start_s"):
        Scenario.from_mapping(
            with_manoeuvres([{"start_s": 20.0, "end_s": 10.0, "turn_rate_degps": 10.0}])
        )


def test_overlapping_manoeuvres_are_reported_as_a_scenario_error():
    with pytest.raises(ScenarioError, match="overlap"):
        Scenario.from_mapping(
            with_manoeuvres(
                [
                    {"start_s": 10.0, "end_s": 25.0, "turn_rate_degps": 10.0},
                    {"start_s": 20.0, "end_s": 30.0, "turn_rate_degps": -10.0},
                ]
            )
        )


def test_build_world_carries_the_schedule_through():
    scenario = Scenario.from_mapping(
        with_manoeuvres([{"start_s": 10.0, "end_s": 19.0, "turn_rate_degps": 10.0}])
    )

    world = scenario.build_world()

    assert world.has_manoeuvres
    assert world.manoeuvres[1].turn_rate_at(15.0) == pytest.approx(math.radians(10.0))
    assert world.manoeuvres[1].turn_rate_at(5.0) == 0.0


# ------------------------------------------------------- scenario H (V0.4)


def scenario_h():
    return Scenario.from_yaml(REPO_ROOT / "config" / "scenarios" / "H_manoeuvring.yaml")


def h_trajectory():
    return [t for state in scenario_h().build_world().run() for t in state.targets]


def test_scenario_h_schedules_two_opposing_ninety_degree_turns():
    """Reads back what the file's comment block claims.

    Four events, not one: a single turn would measure the response to a manoeuvre
    onset and nothing else, while two opposing turns also exercise recovery, and a
    bias that cancelled over one turn would not cancel over two.
    """
    scenario = scenario_h()

    assert len(scenario.manoeuvres) == 1
    _, plan = scenario.manoeuvres[0]
    assert len(plan.segments) == 2

    first, second = sorted(plan.segments, key=lambda s: s.start_s)
    assert math.degrees(first.turn_rate_radps * first.duration_s) == pytest.approx(-90.0)
    assert math.degrees(second.turn_rate_radps * second.duration_s) == pytest.approx(90.0)
    # Opposing, so the heading returns to where it started.
    assert plan.total_turn_rad() == pytest.approx(0.0, abs=1e-12)


def test_scenario_h_returns_to_its_original_heading():
    trajectory = h_trajectory()

    assert math.degrees(trajectory[-1].heading_rad) == pytest.approx(
        math.degrees(trajectory[0].heading_rad), abs=1e-6
    )


def test_scenario_h_holds_a_constant_speed():
    """A coordinated turn rotates the velocity without changing its length, so the
    manoeuvre is a pure lateral acceleration. If speed drifted, the 1.56 m/s^2 the
    scenario advertises would be wrong and so would the process noise derived from it.
    """
    speeds = [t.speed_mps for t in h_trajectory()]

    assert max(speeds) - min(speeds) < 1e-5
    assert speeds[0] == pytest.approx(math.hypot(8.0, 4.0))


def test_scenario_h_lateral_acceleration_is_what_the_file_claims():
    """v * w, the quantity the process noise has to account for."""
    _, plan = scenario_h().manoeuvres[0]
    speed_mps = h_trajectory()[0].speed_mps
    turn_rate_radps = abs(plan.segments[0].turn_rate_radps)

    assert speed_mps * turn_rate_radps == pytest.approx(1.56, abs=0.01)


def test_scenario_h_stays_in_a_usable_band_around_the_radar():
    """Geometry was chosen before the scenario was written, and is pinned here.

    Too close and bearing becomes ill-conditioned while the cross-range error
    collapses; beyond maximum range the target is simply not detected. Either would
    confound the manoeuvre response with a geometry change, which is the one thing
    this scenario must not do.
    """
    scenario = scenario_h()
    radar_x, radar_y = scenario.sensors[0].position_m
    ranges = [math.hypot(t.x_m - radar_x, t.y_m - radar_y) for t in h_trajectory()]

    assert min(ranges) > 100.0, f"target approaches within {min(ranges):.1f} m of the radar"
    assert max(ranges) < scenario.sensors[0].max_range_m


def test_scenario_h_has_no_clutter_so_the_v0_3_tracker_can_score_it():
    """Data association arrives at V0.5. Clutter here would measure the missing
    association rather than the filter -- the same reasoning as scenario G.
    """
    assert scenario_h().sensors[0].false_alarm_rate_per_scan == 0.0


def test_scenario_h_matches_scenario_g_except_for_the_turns():
    """The comparison V0.4 rests on. If the two scenarios differed in start position,
    speed, sensor, seed or duration, any change in the measured error could be
    attributed to that difference instead of to the manoeuvre.
    """
    g = Scenario.from_yaml(REPO_ROOT / "config" / "scenarios" / "G_single_clean.yaml")
    h = scenario_h()

    assert h.seed == g.seed
    assert h.simulation == g.simulation
    assert h.targets[0].state.tolist() == g.targets[0].state.tolist()
    assert h.sensors[0] == g.sensors[0]
    assert g.manoeuvres == () and h.manoeuvres != ()


# --- Camera sensors (V0.9) ----------------------------------------------------------

CAMERA_ENTRY = {
    "id": "camera_0",
    "type": "camera",
    "position_m": [-500.0, -50.0],
    "boresight_deg": 55.0,
    "focal_length_px": 800.0,
    "principal_point_px": 640.0,
    "image_width_px": 1280.0,
    "update_rate_hz": 10.0,
    "column_noise_px": 1.5,
    "detection_probability": 0.95,
    "false_alarm_rate_per_scan": 0.0,
    "max_range_m": 1000.0,
}


def test_a_camera_is_parsed_with_its_boresight_in_radians():
    scenario = Scenario.from_mapping(valid_mapping(seed=1, sensors=[CAMERA_ENTRY]))
    (camera,) = scenario.sensors
    assert camera.sensor_id == "camera_0"
    assert camera.boresight_rad == pytest.approx(math.radians(55.0))
    assert camera.image_width_px == 1280.0
    (sensor,) = scenario.build_sensors()
    assert sensor.SENSOR_TYPE == "camera"


def test_a_radar_key_on_a_camera_is_rejected():
    entry = {**CAMERA_ENTRY, "range_noise_m": 2.0}
    with pytest.raises(ScenarioError, match="range_noise_m"):
        Scenario.from_mapping(valid_mapping(seed=1, sensors=[entry]))


def test_a_camera_missing_its_intrinsics_is_rejected():
    entry = {k: v for k, v in CAMERA_ENTRY.items() if k != "focal_length_px"}
    with pytest.raises(ScenarioError, match="focal_length_px"):
        Scenario.from_mapping(valid_mapping(seed=1, sensors=[entry]))


def test_an_impossible_camera_is_a_configuration_error():
    entry = {**CAMERA_ENTRY, "principal_point_px": 2000.0}
    with pytest.raises(ScenarioError, match="principal_point_px"):
        Scenario.from_mapping(valid_mapping(seed=1, sensors=[entry]))


def test_scenario_i_keeps_its_target_in_view_at_a_wide_crossing_angle():
    """The geometry claims in I_radar_camera.yaml, checked along the whole path.

    The first draft of the scenario was checked only at its start, and its crossing
    angle fell to 5.6 degrees by the end. This pins the corrected claims.
    """
    scenario = Scenario.from_yaml(REPO_ROOT / "config" / "scenarios" / "I_radar_camera.yaml")
    radar, camera = scenario.sensors
    crossing, alphas = [], []
    for state in scenario.build_world().run():
        (target,) = state.targets
        to_radar = math.atan2(target.y_m - radar.position_m[1], target.x_m - radar.position_m[0])
        to_camera = math.atan2(target.y_m - camera.position_m[1], target.x_m - camera.position_m[0])
        crossing.append(abs((math.degrees(to_radar - to_camera) + 90.0) % 180.0 - 90.0))
        alphas.append(math.degrees(math.remainder(to_camera - camera.boresight_rad, math.tau)))
    half_fov = math.degrees(math.atan(640.0 / 800.0))
    assert min(crossing) > 39.0
    assert max(abs(a) for a in alphas) < half_fov - 20.0
    assert min(alphas) < -10.0 and max(alphas) > 10.0  # it crosses the image
