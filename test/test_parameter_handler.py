import os
from pathlib import Path

import pytest
import yaml

from iii_drone_configuration._native import NativeConfiguratorCore
from iii_drone_configuration.parameter_handler import ParameterHandler, coerce_to_schema_type

from conftest import TEST_SCHEMA_FILE


def _workspace_root() -> Path:
    return Path(__file__).resolve().parents[3]


def _production_schema_file() -> Path:
    configured = os.environ.get("III_DRONE_PRODUCTION_SCHEMA_FILE")
    if configured:
        return Path(configured)
    return _workspace_root() / "src" / "III-Drone-Configuration" / "config" / "parameters" / "parameter_manifest.yaml"


def _production_ros_params_file(env_var_name: str, fallback_name: str) -> Path:
    configured = os.environ.get(env_var_name)
    if configured:
        return Path(configured)
    return _workspace_root() / "src" / "III-Drone-Configuration" / "config" / fallback_name


def test_parameter_handler_loads_and_validates_from_file():
    handler = ParameterHandler.from_parameter_file(str(TEST_SCHEMA_FILE))

    assert handler.get_param_value("/control/mode") == "auto"
    assert handler.get_param("/control/gains/p")["value"] == pytest.approx(1.5)
    assert "/perception/pl_mapper/weights" in handler.get_all_params()


def test_parameter_handler_can_set_and_tracks_changes():
    handler = ParameterHandler.from_parameter_file(str(TEST_SCHEMA_FILE))

    handler.set_param("/control/gains/p", "2.5", parameter_initialized=True)
    assert handler.get_param_value("/control/gains/p") == pytest.approx(2.5)
    assert handler.any_params_changed

    handler.reset_changed_parameters(["/control/gains/p"])
    handler.set_param("/control/gains/p", 3.0, parameter_initialized=True)
    assert not handler.any_params_changed


def test_parameter_handler_rejects_invalid_expression_and_constant_updates():
    handler = ParameterHandler.from_parameter_file(str(TEST_SCHEMA_FILE))

    with pytest.raises(Exception):
        handler.can_set_param("/control/gains/i", 4.0)

    with pytest.raises(AttributeError):
        handler.can_set_param("/control/immutable_name", "beta")


def test_parameter_handler_accepts_negative_numeric_bounds(tmp_path):
    schema_path = tmp_path / "negative_bounds.yaml"
    schema_path.write_text(
        """
control:
  yaw_rate:
    type: float
    value: 0.0
    min: -3.1415
    max: 3.1415
"""
    )

    handler = ParameterHandler.from_parameter_file(str(schema_path))
    assert handler.get_param_value("/control/yaw_rate") == pytest.approx(0.0)


def test_parameter_handler_loads_from_yaml_string_and_serializes():
    raw_yaml = TEST_SCHEMA_FILE.read_text()
    handler = ParameterHandler.from_raw_yaml_string(raw_yaml)

    serialized = handler.get_parameters_yaml_string()
    assert "/control/gains/p" in serialized
    assert handler.cast_param_value("/control/enabled", "false") is False
    assert handler._evaluate_expression("/control/gains/p + /control/gains/i", handler.params_dict) == pytest.approx(1.8)


def test_parameter_handler_save_and_reload(tmp_path):
    handler = ParameterHandler.from_parameter_file(str(TEST_SCHEMA_FILE))
    handler.set_param("/control/mode", "manual", parameter_initialized=True)

    out_file = tmp_path / "saved.yaml"
    handler.save_parameters(str(out_file), overwrite=True)

    reloaded = ParameterHandler.from_parameter_file(str(out_file))
    assert reloaded.get_param_value("/control/mode") == "manual"


def test_production_schema_file_loads_via_parameter_handler():
    core = NativeConfiguratorCore(str(_production_schema_file()))

    managed_names = set(core.schema_parameter_names())
    assert "/control/maneuver_controller/landed_altitude_threshold" in managed_names
    assert "/payload/charger_gripper/gripper_command_interface" in managed_names


def test_production_schema_defaults_validate():
    core = NativeConfiguratorCore(str(_production_schema_file()))
    candidates = {}
    for name in core.schema_parameter_names():
        entry = core.get_schema_entry(name)
        candidates[name] = {"type": entry["parameter_type"], "value": entry["default_value"]}

    core.validate_parameter_map(candidates, True)


@pytest.mark.parametrize(
    ("env_var_name", "fallback_name"),
    [
        ("III_DRONE_PRODUCTION_ROS_PARAMS_REAL_FILE", "parameter_sets/real/tracked/default.yaml"),
        ("III_DRONE_PRODUCTION_ROS_PARAMS_SIM_FILE", "parameter_sets/sim/tracked/default.yaml"),
    ],
)
def test_production_ros_param_files_are_schema_compatible(env_var_name, fallback_name):
    production_schema_file = _production_schema_file()
    ros_params_file = _production_ros_params_file(env_var_name, fallback_name)

    core = NativeConfiguratorCore(str(production_schema_file))
    ros_params = yaml.safe_load(Path(ros_params_file).read_text())
    ros_parameters = ros_params["/**"]["ros__parameters"]

    for name, value in ros_parameters.items():
        schema_entry = core.get_schema_entry(name)
        assert schema_entry["name"] == name, f"Unexpected production ros param key: {name}"

        default_value = schema_entry["default_value"]
        if isinstance(default_value, bool):
            assert isinstance(value, bool)
        elif isinstance(default_value, int) and not isinstance(default_value, bool):
            assert isinstance(value, int) and not isinstance(value, bool)
        elif isinstance(default_value, float):
            assert isinstance(value, (int, float)) and not isinstance(value, bool)
        elif isinstance(default_value, str):
            assert isinstance(value, str)
            options = schema_entry.get("options", [])
            if options:
                assert value in options
        elif isinstance(default_value, list):
            assert isinstance(value, list)
            if default_value:
                sample = default_value[0]
                if isinstance(sample, bool):
                    assert all(isinstance(item, bool) for item in value)
                elif isinstance(sample, int) and not isinstance(sample, bool):
                    assert all(isinstance(item, int) and not isinstance(item, bool) for item in value)
                elif isinstance(sample, float):
                    assert all(isinstance(item, (int, float)) and not isinstance(item, bool) for item in value)
                elif isinstance(sample, str):
                    assert all(isinstance(item, str) for item in value)


TRACKED_PARAMETER_SETS = sorted(
    str(path.relative_to(_workspace_root() / "src" / "III-Drone-Configuration" / "config"))
    for path in (
        _workspace_root() / "src" / "III-Drone-Configuration" / "config" / "parameter_sets"
    ).glob("*/tracked/default.yaml")
)


def _core_reference_client_source() -> str:
    return (
        _workspace_root() / "src" / "III-Drone-Core" / "src" / "control" / "maneuver"
        / "maneuver_reference_client.cpp"
    ).read_text()


def test_every_tracked_parameter_set_is_checked_for_reference_continuity():
    assert "parameter_sets/real/tracked/default.yaml" in TRACKED_PARAMETER_SETS
    assert "parameter_sets/sim/tracked/default.yaml" in TRACKED_PARAMETER_SETS


@pytest.mark.parametrize("fallback_name", TRACKED_PARAMETER_SETS)
def test_planned_references_and_handovers_stay_inside_the_continuity_guard(fallback_name):
    """The reference-continuity guard catches discontinuities, not speed.

    Within a stream it predicts each sample from the previous one (constant
    acceleration) and allows the tolerance plus its jerk bound; at a handover
    it compares the successor's first planned velocity with the predecessor's
    (ManeuverReferenceSafetyGuard::observeHandoverBaseline). The absolute
    speed (real: 2.1 m/s against a 0.5 m/s tolerance) is not limited.
    """
    ros_params_file = _production_ros_params_file("UNUSED_PROFILE_PATH", fallback_name)
    parameters = yaml.safe_load(ros_params_file.read_text())["/**"]["ros__parameters"]

    planner_jerk = parameters["/control/trajectory_interpolator/interpolation_max_jerk_m_s3"]
    planner_acceleration = parameters["/control/trajectory_interpolator/interpolation_max_acceleration_m_s2"]
    planner_yaw_acceleration = parameters[
        "/control/trajectory_interpolator/interpolation_max_yaw_acceleration_rad_s2"
    ]
    stop_jerk = parameters["/control/maneuver_controller/controlled_cancel_max_jerk_m_s3"]
    control_period_s = parameters["/control/dt"]
    loss_timeout_s = parameters["/mission/reference_loss_timeout_ms"] / 1000.0
    position_tolerance = parameters["/mission/reference_continuity_position_tolerance_m"]
    velocity_tolerance = parameters["/mission/reference_continuity_velocity_tolerance_m_s"]
    acceleration_tolerance = parameters["/mission/reference_continuity_acceleration_tolerance_m_s2"]
    yaw_rate_tolerance = parameters["/mission/reference_continuity_yaw_rate_tolerance_rad_s"]

    # Core's guard allows the larger of the stop jerk and the planner jerk.
    source = _core_reference_client_source()
    config_body = source.split("ManeuverReferenceSafetyConfig ManeuverReferenceClient::referenceSafetyConfig() const {", 1)[1].split("\n}\n", 1)[0]
    assert "/control/trajectory_interpolator/interpolation_max_jerk_m_s3" in config_body
    assert "std::max(" in config_body
    guard_jerk = max(stop_jerk, planner_jerk)

    # In-stream: a planned reference deviates from the constant-acceleration
    # prediction by at most its jerk bound, for any delivery interval up to
    # the loss deadline.
    steps = 200
    for step in range(1, steps + 1):
        dt = loss_timeout_s * step / steps
        assert planner_jerk * dt ** 3 / 6.0 <= position_tolerance + guard_jerk * dt ** 3 / 6.0 + 1e-12
        assert planner_jerk * dt ** 2 / 2.0 <= velocity_tolerance + guard_jerk * dt ** 2 / 2.0 + 1e-12
        assert planner_jerk * dt <= acceleration_tolerance + guard_jerk * dt + 1e-12

    # Handover: a velocity-continuous successor starts from the predecessor's
    # reference; even one control period late, the velocity it carries
    # differs by at most the planner's acceleration over that period.
    assert planner_acceleration * control_period_s <= velocity_tolerance
    assert planner_yaw_acceleration * control_period_s <= yaw_rate_tolerance

    assert (
        parameters["/control/trajectory_interpolator/interpolation_avg_velocity_m_s"]
        <= parameters["/control/trajectory_interpolator/interpolation_max_velocity_m_s"]
    )


def test_sim_cable_clearance_includes_mapping_and_collision_margin():
    sim_parameters = yaml.safe_load(
        _production_ros_params_file(
            "UNUSED_SIM_PROFILE_PATH", "parameter_sets/sim/tracked/default.yaml"
        ).read_text()
    )["/**"]["ros__parameters"]
    real_parameters = yaml.safe_load(
        _production_ros_params_file(
            "UNUSED_REAL_PROFILE_PATH", "parameter_sets/real/tracked/default.yaml"
        ).read_text()
    )["/**"]["ros__parameters"]

    clearance_key = "/control/trajectory_generator/cable_aware_clearance_m"
    assert sim_parameters[clearance_key] >= 2.0
    # Real: at least the SIM-qualified clearance; 2.5 m from the 2026-12-04
    # parameter review (operator fly-tos near a live line).
    assert real_parameters[clearance_key] >= sim_parameters[clearance_key]
    assert real_parameters[clearance_key] == 2.5


def test_sim_inspection_direction_gate_covers_mapper_bias_without_weakening_real():
    sim_parameters = yaml.safe_load(
        _production_ros_params_file(
            "UNUSED_SIM_PROFILE_PATH", "parameter_sets/sim/tracked/default.yaml"
        ).read_text()
    )["/**"]["ros__parameters"]
    real_parameters = yaml.safe_load(
        _production_ros_params_file(
            "UNUSED_REAL_PROFILE_PATH", "parameter_sets/real/tracked/default.yaml"
        ).read_text()
    )["/**"]["ros__parameters"]

    mismatch_key = "/inspection_demo/max_pylon_powerline_direction_mismatch_rad"
    assert sim_parameters[mismatch_key] >= 1.2
    assert real_parameters[mismatch_key] == 0.35


def test_sim_mapper_fov_acceptance_matches_simulated_mmwave_sensor():
    sim_parameters = yaml.safe_load(
        _production_ros_params_file(
            "UNUSED_SIM_PROFILE_PATH", "parameter_sets/sim/tracked/default.yaml"
        ).read_text()
    )["/**"]["ros__parameters"]
    real_parameters = yaml.safe_load(
        _production_ros_params_file(
            "UNUSED_REAL_PROFILE_PATH", "parameter_sets/real/tracked/default.yaml"
        ).read_text()
    )["/**"]["ros__parameters"]

    view_cone_key = "/perception/pl_mapper/view_cone_slope"
    assert sim_parameters[view_cone_key] == pytest.approx(0.7)
    assert real_parameters[view_cone_key] == pytest.approx(0.7)


@pytest.mark.parametrize(
    ("fallback_name", "expected_grace_s"),
    [
        ("parameter_sets/real/tracked/default.yaml", 5.0),
        ("parameter_sets/sim/tracked/default.yaml", 5.0),
    ],
)
def test_fly_to_object_target_loss_grace_matches_profile(
    fallback_name, expected_grace_s
):
    parameters = yaml.safe_load(
        _production_ros_params_file("UNUSED_PROFILE_PATH", fallback_name).read_text()
    )["/**"]["ros__parameters"]

    grace_s = parameters[
        "/control/maneuver_controller/fly_to_object_target_loss_grace_s"
    ]
    assert grace_s == pytest.approx(expected_grace_s)


def test_a_consistent_set_applies_regardless_of_its_order():
    # strict_view_cone_slope's minimum is view_cone_slope. A set that lowers
    # both is valid, but applying the strict slope first judged it against the
    # old (schema default) view slope and rejected the real parameter set.
    strict = "/perception/pl_mapper/strict_view_cone_slope"
    view = "/perception/pl_mapper/view_cone_slope"
    handler = ParameterHandler.from_parameter_file(str(_production_schema_file()))
    assert handler.get_param_value(view) > 0.75

    with pytest.raises(RuntimeError, match="below schema minimum"):
        handler.set_param(strict, 0.75, parameter_initialized=False, force_constant=True)

    handler.set_params({strict: 0.75, view: 0.7})

    assert handler.get_param_value(strict) == pytest.approx(0.75)
    assert handler.get_param_value(view) == pytest.approx(0.7)
    with pytest.raises(RuntimeError, match="below schema minimum"):
        handler.set_params({strict: 0.5})
    assert handler.get_param_value(strict) == pytest.approx(0.75)


@pytest.mark.parametrize(
    "schema_type, value, expected",
    [
        ("float", 3, 3.0),
        ("float", 3.25, 3.25),
        ("int", 3, 3),
        ("int", 3.0, 3),
        ("bool", False, False),
        ("string", "map", "map"),
        ("float_array", [1, 2.5], [1.0, 2.5]),
        ("int_array", [1, 2.0], [1, 2]),
        ("bool_array", [True, False], [True, False]),
        ("string_array", ["a"], ["a"]),
        ("float_array", [], []),
    ],
)
def test_coerce_to_schema_type_takes_the_schema_type(schema_type, value, expected):
    result = coerce_to_schema_type("/p", schema_type, value)

    assert result == expected
    assert type(result) is type(expected)
    if isinstance(expected, list):
        assert [type(item) for item in result] == [type(item) for item in expected]


@pytest.mark.parametrize(
    "schema_type, value",
    [
        ("float", "3.0"),
        ("float", True),
        ("float", float("nan")),
        ("int", 3.5),
        ("int", True),
        ("int", "3"),
        ("bool", 1),
        ("string", 3),
        ("float_array", [1, "2"]),
        ("int_array", [1.5]),
        ("float_array", 1.0),
        ("unknown", 1),
    ],
)
def test_coerce_to_schema_type_refuses_other_values(schema_type, value):
    with pytest.raises((TypeError, ValueError)):
        coerce_to_schema_type("/p", schema_type, value)
