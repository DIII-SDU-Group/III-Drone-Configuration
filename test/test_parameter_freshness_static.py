"""Static parameter-freshness test (docs/configuration-system.md, "Parameter freshness").

A node reads a parameter that the schema does not declare ``constant: true``
through the Configurator, or a derived view, each time it uses it. This test
scans the managed nodes of every III package in the workspace
(parameter_freshness_scan.py) and fails on a stored read of a runtime-editable
parameter that is not in KNOWN_VIOLATIONS, on a KNOWN_VIOLATIONS entry that no
longer occurs (remove it), and on an ``iii-parameter-cache:`` marker whose
change callback is missing or does not handle the parameter.

The scan lives here, beside the schema it checks against, and covers every
package from one place: the packages' own suites would each need the
Configuration schema and the same list.
"""

from pathlib import Path
import textwrap

import pytest

import parameter_freshness_scan as scan

WORKSPACE = scan.default_workspace()
SCHEMA = scan.default_schema()

# TODO(parameter-freshness): these stored reads of runtime-editable parameters
# predate the test. Each is listed with a suggested fix in
# docs/configuration-system.md, "Known violations"; the user decides per
# parameter (read fresh at use, rebuild on change with an iii-parameter-cache
# marker, or declare it constant). Remove an entry when its fix lands.
KNOWN_VIOLATIONS = {
    "src/III-Drone-Core/scripts/payload/charger_gripper_node/charger_gripper_node.py::battery_voltage_avg_filter_size_::/payload/charger_gripper/battery_voltage_avg_filter_size",
    "src/III-Drone-Core/scripts/payload/charger_gripper_node/charger_gripper_node.py::charging_power_avg_filter_size_::/payload/charger_gripper/charging_power_avg_filter_size",
    "src/III-Drone-Core/scripts/payload/charger_gripper_node/charger_gripper_node.py::gripper_command_serial_period_ms_::/payload/charger_gripper/gripper_command_serial_period_ms",
    "src/III-Drone-Core/src/control/maneuver/cable_aware_fly_to_position_maneuver_server.cpp::AdoptTerminalHold::/control/maneuver_controller/reached_position_euclidean_distance_threshold",
    "src/III-Drone-Core/src/control/maneuver/cable_aware_fly_to_position_maneuver_server.cpp::AdoptTerminalHold::/control/trajectory_generator/cable_aware_clearance_m",
    "src/III-Drone-Core/src/control/maneuver/cable_aware_fly_to_position_maneuver_server.cpp::terminal_hold_::/control/maneuver_controller/reached_position_euclidean_distance_threshold",
    "src/III-Drone-Core/src/control/maneuver/cable_aware_fly_to_position_maneuver_server.cpp::terminal_hold_::/control/trajectory_generator/cable_aware_clearance_m",
    "src/III-Drone-Core/src/control/maneuver/cable_landing_maneuver_server.cpp::Update::/control/maneuver_controller/hover_on_cable_default_yaw_rate",
    "src/III-Drone-Core/src/control/maneuver/cable_landing_maneuver_server.cpp::Update::/control/maneuver_controller/hover_on_cable_default_z_velocity",
    "src/III-Drone-Core/src/control/maneuver/cable_takeoff_maneuver_server.cpp::AdoptTerminalHold::/control/maneuver_controller/cable_takeoff_reached_pose_norm_threshold",
    "src/III-Drone-Core/src/control/maneuver/cable_takeoff_maneuver_server.cpp::terminal_hold_::/control/maneuver_controller/cable_takeoff_reached_pose_norm_threshold",
    "src/III-Drone-Core/src/control/maneuver/fly_to_object_maneuver_server.cpp::object_hover_ready_::/control/maneuver_controller/minimum_target_altitude",
    "src/III-Drone-Core/src/control/maneuver/fly_to_object_maneuver_server.cpp::object_tracking_session_::/control/maneuver_controller/controlled_cancel_max_deceleration_m_s2",
    "src/III-Drone-Core/src/control/maneuver/fly_to_object_maneuver_server.cpp::object_tracking_session_::/control/maneuver_controller/controlled_cancel_max_jerk_m_s3",
    "src/III-Drone-Core/src/control/maneuver/fly_to_object_maneuver_server.cpp::object_tracking_session_::/control/maneuver_controller/controlled_cancel_max_yaw_deceleration_rad_s2",
    "src/III-Drone-Core/src/control/maneuver/fly_to_object_maneuver_server.cpp::object_tracking_session_::/control/maneuver_controller/controlled_cancel_max_yaw_jerk_rad_s3",
    "src/III-Drone-Core/src/control/maneuver/fly_to_object_maneuver_server.cpp::object_tracking_session_::/control/maneuver_controller/controlled_cancel_settle_time_s",
    "src/III-Drone-Core/src/control/maneuver/fly_to_object_maneuver_server.cpp::object_tracking_session_::/control/maneuver_controller/controlled_cancel_velocity_threshold_m_s",
    "src/III-Drone-Core/src/control/maneuver/fly_to_object_maneuver_server.cpp::object_tracking_session_::/control/maneuver_controller/controlled_cancel_yaw_rate_threshold_rad_s",
    "src/III-Drone-Core/src/control/maneuver/follow_waypoint_path_maneuver_server.cpp::AdoptTerminalHold::/control/maneuver_controller/reached_position_euclidean_distance_threshold",
    "src/III-Drone-Core/src/control/maneuver/follow_waypoint_path_maneuver_server.cpp::active_constraints_::/control/trajectory_interpolator/interpolation_max_acceleration_m_s2",
    "src/III-Drone-Core/src/control/maneuver/follow_waypoint_path_maneuver_server.cpp::active_constraints_::/control/trajectory_interpolator/interpolation_max_jerk_m_s3",
    "src/III-Drone-Core/src/control/maneuver/follow_waypoint_path_maneuver_server.cpp::active_constraints_::/control/trajectory_interpolator/interpolation_max_velocity_m_s",
    "src/III-Drone-Core/src/control/maneuver/follow_waypoint_path_maneuver_server.cpp::terminal_hold_::/control/maneuver_controller/reached_position_euclidean_distance_threshold",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_loss_stop_trajectory_.emplace::/control/maneuver_controller/controlled_cancel_max_deceleration_m_s2",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_loss_stop_trajectory_.emplace::/control/maneuver_controller/controlled_cancel_max_jerk_m_s3",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_loss_stop_trajectory_.emplace::/control/maneuver_controller/controlled_cancel_max_yaw_deceleration_rad_s2",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_loss_stop_trajectory_.emplace::/control/maneuver_controller/controlled_cancel_max_yaw_jerk_rad_s3",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_loss_stop_trajectory_.emplace::/control/maneuver_controller/controlled_cancel_settle_time_s",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_loss_stop_trajectory_.emplace::/control/maneuver_controller/controlled_cancel_velocity_threshold_m_s",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_loss_stop_trajectory_.emplace::/control/maneuver_controller/controlled_cancel_yaw_rate_threshold_rad_s",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_safety_guard_.emplace::/control/maneuver_controller/controlled_cancel_max_jerk_m_s3",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_safety_guard_.emplace::/control/maneuver_controller/controlled_cancel_max_yaw_jerk_rad_s3",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_safety_guard_.emplace::/mission/reference_continuity_acceleration_tolerance_m_s2",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_safety_guard_.emplace::/mission/reference_continuity_position_tolerance_m",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_safety_guard_.emplace::/mission/reference_continuity_velocity_tolerance_m_s",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_safety_guard_.emplace::/mission/reference_continuity_yaw_acceleration_tolerance_rad_s2",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_safety_guard_.emplace::/mission/reference_continuity_yaw_rate_tolerance_rad_s",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_safety_guard_.emplace::/mission/reference_continuity_yaw_tolerance_rad",
    "src/III-Drone-Core/src/control/maneuver/maneuver_reference_client.cpp::reference_safety_guard_.emplace::/mission/reference_loss_timeout_ms",
    "src/III-Drone-Core/src/control/maneuver_controller_node/maneuver_controller_node.cpp::hover_by_object_maneuver_server_::/control/maneuver_controller/hover_by_object_max_euc_dist",
    "src/III-Drone-Core/src/control/trajectory_generator.cpp::use_state_feedback::/control/trajectory_generator/MPC_use_state_feedback",
    "src/III-Drone-Mission/src/behavior/condition_nodes/battery_recharge_condition_node.cpp::configured_::/inspection_demo/battery_check_retry_count",
    "src/III-Drone-Mission/src/behavior/condition_nodes/battery_recharge_condition_node.cpp::configured_::/inspection_demo/battery_check_retry_interval_s",
    "src/III-Drone-Mission/src/behavior/condition_nodes/battery_recharge_condition_node.cpp::configured_::/inspection_demo/battery_topic_timeout_s",
    "src/III-Drone-Mission/src/behavior/condition_nodes/battery_recharge_condition_node.cpp::configured_::/inspection_demo/battery_voltage_debounce_s",
    "src/III-Drone-Mission/src/behavior/condition_nodes/battery_recharge_condition_node.cpp::configured_::/inspection_demo/battery_voltage_threshold_v",
    "src/III-Drone-Mission/src/behavior/condition_nodes/battery_recharge_condition_node.cpp::configured_::/mission/bypass_battery_checks",
}

# Packages whose managed nodes the workspace scan must reach.
REQUIRED_PACKAGES = ("III-Drone-Core", "III-Drone-Mission", "III-Drone-Simulation", "III-Drone-Configuration")


###############################################################################
# The workspace
###############################################################################


@pytest.fixture(scope="module")
def workspace_scan():
    missing = [name for name in REQUIRED_PACKAGES if not (WORKSPACE / "src" / name).is_dir()]
    if missing:
        pytest.skip(f"not a III-Drone workspace checkout ({WORKSPACE}): missing {missing}")
    return scan.scan_workspace(WORKSPACE, SCHEMA)


def _describe(violations):
    return "\n".join(
        f"  {v.path}:{v.line}: {v.parameter} is stored ({v.kind} -> {v.target}, read at line {v.read_line})"
        for v in violations
    )


def test_no_new_stored_reads_of_runtime_editable_parameters(workspace_scan):
    new = [v for v in workspace_scan.violations if v.key not in KNOWN_VIOLATIONS]
    assert not new, (
        "A runtime-editable parameter is read once and kept. Read it through the "
        "Configurator (or a Configuration view) at each use, rebuild the object on "
        "change and mark the store with '// iii-parameter-cache: <parameter> rebuilt "
        "on change by <callback>', or declare the parameter 'constant: true' if it "
        "must not change at runtime (docs/configuration-system.md, 'Parameter "
        "freshness'):\n" + _describe(new)
    )


def test_known_violations_still_occur(workspace_scan):
    found = {v.key for v in workspace_scan.violations}
    stale = sorted(KNOWN_VIOLATIONS - found)
    assert not stale, (
        "These KNOWN_VIOLATIONS no longer occur; remove them from the list (and from "
        "the table in docs/configuration-system.md):\n  " + "\n  ".join(stale)
    )


def test_cache_markers_name_a_change_callback_that_handles_the_parameter(workspace_scan):
    assert not workspace_scan.marker_problems, "\n".join(
        f"  {p.path}:{p.line}: {p.message}" for p in workspace_scan.marker_problems
    )


def test_scan_reaches_the_managed_nodes(workspace_scan):
    # Guards against a scan that silently stops seeing the code.
    assert workspace_scan.reads_found > 300
    assert len(workspace_scan.allowed_constant) > 50
    paths = {v.path for v in workspace_scan.allowed_constant}
    assert any("charger_gripper_node.py" in p for p in paths)
    assert any("maneuver_scheduler.cpp" in p for p in paths)


def test_charger_gripper_status_timer_period_is_a_constant_read():
    schema = scan.load_schema(SCHEMA)
    assert schema["/payload/charger_gripper/status_timer_period_ms"].constant


###############################################################################
# The scanner on fixtures
###############################################################################


FIXTURE_SCHEMA = textwrap.dedent("""
    fake:
      gain: {type: float, value: 1.0}
      frame: {type: string, value: base, constant: true}
      period_ms: {type: int, value: 100}
      limit: {type: float, value: 2.0}
      static_value: {type: float, value: 3.0}
      fresh: {type: float, value: 4.0}
      q: {type: float, value: 0.1}
      threshold: {type: float, value: 0.5}
      wrapped: {type: float, value: 0.5}
      marked: {type: float, value: 0.5}
      unhandled: {type: float, value: 0.5}
      group:
        a: {type: float, value: 1.0}
        b: {type: float, value: 1.0}
""")

FIXTURE_CPP = textwrap.dedent("""
    #include <iii_drone_configuration/configurator.hpp>

    namespace {
    constexpr char kGain[] = "/fake/gain";
    const std::string kGroupPrefix = "/fake/group/";

    double getDouble(const Configuration::SharedPtr & configuration, const std::string & name)
    {
        return configuration->GetParameter(name).as_double();
    }
    }  // namespace

    void FakeNode::configure()
    {
        configurator_ = std::make_shared<Configurator<rclcpp::Node>>(
            this, "fake", [this](const rclcpp::Parameter & p) { OnParameterChange(p); });
        gain_ = configurator_->GetParameter(kGain).as_double();
        frame_ = configurator_->GetParameter("/fake/frame").as_string();
        const int period = configurator_->GetParameter("/fake/period_ms").as_int();
        timer_ = create_wall_timer(std::chrono::milliseconds(period), [this]() { tick(); });
        helper_ = std::make_shared<Helper>(node_, configurator_->GetParameter("/fake/limit").as_double());
        static double cached = configurator_->GetParameter("/fake/static_value").as_double();
        group_a_ = configurator_->GetParameter(kGroupPrefix + "a").as_double();
        build();
    }

    void FakeNode::tick()
    {
        const double fresh = configurator_->GetParameter("/fake/fresh").as_double();
        estimate_ += configurator_->GetParameter("/fake/q").as_double();
        if (x_ > configurator_->GetParameter("/fake/threshold").as_double()) {
            publish(fresh);
        }
        const double local_wrapped = getDouble(configuration_, "/fake/wrapped");
        wrapped_member_ = getDouble(configuration_, "/fake/wrapped");
        distance_ = position_.norm() / configurator_->GetParameter("/fake/fresh").as_double();
        unhandled_ = configurator_->GetParameter("/fake/unhandled").as_double();  // iii-parameter-cache: /fake/unhandled rebuilt on change by OnParameterChange
    }

    // iii-parameter-cache: /fake/marked rebuilt on change by OnParameterChange
    void FakeNode::build() { marked_ = configurator_->GetParameter("/fake/marked").as_double(); }

    void FakeNode::OnParameterChange(const rclcpp::Parameter & parameter)
    {
        if (parameter.get_name() == "/fake/marked") {
            build();
        }
    }
""")

FIXTURE_PY = textwrap.dedent("""
    PERIOD = "/fake/period_ms"

    class FakePy:
        def __init__(self):
            self.cfg = Configurator(self)
            self.period_ = self.cfg.get_parameter(PERIOD).value
            self.frame_ = self.cfg.get_parameter("/fake/frame").value
            limit = self.cfg.get_parameter("/fake/limit").value
            self.timer_ = self.create_timer(limit / 1000.0, self.tick)
            self.group_ = [self.cfg.get_parameter(f"/fake/group/{name}").value for name in ("a", "b")]

        def tick(self):
            fresh = self.cfg.get_parameter("/fake/fresh").value
            self.total_ += self.cfg.get_parameter("/fake/q").value
            if fresh > self.cfg.get_parameter("/fake/threshold").value:
                self.flag_ = self.position_ > fresh
""")


@pytest.fixture
def fixture_scan(tmp_path):
    package = tmp_path / "src" / "III-Drone-Fake"
    (package / "src").mkdir(parents=True)
    (package / "scripts").mkdir()
    (package / "src" / "fake_node.cpp").write_text(FIXTURE_CPP)
    (package / "scripts" / "fake_node.py").write_text(FIXTURE_PY)
    # Tests are not scanned.
    (package / "test").mkdir()
    (package / "test" / "fake_test.cpp").write_text("void t() { x_ = c_->GetParameter(\"/fake/gain\").as_double(); }\n")
    schema = tmp_path / "schema.yaml"
    schema.write_text(FIXTURE_SCHEMA)
    return scan.scan_workspace(tmp_path, schema)


def _found(result):
    return {(Path(v.path).name, v.target, v.parameter) for v in result.violations}


def test_scanner_reports_each_way_a_runtime_value_is_kept(fixture_scan):
    found = _found(fixture_scan)
    expected = {
        ("fake_node.cpp", "gain_", "/fake/gain"),  # member, name through a constant
        ("fake_node.cpp", "timer_", "/fake/period_ms"),  # timer period through a local
        ("fake_node.cpp", "helper_", "/fake/limit"),  # long-lived helper object
        ("fake_node.cpp", "cached", "/fake/static_value"),  # function-local static
        ("fake_node.cpp", "group_a_", "/fake/group/a"),  # name concatenation
        ("fake_node.cpp", "wrapped_member_", "/fake/wrapped"),  # helper wrapper
        ("fake_node.py", "period_", "/fake/period_ms"),
        ("fake_node.py", "timer_", "/fake/limit"),
        ("fake_node.py", "group_", "/fake/group/*"),
    }
    assert expected <= found, sorted(found)


def test_scanner_allows_constants_fresh_reads_and_computations(fixture_scan):
    found = _found(fixture_scan)
    for parameter in ("/fake/frame", "/fake/fresh", "/fake/q", "/fake/threshold"):
        assert not any(p == parameter for _, _, p in found), (parameter, sorted(found))
    assert ("fake_node.cpp", "local_wrapped", "/fake/wrapped") not in found
    assert not any(path == "fake_test.cpp" for path, _, _ in found)
    allowed = {(Path(v.path).name, v.parameter) for v in fixture_scan.allowed_constant}
    assert ("fake_node.cpp", "/fake/frame") in allowed
    assert ("fake_node.py", "/fake/frame") in allowed


def test_scanner_accepts_a_marker_with_a_handling_change_callback(fixture_scan):
    marked = {(v.target, v.parameter) for v in fixture_scan.allowed_marker}
    assert ("marked_", "/fake/marked") in marked
    assert not any(v.parameter == "/fake/marked" for v in fixture_scan.violations)


def test_scanner_rejects_a_marker_whose_callback_ignores_the_parameter(fixture_scan):
    assert any(v.parameter == "/fake/unhandled" for v in fixture_scan.violations)
    problems = [p.message for p in fixture_scan.marker_problems]
    assert any("does not handle /fake/unhandled" in message for message in problems), problems
