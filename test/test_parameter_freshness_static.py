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

# Stored reads of runtime-editable parameters the test accepts. Empty: every
# one found when the test was introduced was fixed (docs/configuration-system.md,
# "Known violations"). The list only shrinks; a new stored read is fixed, not
# listed.
KNOWN_VIOLATIONS: set = set()

# Packages whose managed nodes the workspace scan must reach.
REQUIRED_PACKAGES = ("III-Drone-Core", "III-Drone-Mission", "III-Drone-Simulation", "III-Drone-Configuration")


###############################################################################
# The workspace
###############################################################################


@pytest.fixture(scope="module")
def workspace_scan():
    # An uninitialized submodule is an empty folder: a package needs its package.xml.
    missing = [name for name in REQUIRED_PACKAGES if not (WORKSPACE / "src" / name / "package.xml").is_file()]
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
    # The charger/gripper driver (src/magnetic-charger-gripper-ros2): plain ROS parameters.
    assert any(p.endswith("magnetic_charger_gripper/magnetic_charger_gripper/node.py") for p in paths)
    assert any("maneuver_scheduler.cpp" in p for p in paths)


def test_charger_gripper_boot_only_parameters_are_constant():
    schema = scan.load_schema(SCHEMA)
    for name in (
        "status_timer_period_ms",  # the status poll timer, built at configure
        "gripper_command_serial_period_ms",  # the serial gripper-command timer
        "battery_voltage_avg_filter_size",  # moving-average windows
        "charging_power_avg_filter_size",
    ):
        assert schema[f"/payload/charger_gripper/{name}"].constant, name


def test_reference_loss_stop_is_an_accepted_per_event_snapshot(workspace_scan):
    snapshots = {
        (Path(v.path).name, v.target, v.parameter) for v in workspace_scan.allowed_snapshot
    }
    for limit in (
        "max_deceleration_m_s2", "max_jerk_m_s3", "max_yaw_deceleration_rad_s2",
        "max_yaw_jerk_rad_s3", "settle_time_s", "velocity_threshold_m_s",
        "yaw_rate_threshold_rad_s",
    ):
        assert (
            "maneuver_reference_client.cpp",
            "reference_loss_stop_trajectory_.emplace",
            f"/control/maneuver_controller/controlled_cancel_{limit}",
        ) in snapshots, sorted(snapshots)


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


###############################################################################
# Per-event snapshot markers on fixtures
###############################################################################


SNAPSHOT_SCHEMA = textwrap.dedent("""
    snap:
      stop:
        deceleration: {type: float, value: 1.0}
        jerk: {type: float, value: 1.0}
      same_line: {type: float, value: 1.0}
      no_reason: {type: float, value: 1.0}
      unknown_name: {type: float, value: 1.0}
      detached: {type: float, value: 1.0}
      other: {type: float, value: 1.0}
      python: {type: float, value: 1.0}
""")

SNAPSHOT_CPP = textwrap.dedent("""
    void SnapNode::beginStop()
    {
        StopLimits limits;
        limits.deceleration = configurator_->GetParameter("/snap/stop/deceleration").as_double();
        limits.jerk = configurator_->GetParameter("/snap/stop/jerk").as_double();
        // A stop is planned once, when it begins.
        // iii-parameter-snapshot: /snap/stop/* planned when the stop begins and flown unchanged
        stop_.emplace(limits);
        same_line_ = configurator_->GetParameter("/snap/same_line").as_double();  // iii-parameter-snapshot: /snap/same_line taken when the event begins
        // iii-parameter-snapshot: /snap/no_reason
        no_reason_ = configurator_->GetParameter("/snap/no_reason").as_double();
        // iii-parameter-snapshot: /snap/not_in_schema the name is wrong
        unknown_ = configurator_->GetParameter("/snap/unknown_name").as_double();
        // iii-parameter-snapshot: /snap/detached a code line separates it from the store
        const double unrelated = 1.0;
        detached_ = configurator_->GetParameter("/snap/detached").as_double();
        // iii-parameter-snapshot: /snap/same_line names another parameter than the store
        other_ = configurator_->GetParameter("/snap/other").as_double();
    }
""")

SNAPSHOT_PY = textwrap.dedent("""
    class SnapPy:
        def begin(self):
            # iii-parameter-snapshot: /snap/python captured when the event begins
            self.python_ = self.cfg.get_parameter("/snap/python").value
""")


@pytest.fixture
def snapshot_scan(tmp_path):
    package = tmp_path / "src" / "III-Drone-Snap"
    (package / "src").mkdir(parents=True)
    (package / "scripts").mkdir()
    (package / "src" / "snap_node.cpp").write_text(SNAPSHOT_CPP)
    (package / "scripts" / "snap_node.py").write_text(SNAPSHOT_PY)
    schema = tmp_path / "schema.yaml"
    schema.write_text(SNAPSHOT_SCHEMA)
    return scan.scan_workspace(tmp_path, schema)


def test_snapshot_marker_allows_the_store_it_names_with_a_reason(snapshot_scan):
    allowed = {(Path(v.path).name, v.target, v.parameter) for v in snapshot_scan.allowed_snapshot}
    assert ("snap_node.cpp", "stop_.emplace", "/snap/stop/deceleration") in allowed, sorted(allowed)
    assert ("snap_node.cpp", "stop_.emplace", "/snap/stop/jerk") in allowed, sorted(allowed)
    assert ("snap_node.cpp", "same_line_", "/snap/same_line") in allowed, sorted(allowed)
    assert ("snap_node.py", "python_", "/snap/python") in allowed, sorted(allowed)
    reported = {v.parameter for v in snapshot_scan.violations}
    assert not reported & {"/snap/stop/deceleration", "/snap/stop/jerk", "/snap/same_line", "/snap/python"}


def test_snapshot_marker_without_reason_or_schema_name_is_rejected(snapshot_scan):
    reported = {v.parameter for v in snapshot_scan.violations}
    assert "/snap/no_reason" in reported
    assert "/snap/unknown_name" in reported
    problems = [p.message for p in snapshot_scan.marker_problems]
    assert any("for /snap/no_reason gives no reason" in m for m in problems), problems
    assert any("/snap/not_in_schema, which is not a schema parameter" in m for m in problems), problems


def test_snapshot_marker_must_be_at_or_directly_above_its_store(snapshot_scan):
    reported = {v.parameter for v in snapshot_scan.violations}
    assert "/snap/detached" in reported
    assert "/snap/other" in reported
    problems = [(p.line, p.message) for p in snapshot_scan.marker_problems]
    detached_line = SNAPSHOT_CPP.splitlines().index(
        "    // iii-parameter-snapshot: /snap/detached a code line separates it from the store") + 1
    assert any(
        line == detached_line and "not at or directly above a stored read" in message
        for line, message in problems
    ), problems
    assert any("for /snap/same_line is not at or directly above" in m for _, m in problems), problems
