"""Static consistency of managed-parameter use in code with the schema and the
tracked defaults (docs/configuration-system.md, "Schema consistency").

The scanner (parameter_freshness_scan.inventory_workspace) collects every
managed-parameter declaration (DeclareParameter / declare_parameter, the
ConfigurationEntry views, declaring wrappers) and every read (GetParameter,
managed get_parameter, read wrappers) of the III packages, with resolved names
and declared types. The nodes come from the system specification (Supervision
system_spec.py: the profiles' managed parameter nodes) and NODE_SOURCES below.
For every profile:

a. a declared parameter exists in the schema with the same type, and the code
   that declares it runs in a node the specification serves for that profile;
b. a read parameter exists in the schema, and some node declares it;
c. every schema parameter is declared by a node of some profile, unless it is
   in SCHEMA_ONLY with a reason;
d. the tracked default a profile maps to holds every parameter the profile's
   nodes declare, and nothing the nodes of the profiles sharing it do not
   declare (apart from SCHEMA_ONLY);
e. a parameter the code marks as rebuilt on change (``iii-parameter-cache:``)
   is not ``constant: true``; the Configurator API itself carries no constness;
f. a declared parameter is read somewhere (unused parameters);

and a Configuration view entry is declared by the same node with the same type.
A name the scanner cannot resolve fully is reported as unresolved unless
DYNAMIC_NAMES lists it with a reason.

The current findings are in KNOWN_FINDINGS with a TODO each (same pattern as
KNOWN_VIOLATIONS in the freshness test): a new finding fails, and a listed
one that no longer occurs fails too, so the list only shrinks.

    python3 src/III-Drone-Configuration/test/test_parameter_schema_consistency.py   # all findings
"""

from __future__ import annotations

from collections import defaultdict
import fnmatch
import importlib.util
import json
from pathlib import Path
import sys
import textwrap

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import parameter_freshness_scan as scan  # noqa: E402

WORKSPACE = scan.default_workspace()
SCHEMA = scan.default_schema()
CONFIG = Path(__file__).resolve().parents[1] / "config"
SYSTEM_SPEC = WORKSPACE / "src" / "III-Drone-Supervision" / "iii_drone_supervision" / "system_spec.py"
REQUIRED_PACKAGES = ("III-Drone-Core", "III-Drone-Mission", "III-Drone-Simulation", "III-Drone-Supervision")
PROFILES = ("sim", "real", "opti_track", "hil")

# The code that declares each node's managed parameters (workspace-relative
# file or directory prefixes). A file with declarations that no node claims
# fails (unless UNLAUNCHED_SOURCES lists it); a node of the specification
# without sources fails; a listed node no profile runs fails.
NODE_SOURCES = {
    "/control/maneuver_controller/maneuver_controller": (
        "src/III-Drone-Core/src/control/maneuver_controller_node/",
        "src/III-Drone-Core/include/iii_drone_core/control/maneuver_controller_node/",
    ),
    "/control/trajectory_generator/trajectory_generator": (
        "src/III-Drone-Core/src/control/trajectory_generator_node/",
        "src/III-Drone-Core/include/iii_drone_core/control/trajectory_generator_node/",
    ),
    "/perception/hough_transformer/hough_transformer": (
        "src/III-Drone-Core/src/perception/hough_transformer_node/",
    ),
    "/perception/pl_dir_computer/pl_dir_computer": (
        "src/III-Drone-Core/src/perception/pl_dir_computer_node/",
    ),
    "/perception/pl_mapper/pl_mapper": (
        "src/III-Drone-Core/src/perception/pl_mapper_node/",
    ),
    "/payload/charger_gripper/charger_gripper": (
        "src/III-Drone-Core/scripts/payload/charger_gripper_node/",
    ),
    "/drone_frame_broadcaster/drone_frame_broadcaster": (
        "src/III-Drone-Core/src/utils/drone_frame_broadcaster_node/",
    ),
    "/mission/mission_executor/mission_executor": (
        "src/III-Drone-Mission/src/mission/mission_executor_node/",
    ),
    # TreeProvider: an rclcpp::Node of its own in the mission executor's process.
    "/mission/behavior_tree/behavior_tree": (
        "src/III-Drone-Mission/src/behavior/trees/tree_provider.cpp",
    ),
    "/custom_operation": (
        "src/III-Drone-Mission/src/operations/custom_operation_node.cpp",
    ),
}

# Nodes created inside another managed node's process: they run in the
# profiles their host runs in, whether or not the specification lists them.
HOSTED_NODES = {
    "/mission/behavior_tree/behavior_tree": "/mission/mission_executor/mission_executor",
}

# Code that declares managed parameters but that no profile launches.
UNLAUNCHED_SOURCES = {
    "src/III-Drone-Simulation/src/depth_cam_to_mmwave.cpp": (
        "depth_cam_to_mmwave is built and installed but no launch file, wrapper "
        "config or system-spec entity starts it"
    ),
}

# Names built at run time that the scanner cannot resolve (fnmatch pattern of
# "<path>::<name expression>"), each with the reason it is dynamic.
DYNAMIC_NAMES = {
    "src/III-Drone-Core/src/control/trajectory_generator.cpp::ResolveMpcParameterName(mpc_parameters, *": (
        "legacy MPC: the weight/limit name prefix (position_MPC, cable_landing_MPC, "
        "cable_takeoff_MPC) is the Configuration view's name, chosen per trajectory"
    ),
}

# Schema parameters that no managed node declares on purpose (c, d): pattern ->
# (the profiles that read them, reason). They must be constant: true, since no
# node receives a runtime change (e). In a tracked default they count as
# declared only for the profiles listed.
SCHEMA_ONLY = {
    "/opti_track/pose_relay/*": (("opti_track",), (
        "read as plain ROS parameters from the profile parameter file by the "
        "opti_track_pose_relay service (a SystemServiceSpec, not a managed node)"
    )),
    "/tf/drone_to_*": (("real", "opti_track"), (
        "read at launch from the profile parameter file by iii_drone_core tf.launch.py "
        "(static_transform_publisher arguments)"
    )),
    "/tf/sim/drone_to_[cm]*": (("sim", "hil"), (
        "read at launch from the profile parameter file by iii_drone_simulation "
        "tf_sim.launch.py (sim) and iii_drone_core tf.launch.py (hil)"
    )),
    "/tf/sim/*depth_cam*": (("sim",), (
        "read at launch from the profile parameter file by iii_drone_simulation tf_sim.launch.py"
    )),
}

# TODO(parameter-schema-consistency): findings of the first scan (December 2026),
# listed in the report of the change that added this test; the user decides each.
# Remove an entry when its fix lands. Keys: "<check>::<subject>".
KNOWN_FINDINGS: dict[str, str] = {
    "not-served::/mission/behavior_tree/behavior_tree::hil":
        "TODO(F1): the behavior tree node (TreeProvider) is refused by the configuration server and ignores the parameter file; list it in the mission executor entity's parameter_nodes or declare on the executor node",
    "not-served::/mission/behavior_tree/behavior_tree::opti_track":
        "TODO(F1): the behavior tree node (TreeProvider) is refused by the configuration server and ignores the parameter file; list it in the mission executor entity's parameter_nodes or declare on the executor node",
    "not-served::/mission/behavior_tree/behavior_tree::real":
        "TODO(F1): the behavior tree node (TreeProvider) is refused by the configuration server and ignores the parameter file; list it in the mission executor entity's parameter_nodes or declare on the executor node",
    "not-served::/mission/behavior_tree/behavior_tree::sim":
        "TODO(F1): the behavior tree node (TreeProvider) is refused by the configuration server and ignores the parameter file; list it in the mission executor entity's parameter_nodes or declare on the executor node",
    "never-read::/control/maneuver_controller/fail_on_unable_to_locate":
        "TODO(F2): its only read is commented out (combined_drone_awareness_handler.cpp); retire it or restore the read",
    "never-read::/control/maneuver_controller/ground_estimate_initial_delay_s":
        "TODO(F3): declared and in a view, never read; retire it or use it",
    "never-read::/control/maneuver_controller/landed_altitude_threshold_on_start":
        "TODO(F3): declared and in a view, never read; retire it or use it",
    "never-read::/control/maneuver_controller/reference_callback_provider_publish_period_ms":
        "TODO(F4): its only read is commented out (maneuver_scheduler.cpp); retire it or restore the read",
    "never-read::/payload/charger_gripper/gripper_command_complete_poll_interval_ms":
        "TODO(F5): declared by the charger/gripper node, never read; retire it or use it",
    "never-read::/payload/charger_gripper/gripper_command_complete_timeout_ms":
        "TODO(F5): declared by the charger/gripper node, never read; retire it or use it",
    "never-read::/perception/hough_transformer/n_lines_include":
        "TODO(F6): declared by the Hough transformer, never read; retire it or use it",
    "extra-default::sim::/payload/charger_gripper/battery_voltage_avg_filter_size":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/charger_gripper_rpi_gpio_pin":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/charger_gripper_serial_baudrate":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/charger_gripper_serial_port":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/charger_gripper_serial_timeout":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/charging_power_avg_filter_size":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/gripper_close_command":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/gripper_command_complete_poll_interval_ms":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/gripper_command_complete_timeout_ms":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/gripper_command_interface":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/gripper_command_only":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/gripper_command_serial_period_ms":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/gripper_open_command":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/status_message_battery_voltage_length":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/status_message_battery_voltage_start_index":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/status_message_charger_operating_mode_index":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/status_message_charger_status_index":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/status_message_charging_power_length":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/status_message_charging_power_start_index":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/status_message_first_byte":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/status_message_gripper_status_index":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/status_message_last_byte":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/status_message_length":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/payload/charger_gripper/status_timer_period_ms":
        "TODO(F7): no node of sim/hil declares the Core charger/gripper parameters (SIM runs the simulated node); keep them in the sim set as inert or drop them from it",
    "extra-default::sim::/opti_track/pose_relay/body_alignment_pitch_deg":
        "TODO(F8): pose relay parameters in the sim set; N19 removes them from the schema",
    "extra-default::sim::/opti_track/pose_relay/body_alignment_roll_deg":
        "TODO(F8): pose relay parameters in the sim set; N19 removes them from the schema",
    "extra-default::sim::/opti_track/pose_relay/body_alignment_yaw_deg":
        "TODO(F8): pose relay parameters in the sim set; N19 removes them from the schema",
    "extra-default::sim::/opti_track/pose_relay/lab_ros_domain_id":
        "TODO(F8): pose relay parameters in the sim set; N19 removes them from the schema",
    "extra-default::sim::/opti_track/pose_relay/orientation_variance_rad2":
        "TODO(F8): pose relay parameters in the sim set; N19 removes them from the schema",
    "extra-default::sim::/opti_track/pose_relay/origin_latitude_deg":
        "TODO(F8): pose relay parameters in the sim set; N19 removes them from the schema",
    "extra-default::sim::/opti_track/pose_relay/origin_longitude_deg":
        "TODO(F8): pose relay parameters in the sim set; N19 removes them from the schema",
    "extra-default::sim::/opti_track/pose_relay/output_rate_hz":
        "TODO(F8): pose relay parameters in the sim set; N19 removes them from the schema",
    "extra-default::sim::/opti_track/pose_relay/position_variance_m2":
        "TODO(F8): pose relay parameters in the sim set; N19 removes them from the schema",
    "extra-default::sim::/opti_track/pose_relay/rigid_body_id":
        "TODO(F8): pose relay parameters in the sim set; N19 removes them from the schema",
    "extra-default::sim::/opti_track/pose_relay/send_origin":
        "TODO(F8): pose relay parameters in the sim set; N19 removes them from the schema",
    "extra-default::sim::/opti_track/pose_relay/stale_timeout_s":
        "TODO(F8): pose relay parameters in the sim set; N19 removes them from the schema",
    "extra-default::real::/tf/sim/depth_cam_frame_id":
        "TODO(F9): SIM/HIL extrinsics in the real set, read by no real/opti_track launch; keep as inert or drop",
    "extra-default::real::/tf/sim/drone_to_cable_gripper":
        "TODO(F9): SIM/HIL extrinsics in the real set, read by no real/opti_track launch; keep as inert or drop",
    "extra-default::real::/tf/sim/drone_to_depth_cam":
        "TODO(F9): SIM/HIL extrinsics in the real set, read by no real/opti_track launch; keep as inert or drop",
    "extra-default::real::/tf/sim/drone_to_mmwave":
        "TODO(F9): SIM/HIL extrinsics in the real set, read by no real/opti_track launch; keep as inert or drop",
    "extra-default::sim::/tf/drone_to_cable_gripper":
        "TODO(F9): real extrinsics in the sim set, read by no sim/hil launch; keep as inert or drop",
    "extra-default::sim::/tf/drone_to_mmwave":
        "TODO(F9): real extrinsics in the sim set, read by no sim/hil launch; keep as inert or drop",
}


###############################################################################
# Inputs
###############################################################################


def load_system_spec():
    spec = importlib.util.spec_from_file_location("iii_schema_consistency_system_spec", SYSTEM_SPEC)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # dataclasses look their module up
    spec.loader.exec_module(module)
    return module


def load_tracked_default(family: str) -> dict:
    document = yaml.safe_load(
        (CONFIG / "parameter_sets" / family / "tracked" / "default.yaml").read_text(encoding="utf-8")
    )
    values = (document.get("/**") or {}).get("ros__parameters") or {}
    return {name: value for name, value in values.items() if str(name).startswith("/")}


def load_profile_families() -> dict:
    profiles = json.loads((CONFIG / "configuration_contract" / "profiles.json").read_text(encoding="utf-8"))
    return {row["runtime_profile"]: row["parameter_profile"] for row in profiles["profiles"]}


def _matches(name: str, patterns) -> bool:
    return any(fnmatch.fnmatchcase(name, pattern) for pattern in patterns)


def _schema_only(name: str, profiles=None) -> bool:
    return any(
        fnmatch.fnmatchcase(name, pattern) and (profiles is None or set(profiles) & set(readers))
        for pattern, (readers, _) in SCHEMA_ONLY.items()
    )


_PYTHON_TYPES = {"bool": bool, "int": int, "float": float, "string": str}


def _value_has_type(value, schema_type: str) -> bool:
    """Whether a YAML value declares as the schema type (ROS parameters are statically typed:
    an int for a float parameter is refused at declaration)."""
    if schema_type.endswith("_array"):
        element = _PYTHON_TYPES.get(schema_type[: -len("_array")])
        return isinstance(value, list) and element is not None and all(
            type(item) is element for item in value  # noqa: E721 - bool is not an int here
        )
    element = _PYTHON_TYPES.get(schema_type)
    return element is not None and type(value) is element  # noqa: E721


def _owner(path: str) -> str | None:
    for node, prefixes in NODE_SOURCES.items():
        if any(path == prefix or (prefix.endswith("/") and path.startswith(prefix)) for prefix in prefixes):
            return node
    return None


###############################################################################
# Analysis
###############################################################################


def analyze(inventory: scan.Inventory, schema: dict, spec_module, families: dict, defaults: dict) -> dict:
    """All findings as {key: message}."""
    findings: dict[str, str] = {}

    def add(key: str, message: str) -> None:
        findings.setdefault(key, message)

    matcher = scan.NameMatcher(schema)
    declared_by: dict[str, set[str]] = defaultdict(set)  # node -> names it declares
    declared_anywhere: set[str] = set()
    views_by: dict[str, list] = defaultdict(list)
    read_names: set[str] = set()
    read_patterns: set[str] = set()

    for use in inventory.uses:
        where = f"{use.path}:{use.line}"
        dynamic = _matches(f"{use.path}::{use.expression}", DYNAMIC_NAMES)
        if not use.resolved and not dynamic:
            add(
                f"unresolved::{use.path}::{use.expression}",
                f"{where}: {use.kind} of a name the scanner cannot resolve ({use.expression} -> "
                f"{', '.join(use.names)}); make it resolvable or add it to DYNAMIC_NAMES with a reason",
            )
        if use.kind == "read":
            unlaunched_read = use.path in UNLAUNCHED_SOURCES
            for name in use.names:
                if name.startswith("?"):
                    continue
                if "*" in name:
                    read_patterns.add(name)
                    if not matcher.match(name):
                        add(f"unknown-read::{name}", f"{where}: reads {name}, which matches no schema parameter")
                    continue
                if not unlaunched_read:
                    read_names.add(name)
                if name not in schema:
                    add(f"unknown-read::{name}", f"{where}: reads {name}, which is not in the schema")
            continue
        node = _owner(use.path)
        unlaunched = use.path in UNLAUNCHED_SOURCES
        if node is None and not unlaunched:
            add(
                f"unattributed::{use.path}",
                f"{where}: declares managed parameters, but NODE_SOURCES gives no node for this file",
            )
        for name in use.names:
            if name.startswith("?") or "*" in name:
                continue
            entry = schema.get(name)
            if entry is None:
                add(f"unknown-declared::{name}", f"{where}: {use.kind} of {name}, which is not in the schema")
                continue
            if use.type is None:
                add(
                    f"untyped::{use.path}::{name}",
                    f"{where}: the type of {name} ({use.type_expression!r}) cannot be resolved",
                )
            elif use.type != entry.type:
                add(
                    f"type::{name}::{use.path}",
                    f"{where}: {use.kind} of {name} as {use.type}; the schema says {entry.type}",
                )
            if node is None or unlaunched:
                continue
            if use.kind == "declare":
                declared_by[node].add(name)
                declared_anywhere.add(name)
            else:
                views_by[node].append((use, name))

    for node, views in views_by.items():
        for use, name in views:
            if name not in declared_by[node]:
                add(
                    f"view-undeclared::{node}::{name}",
                    f"{use.path}:{use.line}: the Configuration view entry {name} is not declared by "
                    f"{node}: reading it through the view throws at run time",
                )

    # Nodes per profile.
    nodes_by_profile: dict[str, set[str]] = {}
    for profile_name in PROFILES:
        served = set(spec_module.get_system_profile(profile_name).managed_parameter_nodes())
        nodes = set(served)
        for hosted, host in HOSTED_NODES.items():
            if host in served:
                nodes.add(hosted)
                if hosted not in served:
                    add(
                        f"not-served::{hosted}::{profile_name}",
                        f"{hosted} declares {len(declared_by[hosted])} managed parameters in the "
                        f"{profile_name} profile (inside {host}), but the system specification does "
                        "not list it in parameter_nodes: the configuration server refuses it, so it "
                        "runs on schema defaults and operator changes never reach it",
                    )
        nodes_by_profile[profile_name] = nodes
        for node in sorted(served):
            if node not in NODE_SOURCES:
                add(
                    f"spec-node-without-sources::{node}",
                    f"the system specification serves {node} in {profile_name}, but NODE_SOURCES "
                    "names no code for it",
                )
            elif not declared_by[node]:
                add(
                    f"spec-node-declares-nothing::{node}",
                    f"the system specification serves {node} in {profile_name}, but its sources "
                    "declare no managed parameter",
                )
    running = set().union(*nodes_by_profile.values())
    for node in NODE_SOURCES:
        if node not in running:
            add(f"node-not-run::{node}", f"NODE_SOURCES names {node}, which no profile runs")

    # b: read but declared by no node.
    for name in sorted(read_names):
        if name in schema and name not in declared_anywhere:
            add(
                f"read-undeclared::{name}",
                f"{name} is read, but no managed node declares it: the read throws at run time",
            )

    # c: orphans.
    for name in sorted(schema):
        if name not in declared_anywhere and not _schema_only(name):
            add(f"orphan::{name}", f"{name} is in the schema, but no managed node declares it")

    # d: tracked defaults per profile / family.
    profiles_by_family: dict[str, list[str]] = defaultdict(list)
    for profile_name in PROFILES:
        family = families[profile_name]
        profiles_by_family[family].append(profile_name)
        declared = set().union(*(declared_by[n] for n in nodes_by_profile[profile_name]))
        for name in sorted(declared - set(defaults[family])):
            add(
                f"missing-default::{profile_name}::{name}",
                f"{profile_name}: a node declares {name}, but the {family} tracked default does not "
                "hold it (the node silently runs on the schema default)",
            )
    for family, profile_names in sorted(profiles_by_family.items()):
        declared = set()
        for profile_name in profile_names:
            declared |= set().union(*(declared_by[n] for n in nodes_by_profile[profile_name]))
        for name, value in sorted(defaults[family].items()):
            entry = schema.get(name)
            if entry is not None and not _value_has_type(value, entry.type):
                add(
                    f"default-type::{family}::{name}",
                    f"the {family} tracked default gives {name} the value {value!r}, which is not a "
                    f"{entry.type}: the node refuses it at declaration",
                )
        for name in sorted(set(defaults[family]) - declared):
            if _schema_only(name, profile_names):
                continue
            add(
                f"extra-default::{family}::{name}",
                f"the {family} tracked default holds {name}, but no node of "
                f"{'/'.join(sorted(profile_names))} declares it",
            )

    # e: no node receives a runtime change of a schema-only parameter.
    for name in sorted(schema):
        if _schema_only(name) and not schema[name].constant:
            add(
                f"schema-only-runtime-editable::{name}",
                f"{name} is read only outside the managed nodes (SCHEMA_ONLY), but the schema does not "
                "declare it constant: true, so an operator Apply would change nothing until a restart",
            )

    # e: a parameter marked as rebuilt on change is runtime-editable.
    for marker in inventory.markers:
        entries = matcher.match(marker.parameter)
        if entries and all(entry.constant for entry in entries):
            add(
                f"constant-marker::{marker.parameter}",
                f"{marker.path}:{marker.line}: marked as rebuilt on change, but the schema declares "
                f"{marker.parameter} constant: true",
            )

    # f: declared, never read.
    for name in sorted(declared_anywhere):
        if name in read_names or any(fnmatch.fnmatchcase(name, p) for p in read_patterns):
            continue
        add(f"never-read::{name}", f"{name} is declared but never read")

    return findings


###############################################################################
# Tests
###############################################################################


@pytest.fixture(scope="module")
def findings():
    missing = [name for name in REQUIRED_PACKAGES if not (WORKSPACE / "src" / name).is_dir()]
    if missing:
        pytest.skip(f"not a III-Drone workspace checkout ({WORKSPACE}): missing {missing}")
    inventory = scan.inventory_workspace(WORKSPACE, SCHEMA)
    return analyze(
        inventory,
        scan.load_schema(SCHEMA),
        load_system_spec(),
        load_profile_families(),
        {family: load_tracked_default(family) for family in ("real", "sim")},
    )


CHECKS = {
    "a_declared_parameters_are_in_the_schema_with_its_type": (
        "unknown-declared", "type", "untyped", "view-undeclared",
    ),
    "a_declaring_code_runs_in_a_served_managed_node": (
        "unattributed", "not-served", "spec-node-without-sources", "spec-node-declares-nothing", "node-not-run",
    ),
    "b_read_parameters_are_in_the_schema_and_declared": ("unknown-read", "read-undeclared"),
    "c_schema_parameters_are_declared": ("orphan",),
    "d_tracked_defaults_hold_exactly_the_declared_parameters": (
        "missing-default", "extra-default", "default-type",
    ),
    "e_constness_matches_the_code": ("constant-marker", "schema-only-runtime-editable"),
    "f_declared_parameters_are_read": ("never-read",),
    "names_are_resolved": ("unresolved",),
}


def _format(findings: dict[str, str], keys) -> str:
    return "\n".join(f"  {key}\n      {findings[key]}" for key in sorted(keys))


@pytest.mark.parametrize("check", sorted(CHECKS))
def test_no_new_findings(findings, check):
    kinds = CHECKS[check]
    new = [key for key in findings if key.split("::", 1)[0] in kinds and key not in KNOWN_FINDINGS]
    assert not new, (
        f"New managed-parameter mismatches ({check}); fix the code, schema or tracked default "
        "(docs/configuration-system.md, 'Schema consistency'):\n" + _format(findings, new)
    )


def test_known_findings_still_occur(findings):
    stale = sorted(set(KNOWN_FINDINGS) - set(findings))
    assert not stale, "These KNOWN_FINDINGS no longer occur; remove them:\n  " + "\n  ".join(stale)


def test_every_finding_kind_belongs_to_a_check(findings):
    kinds = {kind for check in CHECKS.values() for kind in check}
    assert {key.split("::", 1)[0] for key in [*findings, *KNOWN_FINDINGS]} <= kinds


def test_dynamic_names_still_occur():
    missing = [name for name in REQUIRED_PACKAGES if not (WORKSPACE / "src" / name).is_dir()]
    if missing:
        pytest.skip(f"not a III-Drone workspace checkout: missing {missing}")
    inventory = scan.inventory_workspace(WORKSPACE, SCHEMA)
    used = {pattern for use in inventory.uses for pattern in DYNAMIC_NAMES
            if fnmatch.fnmatchcase(f"{use.path}::{use.expression}", pattern)}
    assert set(DYNAMIC_NAMES) == used, f"remove the DYNAMIC_NAMES no code uses: {sorted(set(DYNAMIC_NAMES) - used)}"


def test_the_inventory_reaches_the_managed_nodes():
    missing = [name for name in REQUIRED_PACKAGES if not (WORKSPACE / "src" / name).is_dir()]
    if missing:
        pytest.skip(f"not a III-Drone workspace checkout: missing {missing}")
    inventory = scan.inventory_workspace(WORKSPACE, SCHEMA)
    paths = {use.path for use in inventory.of_kind("declare")}
    for node, prefixes in NODE_SOURCES.items():
        assert any(any(p == prefix or p.startswith(prefix) for p in paths) for prefix in prefixes), node
    assert len(inventory.of_kind("declare")) > 200
    assert len(inventory.of_kind("read")) > 300


###############################################################################
# The inventory on fixtures
###############################################################################


FIXTURE_SCHEMA = textwrap.dedent("""
    fake:
      gain: {type: float, value: 1.0}
      count: {type: int, value: 1}
      frame: {type: string, value: base, constant: true}
      flag: {type: bool, value: false}
      a_x: {type: float, value: 1.0}
      a_y: {type: float, value: 1.0}
      b_x: {type: float, value: 1.0}
      b_y: {type: float, value: 1.0}
      wrapped: {type: float, value: 1.0}
      pair: {type: int, value: 1}
      py_gain: {type: float, value: 1.0}
      py_loop_one: {type: int, value: 1}
      py_loop_two: {type: int, value: 1}
""")

FIXTURE_CPP = textwrap.dedent("""
    #include <iii_drone_configuration/configurator.hpp>
    using Entry = iii_drone::configuration::configuration_entry_t;
    constexpr char kGain[] = "/fake/gain";

    void declareDouble(Configurator & configurator, const std::string & name)
    {
        configurator.DeclareParameter(name, rclcpp::ParameterType::PARAMETER_DOUBLE);
    }

    void Declare(Configurator & configurator)
    {
        const auto int_t = rclcpp::ParameterType::PARAMETER_INTEGER;
        const auto double_t = rclcpp::ParameterType::PARAMETER_DOUBLE;
        configurator.DeclareParameter(kGain, double_t);
        configurator.DeclareParameter("/fake/count", double_t);
        configurator.DeclareParameter("/fake/unknown", int_t);
        const std::vector<std::string> prefixes = {"a", "b"};
        for (const auto & prefix : prefixes) {
            for (const auto & axis : std::vector<std::string>{"x", "y"}) {
                configurator.DeclareParameter("/fake/" + prefix + "_" + axis, double_t);
            }
        }
        declareDouble(configurator, "/fake/wrapped");
        configurator.DeclareParameter(runtimeName(), double_t);
        configurator.CreateConfiguration("view", {
            Entry("/fake/gain", double_t),
            {"/fake/pair", int_t},
        });
    }

    void Use(Configuration::SharedPtr configuration)
    {
        configuration->GetParameter("/fake/gain").as_double();
        configuration->GetParameter("/fake/typo").as_double();
        node_->get_parameter("plain_ros_parameter");
    }
""")

FIXTURE_PY = textwrap.dedent("""
    class FakePy:
        def __init__(self):
            self.configurator = Configurator(self)
            self.configurator.declare_parameter("/fake/py_gain", Parameter.Type.DOUBLE)
            for name in ("one", "two"):
                self.configurator.declare_parameter(f"/fake/py_loop_{name}", Parameter.Type.INTEGER)
            self.declare_parameter("plain", 1)
            self.configurator.get_parameter("/fake/py_gain").value
            self.configurator.get_parameter("/fake/py_typo").value
            self.get_parameter("plain").value
""")


@pytest.fixture
def fixture_inventory(tmp_path):
    package = tmp_path / "src" / "III-Drone-Fake"
    (package / "src").mkdir(parents=True)
    (package / "scripts").mkdir()
    (package / "src" / "fake_node.cpp").write_text(FIXTURE_CPP)
    (package / "scripts" / "fake_node.py").write_text(FIXTURE_PY)
    schema = tmp_path / "schema.yaml"
    schema.write_text(FIXTURE_SCHEMA)
    return scan.inventory_workspace(tmp_path, schema)


def _uses(inventory, kind):
    return {(name, use.type) for use in inventory.of_kind(kind) for name in use.names}


def test_inventory_resolves_declarations_types_loops_and_wrappers(fixture_inventory):
    declared = _uses(fixture_inventory, "declare")
    assert {
        ("/fake/gain", "float"),  # through a constexpr constant and a type alias
        ("/fake/count", "float"),  # mistyped: reported against the schema by analyze()
        ("/fake/unknown", "int"),
        ("/fake/a_x", "float"), ("/fake/a_y", "float"), ("/fake/b_x", "float"), ("/fake/b_y", "float"),
        ("/fake/wrapped", "float"),  # a declaring wrapper's call site
        ("/fake/py_gain", "float"),
        ("/fake/py_loop_one", "int"), ("/fake/py_loop_two", "int"),
    } <= declared, sorted(declared)
    assert not any(name == "plain" for name, _ in declared)
    assert _uses(fixture_inventory, "view") >= {("/fake/gain", "float"), ("/fake/pair", "int")}


def test_inventory_reports_unresolved_names_instead_of_passing_them(fixture_inventory):
    unresolved = [use for use in fixture_inventory.uses if not use.resolved]
    assert any(use.expression == "runtimeName()" for use in unresolved), [u.as_dict() for u in unresolved]


def test_inventory_keeps_reads_the_schema_does_not_know(fixture_inventory):
    reads = {name for name, _ in _uses(fixture_inventory, "read")}
    assert {"/fake/gain", "/fake/typo", "/fake/py_gain", "/fake/py_typo"} <= reads
    assert "plain_ros_parameter" not in reads and "plain" not in reads


def test_analysis_reports_each_kind_of_mismatch(fixture_inventory, tmp_path, monkeypatch):
    schema = scan.load_schema(tmp_path / "schema.yaml")
    monkeypatch.setattr(sys.modules[__name__], "NODE_SOURCES", {"/fake": ("src/III-Drone-Fake/",)})
    monkeypatch.setattr(sys.modules[__name__], "HOSTED_NODES", {})
    monkeypatch.setattr(sys.modules[__name__], "SCHEMA_ONLY", {})
    monkeypatch.setattr(sys.modules[__name__], "DYNAMIC_NAMES", {})

    class Profile:
        def managed_parameter_nodes(self):
            return ("/fake",)

    class Spec:
        @staticmethod
        def get_system_profile(name):
            return Profile()

    typed = {"float": 1.0, "int": 1, "string": "x", "bool": False}
    defaults = {name: typed[entry.type] for name, entry in schema.items() if name not in ("/fake/flag", "/fake/a_x")}
    defaults["/fake/stale"] = 1
    defaults["/fake/gain"] = 1  # an int for a float parameter
    found = analyze(
        fixture_inventory, schema, Spec, {p: "sim" for p in PROFILES}, {"sim": defaults, "real": defaults},
    )
    assert "type::/fake/count::src/III-Drone-Fake/src/fake_node.cpp" in found
    assert "unknown-declared::/fake/unknown" in found
    assert "unknown-read::/fake/typo" in found and "unknown-read::/fake/py_typo" in found
    assert "unresolved::src/III-Drone-Fake/src/fake_node.cpp::runtimeName()" in found
    assert "orphan::/fake/flag" in found and "orphan::/fake/frame" in found
    assert "missing-default::sim::/fake/a_x" in found
    assert "extra-default::sim::/fake/stale" in found
    assert "default-type::sim::/fake/gain" in found
    assert not any(key.startswith("default-type::sim::/fake/count") for key in found)
    assert "never-read::/fake/count" in found
    assert "never-read::/fake/gain" not in found


if __name__ == "__main__":
    inventory = scan.inventory_workspace(WORKSPACE, SCHEMA)
    result = analyze(
        inventory,
        scan.load_schema(SCHEMA),
        load_system_spec(),
        load_profile_families(),
        {family: load_tracked_default(family) for family in ("real", "sim")},
    )
    if "--keys" in sys.argv:
        for key in sorted(result):
            print(f'    "{key}": "",')
    else:
        for key in sorted(result):
            print(f"{'   ' if key in KNOWN_FINDINGS else 'NEW'} {key}\n      {result[key]}")
        print(f"{len(result)} findings, {len(set(result) - set(KNOWN_FINDINGS))} not in KNOWN_FINDINGS")
