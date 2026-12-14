from types import SimpleNamespace
import json

import pytest
import yaml

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rcl_interfaces.msg import ParameterType

from iii_drone_configuration.configuration_server_node import (
    ConfigurationServer,
    ManagedNodeRecord,
)

from conftest import TEST_SCHEMA_FILE, write_bootstrap_parameter_file


@pytest.fixture
def configured_server(monkeypatch, tmp_path):
    monkeypatch.setenv("III_DRONE_SCHEMA_FILE", str(TEST_SCHEMA_FILE))
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("III_OPERATIONS_ROOT", str(tmp_path / ".iii/operations"))
    monkeypatch.setenv("III_TUNING_STATE_ROOT", str(tmp_path / ".iii/tuning"))
    monkeypatch.setenv("SIMULATION", "true")
    # Started by hand: no III boot identity unless a test sets one.
    monkeypatch.delenv("III_SYSTEM_BOOT_ID", raising=False)
    write_bootstrap_parameter_file(tmp_path)

    # A plain node: constructing it loads the profile and opens the services.
    server = ConfigurationServer(
        node_name="configuration_server_test",
        namespace="/configuration/configuration_server",
    )
    assert server.initialized
    # The tests give the server their own graph: forget the nodes of whatever
    # ROS graph it saw at its start.
    server.pending_node_notifications.clear()
    # The tests' registered nodes are fakes without a graph presence: they run
    # unless a test says otherwise (test_a_declarer_that_is_not_running_...).
    monkeypatch.setattr(server, "_running_parameter_nodes", lambda nodes: list(nodes))

    yield server, tmp_path

    server.begin_shutdown()
    server.destroy_node()


def _bootstrap_default_snapshot_file(tmp_path):
    selector = yaml.safe_load(
        (tmp_path / "iii_drone" / "profiles" / "sim.yaml").read_text(encoding="utf-8")
    )
    return selector["active_parameter_set"]


def _snapshot_path(tmp_path, file_name):
    return tmp_path / "iii_drone" / "parameter_sets" / "sim" / file_name


def _transaction_request(*, request_id, revision, edits):
    value = {
        "schema": "iii.configuration-transaction-request/v1",
        "request_id": request_id,
        "expected_revision": revision,
        "operator_id": "operator-test",
        "edits": edits,
    }
    return json.dumps(value, sort_keys=True, separators=(",", ":"))


def test_server_configure_loads_schema_defaults(configured_server):
    server, _ = configured_server

    assert "/control/gains/p" in server.managed_keys
    assert server.server_values["/control/gains/p"] == pytest.approx(1.5)
    assert server.parameter_handler.get_param_value("/control/mode") == "auto"
    assert server.current_parameter_file == "tracked/default.yaml"


def test_server_separates_public_callbacks_from_nested_parameter_clients(
    configured_server,
):
    server, _ = configured_server

    assert isinstance(server.cb_group, MutuallyExclusiveCallbackGroup)
    assert isinstance(server.reconcile_cb_group, MutuallyExclusiveCallbackGroup)
    assert isinstance(server.client_cb_group, ReentrantCallbackGroup)
    assert server.cb_group is not server.client_cb_group
    assert server.cb_group is not server.reconcile_cb_group
    assert server.client_cb_group is not server.reconcile_cb_group


def test_server_uses_explicit_hil_runtime_identity(monkeypatch, tmp_path):
    monkeypatch.setenv("III_DRONE_SCHEMA_FILE", str(TEST_SCHEMA_FILE))
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("III_OPERATIONS_ROOT", str(tmp_path / ".iii/operations"))
    monkeypatch.setenv("III_TUNING_STATE_ROOT", str(tmp_path / ".iii/tuning"))
    monkeypatch.setenv("SIMULATION", "true")
    monkeypatch.setenv("III_SYSTEM_PROFILE", "hil")
    config = tmp_path / "iii_drone"
    selector = config / "profiles" / "hil.yaml"
    parameter_file = config / "parameter_sets" / "hil" / "tracked" / "default.yaml"
    selector.parent.mkdir(parents=True)
    parameter_file.parent.mkdir(parents=True)
    selector.write_text(
        "version: 1\nactive_parameter_set: tracked/default.yaml\n",
        encoding="utf-8",
    )
    parameter_file.write_text(
        "/**:\n  ros__parameters:\n    /control/mode: auto\n",
        encoding="utf-8",
    )

    server = ConfigurationServer(
        node_name="configuration_server_hil_test",
        namespace="/configuration/configuration_server_hil_test",
    )
    try:
        assert server._profile_name == "hil"
        assert server.initialized
        assert server.current_parameter_file == "tracked/default.yaml"
        assert (tmp_path / ".iii/operations").is_dir()
    finally:
        server.begin_shutdown()
        server.destroy_node()


def test_server_reconcile_discovers_nodes_and_syncs_authoritative_values(
    configured_server, monkeypatch
):
    server, _ = configured_server
    updates = []

    monkeypatch.setattr(
        server,
        "_get_node_fq_names",
        lambda: ["/node_a", "/node_b", server.get_fully_qualified_name()],
    )
    monkeypatch.setattr(
        server,
        "_call_list_parameters",
        lambda node_fq_name: ["/control/gains/p", "/control/mode"],
    )
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda node_fq_name, parameter_names: {
            "/control/gains/p": (
                9.0
                if node_fq_name == "/node_a"
                else server.server_values["/control/gains/p"]
            ),
            "/control/mode": server.server_values["/control/mode"],
        },
    )

    def fake_set_parameter(node_fq_name, parameter_name, value):
        updates.append((node_fq_name, parameter_name, value))
        return True, ""

    monkeypatch.setattr(server, "_call_set_parameter", fake_set_parameter)

    server.reconcile_nodes()

    assert set(server.node_registry.keys()) == {"/node_a", "/node_b"}
    assert updates == [
        ("/node_a", "/control/gains/p", server.server_values["/control/gains/p"])
    ]


def test_server_reconcile_does_not_restore_stale_value_during_live_update(
    configured_server, monkeypatch
):
    server, _ = configured_server
    updates = []

    monkeypatch.setattr(
        server,
        "_get_node_fq_names",
        lambda: ["/node_a", server.get_fully_qualified_name()],
    )
    monkeypatch.setattr(server, "_call_list_parameters", lambda _: ["/control/gains/p"])

    def read_after_concurrent_update(node_fq_name, parameter_names):
        # Model set_parameter_from_gc completing after reconcile_nodes snapshots
        # the old 1.5 authority but before it compares the node readback.
        server.server_values["/control/gains/p"] = 2.75
        return {"/control/gains/p": 2.75}

    monkeypatch.setattr(server, "_call_get_parameters", read_after_concurrent_update)
    monkeypatch.setattr(
        server,
        "_call_set_parameter",
        lambda node_fq_name, parameter_name, value: (
            updates.append((node_fq_name, parameter_name, value)) or True,
            "",
        ),
    )

    server.reconcile_nodes()

    assert updates == []
    assert server.node_registry["/node_a"].values["/control/gains/p"] == pytest.approx(
        2.75
    )


def test_server_reconcile_cancels_when_the_authority_is_cleared(
    configured_server, monkeypatch
):
    server, _ = configured_server
    updates = []

    monkeypatch.setattr(
        server,
        "_get_node_fq_names",
        lambda: ["/node_a", server.get_fully_qualified_name()],
    )
    monkeypatch.setattr(server, "_call_list_parameters", lambda _: ["/control/dt"])

    def read_after_cleanup(node_fq_name, parameter_names):
        with server._state_lock:
            server.parameter_handler = None
            server.server_values.clear()
        return {"/control/dt": 0.01}

    monkeypatch.setattr(server, "_call_get_parameters", read_after_cleanup)
    monkeypatch.setattr(
        server,
        "_call_set_parameter",
        lambda *args: (updates.append(args) or True, ""),
    )

    server.reconcile_nodes()

    assert updates == []
    assert server.node_registry == {}


def test_server_live_parameter_update_allows_bounded_node_callback_latency(
    configured_server, monkeypatch
):
    server, _ = configured_server
    observed_timeouts = []
    client = SimpleNamespace(wait_for_service=lambda timeout_sec: True)
    monkeypatch.setattr(server, "create_client", lambda *args, **kwargs: client)
    monkeypatch.setattr(server, "destroy_client", lambda _: None)

    def fake_call_client(actual_client, request, timeout_sec):
        observed_timeouts.append(timeout_sec)
        return SimpleNamespace(results=[SimpleNamespace(successful=True, reason="")])

    monkeypatch.setattr(server, "_call_client", fake_call_client)

    success, message = server._call_set_parameter("/node_a", "/control/gains/p", 2.75)

    assert success, message
    assert observed_timeouts == [pytest.approx(2.0)]


def test_server_reuses_parameter_clients_and_releases_departed_nodes(
    configured_server, monkeypatch
):
    server, _ = configured_server
    created = []
    destroyed = []

    def fake_create_client(srv_type, service_path, callback_group=None):
        client = SimpleNamespace(
            service_path=service_path, wait_for_service=lambda timeout_sec: True
        )
        created.append(client)
        return client

    monkeypatch.setattr(server, "create_client", fake_create_client)
    monkeypatch.setattr(server, "destroy_client", destroyed.append)
    monkeypatch.setattr(
        server,
        "_call_client",
        lambda client, request, timeout_sec: SimpleNamespace(
            result=SimpleNamespace(names=["/control/dt"])
        ),
    )

    for _ in range(3):
        assert server._call_list_parameters("/node_a") == ["/control/dt"]
        assert server._call_list_parameters("/node_b") == ["/control/dt"]
    # One discovery-visible client per node and service, not per call.
    assert [client.service_path for client in created] == [
        "/node_a/list_parameters",
        "/node_b/list_parameters",
    ]
    assert destroyed == []

    server._release_parameter_clients({"/node_a"})
    assert [client.service_path for client in destroyed] == ["/node_b/list_parameters"]
    server._call_list_parameters("/node_a")
    assert len(created) == 2

    server._release_parameter_clients()
    assert [client.service_path for client in destroyed] == [
        "/node_b/list_parameters",
        "/node_a/list_parameters",
    ]


def test_server_serialization_callbacks_reflect_current_state(configured_server):
    server, _ = configured_server
    server.node_registry = {
        "/node_a": ManagedNodeRecord(
            "/node_a", ["/control/gains/p"], {"/control/gains/p": 1.5}
        ),
        "/node_b": ManagedNodeRecord(
            "/node_b",
            ["/control/gains/p", "/control/mode"],
            {"/control/gains/p": 1.5, "/control/mode": "auto"},
        ),
    }

    yaml_response = server.get_parameter_yaml_callback(
        SimpleNamespace(), SimpleNamespace(yaml="")
    )
    assert "/control/gains/p" in yaml_response.yaml

    declared_response = server.get_declared_parameters_callback(
        SimpleNamespace(),
        SimpleNamespace(declared_parameters_yaml=""),
    )
    declared = yaml.safe_load(declared_response.declared_parameters_yaml)
    assert declared["/control/gains/p"] == ["/node_a", "/node_b"]
    assert declared["/control/mode"] == ["/node_b"]


def test_server_shared_update_rolls_back_on_node_rejection(
    configured_server, monkeypatch
):
    server, _ = configured_server
    server.node_registry = {
        "/node_a": ManagedNodeRecord(
            "/node_a", ["/control/mode"], {"/control/mode": "auto"}
        ),
        "/node_b": ManagedNodeRecord(
            "/node_b", ["/control/mode"], {"/control/mode": "auto"}
        ),
    }

    calls = []

    def fake_set_parameter(node_fq_name, parameter_name, value):
        calls.append((node_fq_name, parameter_name, value))
        if node_fq_name == "/node_b" and value == "manual":
            return False, "rejected"
        return True, ""

    monkeypatch.setattr(server, "_call_set_parameter", fake_set_parameter)

    success, message = server._apply_shared_parameter_update("/control/mode", "manual")

    assert not success
    assert "rejected" in message
    assert server.server_values["/control/mode"] == "auto"
    assert calls[-1] == ("/node_a", "/control/mode", "auto")


def test_server_save_and_load_snapshot_callbacks(configured_server, monkeypatch):
    server, tmp_path = configured_server

    save_request = SimpleNamespace(
        file="snapshot.yaml", set_as_default=False, overwrite=True
    )
    save_response = SimpleNamespace(success=False, message="", file="")
    result = server.save_parameters_callback(save_request, save_response)

    assert result.success
    snapshot_path = (
        tmp_path
        / "iii_drone"
        / "parameter_sets"
        / "sim"
        / "snapshots"
        / "snapshot.yaml"
    )
    assert snapshot_path.exists()

    snapshot_data = yaml.safe_load(snapshot_path.read_text())
    snapshot_data["/**"]["ros__parameters"]["/control/mode"] = "manual"
    snapshot_path.write_text(yaml.safe_dump(snapshot_data, sort_keys=False))

    def apply_value(name, value, **_kwargs):
        server.server_values[name] = value
        server.parameter_handler.set_param(
            name,
            value,
            parameter_initialized=False,
            force_constant=True,
        )
        return True, ""

    monkeypatch.setattr(server, "_apply_shared_parameter_update", apply_value)

    load_request = SimpleNamespace(file="snapshot.yaml", set_as_default=False)
    load_response = SimpleNamespace(success=False, message="")
    load_result = server.load_parameters_callback(load_request, load_response)

    assert load_result.success
    assert "through configuration transaction" in load_result.message
    assert server.server_values["/control/mode"] == "manual"
    assert server.current_parameter_file == "snapshots/snapshot.yaml"
    session = server._require_tuning_store().status()
    assert session["revision"] == 1
    assert session["last_result"]["status"] == "committed"


def test_server_runtime_updates_do_not_change_late_join_defaults(
    configured_server, monkeypatch
):
    server, _ = configured_server

    success, message = server._apply_shared_parameter_update(
        "/control/mode", "manual", require_targets=False
    )
    assert success, message
    assert server.server_values["/control/mode"] == "manual"

    monkeypatch.setattr(
        server,
        "_get_node_fq_names",
        lambda: ["/late_joiner", server.get_fully_qualified_name()],
    )
    monkeypatch.setattr(server, "_call_list_parameters", lambda _: ["/control/mode"])
    monkeypatch.setattr(
        server, "_call_get_parameters", lambda *_: {"/control/mode": "auto"}
    )

    updates = []

    def fake_set_parameter(node_fq_name, parameter_name, value):
        updates.append((node_fq_name, parameter_name, value))
        return True, ""

    monkeypatch.setattr(server, "_call_set_parameter", fake_set_parameter)

    server.reconcile_nodes()

    assert updates == [("/late_joiner", "/control/mode", "manual")]
    assert server.node_registry["/late_joiner"].values["/control/mode"] == "manual"


def test_server_periodic_reconcile_marks_then_prunes_offline_nodes(
    configured_server, monkeypatch
):
    server, _ = configured_server
    server._OFFLINE_PRUNE_GRACE_SEC = 10.0
    server.node_registry = {
        "/node_a": ManagedNodeRecord(
            "/node_a", ["/control/mode"], {"/control/mode": "auto"}
        ),
        "/node_b": ManagedNodeRecord(
            "/node_b", ["/control/mode"], {"/control/mode": "auto"}
        ),
    }

    now = 100.0
    monkeypatch.setattr(
        "iii_drone_configuration.configuration_server_node.time.monotonic", lambda: now
    )
    monkeypatch.setattr(
        server,
        "_get_node_fq_names",
        lambda: ["/node_a", server.get_fully_qualified_name()],
    )
    monkeypatch.setattr(server, "_call_list_parameters", lambda _: ["/control/mode"])
    monkeypatch.setattr(
        server, "_call_get_parameters", lambda *_: {"/control/mode": "auto"}
    )

    server.reconcile_nodes()

    assert "/node_b" in server.node_registry
    assert server.node_registry["/node_b"].offline_since_monotonic == pytest.approx(
        100.0
    )

    now = 109.9
    server.reconcile_nodes()

    assert "/node_b" in server.node_registry

    now = 110.0
    server.reconcile_nodes()

    assert "/node_b" not in server.node_registry
    assert "/node_a" in server.node_registry


def test_server_notification_reconcile_does_not_prune_unmentioned_nodes(
    configured_server, monkeypatch
):
    server, _ = configured_server
    server._OFFLINE_PRUNE_GRACE_SEC = 0.0
    server.node_registry = {
        "/node_a": ManagedNodeRecord(
            "/node_a", ["/control/mode"], {"/control/mode": "auto"}
        ),
        "/node_b": ManagedNodeRecord(
            "/node_b", ["/control/mode"], {"/control/mode": "auto"}
        ),
    }
    server.pending_node_notifications.add("/node_a")

    monkeypatch.setattr(
        "iii_drone_configuration.configuration_server_node.time.monotonic",
        lambda: 100.0,
    )
    monkeypatch.setattr(server, "_call_list_parameters", lambda _: ["/control/mode"])
    monkeypatch.setattr(
        server, "_call_get_parameters", lambda *_: {"/control/mode": "auto"}
    )

    server.reconcile_nodes()

    assert set(server.node_registry.keys()) == {"/node_a", "/node_b"}
    assert server.node_registry["/node_b"].offline_since_monotonic is None


def test_server_save_writes_standalone_parameter_file(configured_server):
    server, tmp_path = configured_server
    success, message = server._apply_shared_parameter_update(
        "/control/mode", "manual", require_targets=False
    )
    assert success, message

    save_request = SimpleNamespace(
        file="standalone.yaml", set_as_default=False, overwrite=True
    )
    save_response = SimpleNamespace(success=False, message="", file="")
    result = server.save_parameters_callback(save_request, save_response)

    assert result.success
    saved_yaml = yaml.safe_load(
        (
            tmp_path
            / "iii_drone"
            / "parameter_sets"
            / "sim"
            / "snapshots"
            / "standalone.yaml"
        ).read_text()
    )
    ros_parameters = saved_yaml["/**"]["ros__parameters"]
    assert ros_parameters["/control/mode"] == "manual"


def test_server_save_validates_fresh_node_values_instead_of_registry_cache(
    configured_server, monkeypatch
):
    server, tmp_path = configured_server
    server.server_values["/control/gains/p"] = 2.75
    server.node_registry = {
        "/node_a": ManagedNodeRecord(
            "/node_a",
            ["/control/gains/p"],
            {"/control/gains/p": 1.5},
        ),
    }
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda node_fq_name, parameter_names: {"/control/gains/p": 2.75},
    )

    save_request = SimpleNamespace(
        file="fresh-readback.yaml", set_as_default=False, overwrite=True
    )
    save_response = SimpleNamespace(success=False, message="", file="")
    result = server.save_parameters_callback(save_request, save_response)

    assert result.success, result.message
    assert server.node_registry["/node_a"].values["/control/gains/p"] == pytest.approx(
        2.75
    )
    saved_yaml = yaml.safe_load(
        (
            tmp_path
            / "iii_drone"
            / "parameter_sets"
            / "sim"
            / "snapshots"
            / "fresh-readback.yaml"
        ).read_text()
    )
    assert saved_yaml["/**"]["ros__parameters"]["/control/gains/p"] == pytest.approx(
        2.75
    )


def test_server_save_retries_transient_stale_parameter_readback(
    configured_server, monkeypatch
):
    server, _ = configured_server
    server.server_values["/control/gains/p"] = 2.75
    server.node_registry = {
        "/node_a": ManagedNodeRecord(
            "/node_a",
            ["/control/gains/p"],
            {"/control/gains/p": 1.5},
        ),
    }
    readbacks = iter(
        [
            {"/control/gains/p": 1.5},
            {"/control/gains/p": 2.75},
        ]
    )
    monkeypatch.setattr(server, "_call_get_parameters", lambda *args: next(readbacks))
    monkeypatch.setattr(
        "iii_drone_configuration.configuration_server_node.time.sleep", lambda _: None
    )

    save_request = SimpleNamespace(
        file="eventual-readback.yaml", set_as_default=False, overwrite=True
    )
    save_response = SimpleNamespace(success=False, message="", file="")
    result = server.save_parameters_callback(save_request, save_response)

    assert result.success, result.message


def test_server_set_parameter_from_gc_casts_applies_and_updates_runtime_snapshot(
    configured_server, monkeypatch
):
    server, tmp_path = configured_server
    server.node_registry = {
        "/node_a": ManagedNodeRecord(
            "/node_a", ["/control/gains/p"], {"/control/gains/p": 1.5}
        ),
    }

    updates = []

    def fake_set_parameter(node_fq_name, parameter_name, value):
        updates.append((node_fq_name, parameter_name, value))
        return True, ""

    monkeypatch.setattr(server, "_call_set_parameter", fake_set_parameter)
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda node_fq_name, parameter_names: {"/control/gains/p": 2.75},
    )

    request = SimpleNamespace(
        parameter_name="/control/gains/p", parameter_string_value="2.75"
    )
    response = SimpleNamespace(success=False, message="")
    result = server.set_parameter_from_gc_callback(request, response)

    assert result.success
    assert server.server_values["/control/gains/p"] == pytest.approx(2.75)
    assert updates == [("/node_a", "/control/gains/p", 2.75)]
    assert result.message.startswith("Runtime parameter snapshot updated: ")

    runtime_snapshot_file = result.message.rsplit(" ", 1)[-1]
    assert runtime_snapshot_file.startswith("snapshots/runtime_parameters_")
    assert server.current_parameter_file == runtime_snapshot_file
    assert _bootstrap_default_snapshot_file(tmp_path) == runtime_snapshot_file

    snapshot = yaml.safe_load(
        _snapshot_path(tmp_path, runtime_snapshot_file).read_text(encoding="utf-8")
    )
    ros_parameters = snapshot["/**"]["ros__parameters"]
    assert ros_parameters["/control/gains/p"] == pytest.approx(2.75)


def test_server_runtime_snapshot_uses_transaction_state_not_unrelated_registry_cache(
    configured_server, monkeypatch
):
    server, _ = configured_server
    server.node_registry = {
        "/node_a": ManagedNodeRecord(
            "/node_a",
            ["/control/gains/p", "/control/mode"],
            {"/control/gains/p": 1.5, "/control/mode": "stale"},
        ),
    }
    monkeypatch.setattr(server, "_call_set_parameter", lambda *args: (True, ""))
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda node_fq_name, parameter_names: {
            parameter_name: 2.75 if parameter_name == "/control/gains/p" else "stale"
            for parameter_name in parameter_names
        },
    )

    request = SimpleNamespace(
        parameter_name="/control/gains/p", parameter_string_value="2.75"
    )
    response = SimpleNamespace(success=False, message="")
    result = server.set_parameter_from_gc_callback(request, response)

    assert result.success, result.message
    assert result.message.startswith("Runtime parameter snapshot updated: ")


def test_server_runtime_snapshot_is_renamed_and_removed_when_values_match_boot(
    configured_server, monkeypatch
):
    server, tmp_path = configured_server
    server.node_registry = {
        "/node_a": ManagedNodeRecord(
            "/node_a",
            ["/control/mode", "/control/gains/p"],
            {"/control/mode": "auto", "/control/gains/p": 1.5},
        ),
    }
    generated_names = iter(
        [
            "runtime_parameters_first.yaml",
            "runtime_parameters_second.yaml",
            "runtime_parameters_third.yaml",
        ]
    )
    monkeypatch.setattr(
        server, "_new_runtime_snapshot_file_name", lambda: next(generated_names)
    )

    def fake_set_parameter(node_fq_name, parameter_name, value):
        server.node_registry[node_fq_name].values[parameter_name] = value
        return True, ""

    monkeypatch.setattr(server, "_call_set_parameter", fake_set_parameter)
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda node_fq_name, parameter_names: {
            parameter_name: server.node_registry[node_fq_name].values[parameter_name]
            for parameter_name in parameter_names
        },
    )

    def set_from_gc(parameter_name, value):
        request = SimpleNamespace(
            parameter_name=parameter_name, parameter_string_value=value
        )
        response = SimpleNamespace(success=False, message="")
        result = server.set_parameter_from_gc_callback(request, response)
        assert result.success, result.message
        return result

    first = set_from_gc("/control/mode", "manual")
    assert first.message.endswith("snapshots/runtime_parameters_first.yaml")
    assert _snapshot_path(tmp_path, "snapshots/runtime_parameters_first.yaml").exists()
    assert (
        _bootstrap_default_snapshot_file(tmp_path)
        == "snapshots/runtime_parameters_first.yaml"
    )

    second = set_from_gc("/control/gains/p", "2.0")
    assert second.message.endswith("snapshots/runtime_parameters_second.yaml")
    assert not _snapshot_path(
        tmp_path, "snapshots/runtime_parameters_first.yaml"
    ).exists()
    assert _snapshot_path(tmp_path, "snapshots/runtime_parameters_second.yaml").exists()
    assert (
        _bootstrap_default_snapshot_file(tmp_path)
        == "snapshots/runtime_parameters_second.yaml"
    )

    third = set_from_gc("/control/gains/p", "1.5")
    assert third.message.endswith("snapshots/runtime_parameters_third.yaml")
    assert not _snapshot_path(
        tmp_path, "snapshots/runtime_parameters_second.yaml"
    ).exists()
    assert _snapshot_path(tmp_path, "snapshots/runtime_parameters_third.yaml").exists()
    assert (
        _bootstrap_default_snapshot_file(tmp_path)
        == "snapshots/runtime_parameters_third.yaml"
    )

    restored = set_from_gc("/control/mode", "auto")
    assert (
        restored.message
        == "Runtime parameter snapshot removed; restored boot default parameter file"
    )
    assert not _snapshot_path(
        tmp_path, "snapshots/runtime_parameters_third.yaml"
    ).exists()
    assert _bootstrap_default_snapshot_file(tmp_path) == "tracked/default.yaml"
    assert server.current_parameter_file == "tracked/default.yaml"


def test_server_set_parameter_from_gc_rejects_constant_parameters(configured_server):
    server, _ = configured_server

    request = SimpleNamespace(
        parameter_name="/control/immutable_name", parameter_string_value="beta"
    )
    response = SimpleNamespace(success=False, message="")
    result = server.set_parameter_from_gc_callback(request, response)

    assert not result.success
    assert "boot-only" in result.message
    assert server.server_values["/control/immutable_name"] == "alpha"


def test_server_boot_parameter_is_persisted_without_live_application(configured_server):
    server, tmp_path = configured_server
    request = SimpleNamespace(
        parameter_name="/control/immutable_name", parameter_string_value="beta"
    )
    response = SimpleNamespace(success=False, message="", persisted_parameter_file="")

    result = server.set_boot_parameter_callback(request, response)

    assert result.success, result.message
    assert server.server_values["/control/immutable_name"] == "alpha"
    assert server._pending_boot_values == {"/control/immutable_name": "beta"}
    assert result.persisted_parameter_file.startswith("snapshots/runtime_parameters_")
    assert _bootstrap_default_snapshot_file(tmp_path) == result.persisted_parameter_file
    snapshot = yaml.safe_load(
        _snapshot_path(tmp_path, result.persisted_parameter_file).read_text(
            encoding="utf-8"
        )
    )
    assert snapshot["/**"]["ros__parameters"]["/control/immutable_name"] == "beta"

    pending = server.get_pending_boot_parameters_callback(
        SimpleNamespace(),
        SimpleNamespace(pending_parameters_yaml="", persisted_parameter_file=""),
    )
    assert yaml.safe_load(pending.pending_parameters_yaml) == {
        "/control/immutable_name": "beta"
    }


def test_server_pending_boot_activation_requires_fresh_matching_graph_readback(
    configured_server, monkeypatch
):
    server, tmp_path = configured_server
    request = SimpleNamespace(
        parameter_name="/control/immutable_name", parameter_string_value="beta"
    )
    staged = server.set_boot_parameter_callback(
        request,
        SimpleNamespace(success=False, message="", persisted_parameter_file=""),
    )
    assert staged.success, staged.message

    monkeypatch.setattr(
        server,
        "_get_node_fq_names",
        lambda: ["/node_a", server.get_fully_qualified_name()],
    )
    monkeypatch.setattr(
        server, "_call_list_parameters", lambda _node: ["/control/immutable_name"]
    )
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda _node, _names: {"/control/immutable_name": "beta"},
    )
    monkeypatch.setattr(server, "_call_set_parameter", lambda *_args: (True, ""))

    activated = server.activate_pending_boot_parameters_callback(
        SimpleNamespace(),
        SimpleNamespace(success=False, message="", activated_parameter_names=[]),
    )

    assert activated.success, activated.message
    assert activated.activated_parameter_names == ["/control/immutable_name"]
    assert server.server_values["/control/immutable_name"] == "beta"
    assert server._pending_boot_values == {}
    active_reference = _bootstrap_default_snapshot_file(tmp_path)
    assert active_reference == staged.persisted_parameter_file
    active_snapshot = yaml.safe_load(
        _snapshot_path(tmp_path, active_reference).read_text(encoding="utf-8")
    )
    assert (
        active_snapshot["/**"]["ros__parameters"]["/control/immutable_name"] == "beta"
    )

    session = server._require_tuning_store().status()
    assert session["active_values"]["/control/immutable_name"] == "beta"
    assert session["pending_boot_values"] == {}


def test_server_boot_parameter_path_rejects_nonconstant_parameter(configured_server):
    server, _ = configured_server
    result = server.set_boot_parameter_callback(
        SimpleNamespace(
            parameter_name="/control/gains/p", parameter_string_value="2.0"
        ),
        SimpleNamespace(success=False, message="", persisted_parameter_file=""),
    )

    assert result.success is False
    assert "not a constant parameter" in result.message


def test_server_set_parameter_from_gc_persists_a_value_no_running_node_declares(
    configured_server,
):
    # The server runs while the stack is stopped: a runtime-changeable value
    # is persisted in the active set and its node takes it when it starts.
    server, tmp_path = configured_server

    request = SimpleNamespace(
        parameter_name="/control/gains/p", parameter_string_value="2.75"
    )
    response = SimpleNamespace(success=False, message="")
    result = server.set_parameter_from_gc_callback(request, response)

    assert result.success, result.message
    assert "no running node declares it" in result.message
    assert server.server_values["/control/gains/p"] == pytest.approx(2.75)
    active = yaml.safe_load(
        _snapshot_path(tmp_path, server.current_parameter_file).read_text(encoding="utf-8")
    )
    assert active["/**"]["ros__parameters"]["/control/gains/p"] == pytest.approx(2.75)


def test_server_set_parameter_from_gc_reconciles_before_persisting_only(
    configured_server, monkeypatch
):
    server, _ = configured_server

    def fake_reconcile():
        server.node_registry["/mission/mission_executor/mission_executor"] = (
            ManagedNodeRecord(
                "/mission/mission_executor/mission_executor",
                ["/control/mode"],
                {"/control/mode": "auto"},
            )
        )

    # The node has just announced itself: it is reconciled before the value
    # would be persisted only, so it is set live.
    server.pending_node_notifications.add("/mission/mission_executor/mission_executor")
    monkeypatch.setattr(server, "reconcile_nodes", fake_reconcile)
    calls = []
    monkeypatch.setattr(server, "_call_set_parameter", lambda *args: calls.append(args) or (True, ""))
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda node_fq_name, parameter_names: {
            "/control/mode": "manual",
        },
    )

    request = SimpleNamespace(
        parameter_name="/control/mode", parameter_string_value="manual"
    )
    response = SimpleNamespace(success=False, message="")
    result = server.set_parameter_from_gc_callback(request, response)

    assert result.success
    assert "no running node declares it" not in result.message
    assert calls == [("/mission/mission_executor/mission_executor", "/control/mode", "manual")]
    assert server.server_values["/control/mode"] == "manual"


def test_server_batch_transaction_validates_applies_reads_persists_and_replays_atomically(
    configured_server, monkeypatch
):
    server, tmp_path = configured_server
    live = {
        "/node_a": {"/control/gains/p": 1.5, "/control/mode": "auto"},
        "/node_b": {"/control/gains/p": 1.5, "/control/mode": "auto"},
    }
    server.node_registry = {
        node: ManagedNodeRecord(node, sorted(values), dict(values))
        for node, values in live.items()
    }

    def set_value(node, name, value):
        live[node][name] = value
        return True, ""

    monkeypatch.setattr(server, "_call_set_parameter", set_value)
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda node, names: {name: live[node][name] for name in names},
    )
    raw = _transaction_request(
        request_id="batch-request-1",
        revision=0,
        edits=[
            {"node_id": "control", "name": "/control/gains/p", "value": 2.25},
            {"node_id": "control", "name": "/control/mode", "value": "manual"},
        ],
    )
    first = server.apply_configuration_transaction_callback(
        SimpleNamespace(request_json=raw),
        SimpleNamespace(success=False, message="", result_json=""),
    )
    result = json.loads(first.result_json)
    assert first.success and result["status"] == "committed"
    assert result["revision"] == 1
    assert all(values["/control/gains/p"] == 2.25 for values in live.values())
    assert all(values["/control/mode"] == "manual" for values in live.values())
    snapshot = yaml.safe_load(
        _snapshot_path(tmp_path, server.current_parameter_file).read_text()
    )
    assert snapshot["/**"]["ros__parameters"]["/control/gains/p"] == 2.25
    assert snapshot["/**"]["ros__parameters"]["/control/mode"] == "manual"

    replay = server.apply_configuration_transaction_callback(
        SimpleNamespace(request_json=raw),
        SimpleNamespace(success=False, message="", result_json=""),
    )
    assert replay.success
    assert json.loads(replay.result_json)["idempotent_replay"] is True

    stale = server.apply_configuration_transaction_callback(
        SimpleNamespace(
            request_json=_transaction_request(
                request_id="batch-request-stale",
                revision=0,
                edits=[
                    {
                        "node_id": "control",
                        "name": "/control/gains/p",
                        "value": 3.0,
                    }
                ],
            )
        ),
        SimpleNamespace(success=False, message="", result_json=""),
    )
    assert stale.success is False
    assert json.loads(stale.result_json)["reason"] == "stale expected revision"
    assert all(values["/control/gains/p"] == 2.25 for values in live.values())


def test_server_batch_sets_whole_numbers_in_the_schema_type(configured_server, monkeypatch):
    # A browser sends the double 3.0 as the JSON number 3 (field 2026-12-08:
    # matching_line_max_dist could not be set to 3.0 from the GUI). The value
    # takes the schema's type before it is set, persisted or journalled.
    server, tmp_path = configured_server
    live = {
        "/node_a": {
            "/control/gains/p": 1.5,
            "/perception/pl_mapper/weights": [1.0, 2.5, 3.5],
            "/perception/pl_mapper/ids": [1, 2, 3],
        },
    }
    server.node_registry = {
        node: ManagedNodeRecord(node, sorted(values), dict(values))
        for node, values in live.items()
    }
    set_calls = []

    def set_value(node, name, value):
        set_calls.append((name, value))
        live[node][name] = value
        return True, ""

    monkeypatch.setattr(server, "_call_set_parameter", set_value)
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda node, names: {name: live[node][name] for name in names},
    )
    raw = _transaction_request(
        request_id="whole-numbers",
        revision=0,
        edits=[
            {"node_id": "control", "name": "/control/gains/p", "value": 3},
            {"node_id": "control", "name": "/perception/pl_mapper/weights", "value": [1, 2, 4]},
            {"node_id": "control", "name": "/perception/pl_mapper/ids", "value": [4.0, 5]},
        ],
    )
    assert '"value":3}' in raw
    response = server.apply_configuration_transaction_callback(
        SimpleNamespace(request_json=raw),
        SimpleNamespace(success=False, message="", result_json=""),
    )

    assert response.success, response.message
    values = dict(set_calls)
    assert values["/control/gains/p"] == 3.0 and isinstance(values["/control/gains/p"], float)
    assert values["/perception/pl_mapper/weights"] == [1.0, 2.0, 4.0]
    assert all(isinstance(item, float) for item in values["/perception/pl_mapper/weights"])
    assert values["/perception/pl_mapper/ids"] == [4, 5]
    assert all(type(item) is int for item in values["/perception/pl_mapper/ids"])
    assert isinstance(server.server_values["/control/gains/p"], float)
    persisted = yaml.safe_load(
        _snapshot_path(tmp_path, server.current_parameter_file).read_text()
    )["/**"]["ros__parameters"]
    assert isinstance(persisted["/control/gains/p"], float)
    assert all(isinstance(item, float) for item in persisted["/perception/pl_mapper/weights"])


@pytest.mark.parametrize(
    "name, value, reason",
    [
        ("/control/gains/p", "3.0", "/control/gains/p takes a decimal number"),
        ("/control/gains/p", True, "/control/gains/p takes a decimal number"),
        ("/perception/pl_mapper/ids", [1, 2.5], "/perception/pl_mapper/ids[1] takes an integer"),
        ("/perception/pl_mapper/weights", 1.0, "/perception/pl_mapper/weights takes a list"),
        ("/control/enabled", 1, "/control/enabled takes true or false"),
        ("/control/mode", 3, "/control/mode takes a string"),
    ],
)
def test_server_batch_refuses_a_value_not_of_the_schema_type(
    configured_server, monkeypatch, name, value, reason
):
    server, _ = configured_server
    monkeypatch.setattr(
        server,
        "_call_set_parameter",
        lambda *_args: pytest.fail("a mistyped value must not reach a node"),
    )
    response = server.apply_configuration_transaction_callback(
        SimpleNamespace(
            request_json=_transaction_request(
                request_id=f"mistyped-{name}",
                revision=0,
                edits=[{"node_id": "control", "name": name, "value": value}],
            )
        ),
        SimpleNamespace(success=False, message="", result_json=""),
    )

    assert response.success is False
    assert reason in response.message
    assert server._require_tuning_store().status()["revision"] == 0


def test_server_sets_a_managed_parameter_in_its_schema_type(configured_server, monkeypatch):
    server, _ = configured_server
    client = SimpleNamespace(wait_for_service=lambda timeout_sec: True)
    monkeypatch.setattr(server, "create_client", lambda *args, **kwargs: client)
    monkeypatch.setattr(server, "destroy_client", lambda _: None)
    requests = []

    def fake_call_client(actual_client, request, timeout_sec):
        requests.append(request)
        return SimpleNamespace(results=[SimpleNamespace(successful=True, reason="")])

    monkeypatch.setattr(server, "_call_client", fake_call_client)

    assert server._call_set_parameter("/node_a", "/control/gains/p", 3) == (True, "")
    assert server._call_set_parameter("/node_a", "/perception/pl_mapper/weights", [1, 2]) == (True, "")
    assert server._call_set_parameter("/node_a", "/perception/pl_mapper/ids", [7.0]) == (True, "")
    success, message = server._call_set_parameter("/node_a", "/control/gains/p", "high")

    double, double_array, integer_array = (request.parameters[0].value for request in requests)
    assert double.type == ParameterType.PARAMETER_DOUBLE and double.double_value == 3.0
    assert double_array.type == ParameterType.PARAMETER_DOUBLE_ARRAY
    assert list(double_array.double_array_value) == [1.0, 2.0]
    assert integer_array.type == ParameterType.PARAMETER_INTEGER_ARRAY
    assert list(integer_array.integer_array_value) == [7]
    assert success is False and "takes a decimal number" in message
    assert len(requests) == 3


@pytest.fixture
def server_with_bool_array(monkeypatch, tmp_path):
    # The shared test schema plus a bool_array parameter (no production
    # parameter has one yet).
    schema = yaml.safe_load(TEST_SCHEMA_FILE.read_text(encoding="utf-8"))
    schema["control"]["axis_enabled"] = {"type": "bool_array", "value": [True, False, True]}
    schema_file = tmp_path / "bool_array_manifest.yaml"
    schema_file.write_text(yaml.safe_dump(schema, sort_keys=False), encoding="utf-8")
    monkeypatch.setenv("III_DRONE_SCHEMA_FILE", str(schema_file))
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("III_OPERATIONS_ROOT", str(tmp_path / ".iii/operations"))
    monkeypatch.setenv("III_TUNING_STATE_ROOT", str(tmp_path / ".iii/tuning"))
    monkeypatch.setenv("SIMULATION", "true")
    write_bootstrap_parameter_file(tmp_path)
    server = ConfigurationServer(
        node_name="configuration_server_bool_array_test",
        namespace="/configuration/configuration_server_bool_array_test",
    )
    assert server.initialized
    server.pending_node_notifications.clear()
    monkeypatch.setattr(server, "_running_parameter_nodes", lambda nodes: list(nodes))
    yield server, tmp_path
    server.begin_shutdown()
    server.destroy_node()


def test_server_sets_a_bool_array_as_booleans(server_with_bool_array, monkeypatch):
    server, tmp_path = server_with_bool_array
    name = "/control/axis_enabled"
    live = {"/node_a": {name: [True, False, True]}}
    server.node_registry = {
        node: ManagedNodeRecord(node, sorted(values), dict(values))
        for node, values in live.items()
    }
    set_calls = []

    def set_value(node, parameter, value):
        set_calls.append(value)
        live[node][parameter] = value
        return True, ""

    monkeypatch.setattr(server, "_call_set_parameter", set_value)
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda node, names: {item: live[node][item] for item in names},
    )

    def apply(request_id, value, revision):
        return server.apply_configuration_transaction_callback(
            SimpleNamespace(
                request_json=_transaction_request(
                    request_id=request_id,
                    revision=revision,
                    edits=[{"node_id": "control", "name": name, "value": value}],
                )
            ),
            SimpleNamespace(success=False, message="", result_json=""),
        )

    refused = apply("bool-array-ints", [1, 0, 1], 0)
    assert refused.success is False
    assert f"{name}[0] takes true or false" in refused.message
    assert set_calls == []

    response = apply("bool-array", [False, False, True], 0)
    assert response.success, response.message
    assert set_calls == [[False, False, True]]
    persisted = yaml.safe_load(
        _snapshot_path(tmp_path, server.current_parameter_file).read_text()
    )["/**"]["ros__parameters"]
    assert persisted[name] == [False, False, True]


def test_server_sends_a_bool_array_in_its_schema_type(server_with_bool_array, monkeypatch):
    server, _ = server_with_bool_array
    client = SimpleNamespace(wait_for_service=lambda timeout_sec: True)
    monkeypatch.setattr(server, "create_client", lambda *args, **kwargs: client)
    monkeypatch.setattr(server, "destroy_client", lambda _: None)
    requests = []

    def fake_call_client(actual_client, request, timeout_sec):
        requests.append(request)
        return SimpleNamespace(results=[SimpleNamespace(successful=True, reason="")])

    monkeypatch.setattr(server, "_call_client", fake_call_client)

    assert server._call_set_parameter("/node_a", "/control/axis_enabled", [True, False]) == (True, "")
    success, message = server._call_set_parameter("/node_a", "/control/axis_enabled", ["true"])

    value = requests[0].parameters[0].value
    assert value.type == ParameterType.PARAMETER_BOOL_ARRAY
    assert list(value.bool_array_value) == [True, False]
    assert success is False and "takes true or false" in message
    assert len(requests) == 1


def test_server_batch_failure_compensates_every_previously_updated_node_and_key(
    configured_server, monkeypatch
):
    server, _ = configured_server
    live = {
        "/node_a": {"/control/gains/p": 1.5, "/control/mode": "auto"},
        "/node_b": {"/control/gains/p": 1.5, "/control/mode": "auto"},
    }
    server.node_registry = {
        node: ManagedNodeRecord(node, sorted(values), dict(values))
        for node, values in live.items()
    }

    def set_value(node, name, value):
        if node == "/node_b" and name == "/control/mode" and value == "manual":
            return False, "mode rejected"
        live[node][name] = value
        return True, ""

    monkeypatch.setattr(server, "_call_set_parameter", set_value)
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda node, names: {name: live[node][name] for name in names},
    )
    response = server.apply_configuration_transaction_callback(
        SimpleNamespace(
            request_json=_transaction_request(
                request_id="batch-request-failure",
                revision=0,
                edits=[
                    {"node_id": "control", "name": "/control/gains/p", "value": 2.25},
                    {"node_id": "control", "name": "/control/mode", "value": "manual"},
                ],
            )
        ),
        SimpleNamespace(success=False, message="", result_json=""),
    )
    result = json.loads(response.result_json)
    assert response.success is False and result["status"] == "aborted"
    assert all(
        values == {"/control/gains/p": 1.5, "/control/mode": "auto"}
        for values in live.values()
    )
    status = server._require_tuning_store().status()
    assert status["revision"] == 0 and status["divergent"] is False


def test_server_failed_compensation_enters_divergent_fault_and_blocks_later_writes(
    configured_server, monkeypatch
):
    server, _ = configured_server
    live = {
        "/node_a": {"/control/gains/p": 1.5, "/control/mode": "auto"},
        "/node_b": {"/control/gains/p": 1.5, "/control/mode": "auto"},
    }
    server.node_registry = {
        node: ManagedNodeRecord(node, sorted(values), dict(values))
        for node, values in live.items()
    }
    allow_compensation = {"value": False}

    def set_value(node, name, value):
        if node == "/node_b" and name == "/control/mode" and value == "manual":
            return False, "mode rejected"
        if (
            not allow_compensation["value"]
            and node == "/node_a"
            and name == "/control/gains/p"
            and value == 1.5
        ):
            return False, "gain rollback rejected"
        live[node][name] = value
        return True, ""

    monkeypatch.setattr(server, "_call_set_parameter", set_value)
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda node, names: {name: live[node][name] for name in names},
    )
    first = server.apply_configuration_transaction_callback(
        SimpleNamespace(
            request_json=_transaction_request(
                request_id="batch-divergent",
                revision=0,
                edits=[
                    {"node_id": "control", "name": "/control/gains/p", "value": 2.25},
                    {"node_id": "control", "name": "/control/mode", "value": "manual"},
                ],
            )
        ),
        SimpleNamespace(success=False, message="", result_json=""),
    )

    result = json.loads(first.result_json)
    assert first.success is False and result["status"] == "divergent"
    status = server._require_tuning_store().status()
    assert status["divergent"] is True
    assert status["divergent_observations"] == result["observed_values"]

    blocked = server.apply_configuration_transaction_callback(
        SimpleNamespace(
            request_json=_transaction_request(
                request_id="batch-after-divergence",
                revision=0,
                edits=[
                    {"node_id": "control", "name": "/control/mode", "value": "manual"},
                ],
            )
        ),
        SimpleNamespace(success=False, message="", result_json=""),
    )
    assert blocked.success is False
    assert "configuration is divergent" in blocked.message
    assert blocked.result_json == ""

    allow_compensation["value"] = True
    server._retry_divergent_compensation()
    reconciled = server._require_tuning_store().status()
    assert reconciled["divergent"] is False
    assert all(
        values == {"/control/gains/p": 1.5, "/control/mode": "auto"}
        for values in live.values()
    )

    accepted = server.apply_configuration_transaction_callback(
        SimpleNamespace(
            request_json=_transaction_request(
                request_id="batch-after-reconciliation",
                revision=0,
                edits=[
                    {"node_id": "control", "name": "/control/gains/p", "value": 2.0},
                ],
            )
        ),
        SimpleNamespace(success=False, message="", result_json=""),
    )
    assert accepted.success is True
    assert json.loads(accepted.result_json)["status"] == "committed"


def test_server_rejects_noncanonical_and_unknown_batch_fields_before_mutation(
    configured_server,
):
    server, _ = configured_server
    request = {
        "schema": "iii.configuration-transaction-request/v1",
        "request_id": "hostile-request",
        "expected_revision": 0,
        "operator_id": "operator-test",
        "edits": [
            {"node_id": "control", "name": "/unknown/key", "value": 1},
        ],
    }
    response = server.apply_configuration_transaction_callback(
        SimpleNamespace(request_json=json.dumps(request, indent=2)),
        SimpleNamespace(success=False, message="", result_json=""),
    )
    assert response.success is False
    assert "canonical JSON" in response.message
    assert server._require_tuning_store().status()["session_id"] is None


def test_named_snapshot_save_and_arbitrary_download_are_non_destructive(
    configured_server,
):
    server, _ = configured_server
    original = server.current_parameter_file
    saved = server.save_parameters_callback(
        SimpleNamespace(
            file="operator-tuned.yaml", set_as_default=False, overwrite=False
        ),
        SimpleNamespace(success=False, message="", file=""),
    )

    downloaded = server.get_parameter_file_callback(
        SimpleNamespace(file=saved.file),
        SimpleNamespace(
            success=False,
            message="",
            parameter_yaml="",
            content_sha256="",
        ),
    )

    assert saved.success is True
    assert saved.file == "snapshots/operator-tuned.yaml"
    assert server.current_parameter_file == original
    assert downloaded.success is True
    assert yaml.safe_load(downloaded.parameter_yaml)["/**"]["ros__parameters"]
    assert len(downloaded.content_sha256) == 64
    assert server.current_parameter_file == original
    server._delete_runtime_snapshot_file(saved.file)
    assert _snapshot_path(configured_server[1], saved.file).is_file()


def test_server_shutdown_waits_for_inflight_reconcile_and_stops_the_walk(
    configured_server, monkeypatch
):
    # A reconcile pass still walking nodes when the process stops used
    # parameter clients whose handles were already destroyed (InvalidHandle,
    # exit code 1 on every stack stop).
    import threading
    import time

    server, _ = configured_server
    visited = []
    in_first_node = threading.Event()
    release_first_node = threading.Event()

    monkeypatch.setattr(server, "_get_node_fq_names", lambda: ["/node_a", "/node_b"])

    def slow_list_parameters(node_fq_name):
        visited.append(node_fq_name)
        if node_fq_name == "/node_a":
            in_first_node.set()
            release_first_node.wait(timeout=5.0)
        return []

    monkeypatch.setattr(server, "_call_list_parameters", slow_list_parameters)

    reconcile = threading.Thread(target=server.reconcile_nodes)
    reconcile.start()
    assert in_first_node.wait(timeout=5.0)

    shutdown = threading.Thread(target=server.begin_shutdown)
    shutdown.start()
    time.sleep(0.2)
    assert shutdown.is_alive(), "shutdown must wait for the in-flight pass"

    release_first_node.set()
    shutdown.join(timeout=5.0)
    reconcile.join(timeout=5.0)
    assert not shutdown.is_alive() and not reconcile.is_alive()
    assert visited == ["/node_a"]

    server.reconcile_nodes()
    assert visited == ["/node_a"]
    assert server._call_get_parameters("/node_a", ["/control/mode"]) is None


def test_server_serves_managed_parameters_only_to_the_managed_parameter_nodes(
    configured_server, monkeypatch
):
    """Only managed nodes may use III managed parameters: a node outside the
    system specification's parameter nodes is refused with a logged reason and
    gets no values (docs/runtime-launch-and-node-graph.md)."""
    server, _ = configured_server
    assert server.managed_parameter_nodes is None  # no list: every node, as before
    server.managed_parameter_nodes = frozenset({"/control/maneuver_controller/maneuver_controller"})
    updates, errors, refusals = [], [], []
    monkeypatch.setattr(
        server,
        "_get_node_fq_names",
        lambda: ["/control/maneuver_controller/maneuver_controller", "/arming_authority/arming_authority"],
    )
    monkeypatch.setattr(server, "_call_list_parameters", lambda node: ["/control/gains/p"])
    monkeypatch.setattr(server, "_call_get_parameters", lambda node, names: {"/control/gains/p": 9.0})
    monkeypatch.setattr(
        server, "_call_set_parameter", lambda node, name, value: (updates.append(node) or (True, ""))
    )
    class Logger:
        def error(self, text, *args, **kwargs):
            errors.append(text)

        def __getattr__(self, name):
            return lambda *args, **kwargs: None

    monkeypatch.setattr(server, "get_logger", lambda: Logger())
    monkeypatch.setattr(server._refusal_publisher, "publish", lambda msg: refusals.append(msg.data))

    server.reconcile_nodes()

    assert set(server.node_registry) == {"/control/maneuver_controller/maneuver_controller"}
    assert updates == ["/control/maneuver_controller/maneuver_controller"]
    assert list(server.refused_nodes) == ["/arming_authority/arming_authority"]
    assert any("not a managed parameter node" in text for text in errors)
    assert refusals and refusals[0].startswith("/arming_authority/arming_authority: node")
    # Refused once, not on every pass.
    server._last_full_graph_scan_monotonic = float("-inf")
    server.reconcile_nodes()
    assert len(refusals) == 1


def test_server_matches_node_names_however_they_are_spelled(configured_server, monkeypatch):
    server, _ = configured_server
    assert server.normalize_fq_name("control//maneuver_controller/") == "/control/maneuver_controller"
    server.managed_parameter_nodes = frozenset({"/custom_operation"})
    assert server.serves("custom_operation") and server.serves("//custom_operation/")
    assert not server.serves("/custom_operation_manager")
    monkeypatch.setenv("III_CONFIGURATION_MANAGED_PARAMETER_NODES", "/a/b, c")
    assert server._read_managed_parameter_nodes() == frozenset({"/a/b", "/c"})


def test_an_unset_managed_parameter_nodes_parameter_is_no_warning(configured_server, monkeypatch):
    # The system daemon passes the list in the environment only; the unset
    # parameter warned at every boot (SIM rehearsal 2026-12-10).
    server, _ = configured_server
    warnings = []

    class _Logger:
        def warn(self, message):
            warnings.append(message)

        warning = warn

        def info(self, message):
            pass

    monkeypatch.setattr(server, "get_logger", lambda: _Logger())
    monkeypatch.setenv("III_CONFIGURATION_MANAGED_PARAMETER_NODES", "/a/b")
    assert server._read_managed_parameter_nodes() == frozenset({"/a/b"})
    assert warnings == []


def _default_sync_request(
    *, request_id, revision, edits, expected_sha256, sections=None
):
    value = {
        "schema": "iii.configuration-default-sync-request/v1",
        "request_id": request_id,
        "expected_revision": revision,
        "operator_id": "iii-config-sync",
        "edits": edits,
        "expected_default_sha256": expected_sha256,
        "sections": sections,
    }
    return json.dumps(value, sort_keys=True, separators=(",", ":"))


def _sync_default(server, **kwargs):
    response = server.sync_default_parameter_set_callback(
        SimpleNamespace(request_json=_default_sync_request(**kwargs)),
        SimpleNamespace(success=False, message="", result_json=""),
    )
    return response, (json.loads(response.result_json) if response.result_json else None)


def _live_graph(server, monkeypatch, *, reject=None):
    live = {
        "/node_a": {"/control/gains/p": 1.5, "/control/gains/i": 0.3, "/control/mode": "auto"},
        "/node_b": {"/control/gains/p": 1.5, "/control/mode": "auto"},
    }
    server.node_registry = {
        node: ManagedNodeRecord(node, sorted(values), dict(values))
        for node, values in live.items()
    }

    def set_value(node, name, value):
        if reject is not None and reject(node, name, value):
            return False, "rejected by node"
        live[node][name] = value
        return True, ""

    monkeypatch.setattr(server, "_call_set_parameter", set_value)
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda node, names: {name: live[node][name] for name in names},
    )
    return live


def _sha256(path):
    import hashlib

    return hashlib.sha256(path.read_bytes()).hexdigest()


def test_default_sync_applies_live_values_persists_boot_values_and_selects_the_default(
    configured_server, monkeypatch
):
    server, tmp_path = configured_server
    live = _live_graph(server, monkeypatch)
    default = _snapshot_path(tmp_path, "tracked/default.yaml")
    document = yaml.safe_load(default.read_text())
    document["sensor"] = {"device": "/dev/ttyUSB0"}
    default.write_text(yaml.safe_dump(document, sort_keys=False))
    previous = default.read_bytes()
    # A GUI Apply made a runtime snapshot the active set.
    applied = server.apply_configuration_transaction_callback(
        SimpleNamespace(
            request_json=_transaction_request(
                request_id="gui-apply",
                revision=0,
                edits=[{"node_id": "control", "name": "/control/mode", "value": "manual"}],
            )
        ),
        SimpleNamespace(success=False, message="", result_json=""),
    )
    assert applied.success
    runtime_snapshot = server.current_parameter_file
    assert runtime_snapshot.startswith("snapshots/runtime_parameters_")

    response, result = _sync_default(
        server,
        request_id="sync-1",
        revision=1,
        expected_sha256=_sha256(default),
        edits=[
            {"name": "/control/gains/p", "value": 2.5},
            {"name": "/control/immutable_name", "value": "beta"},
            {"name": "/control/enabled", "value": False},
        ],
    )

    assert response.success, response.message
    assert result["status"] == "committed" and result["revision"] == 2
    assert result["live"] == ["/control/gains/p"]
    assert result["pending"] == ["/control/immutable_name"]
    # No running node declares it: persisted, taken by the node at its start.
    assert result["not_running"] == ["/control/enabled"]
    assert result["selected"] is True and result["set"] == "tracked/default.yaml"
    assert all(values["/control/gains/p"] == 2.5 for values in live.values())
    assert server.server_values["/control/immutable_name"] == "alpha"
    assert server._pending_boot_values == {"/control/immutable_name": "beta"}
    # The replaced default is kept byte for byte.
    assert _snapshot_path(tmp_path, result["snapshot"]).read_bytes() == previous
    assert result["snapshot"].startswith("snapshots/pre_sync_")
    written = yaml.safe_load(default.read_text())
    values = written["/**"]["ros__parameters"]
    assert values["/control/gains/p"] == 2.5
    assert values["/control/immutable_name"] == "beta"
    assert values["/control/enabled"] is False
    assert values["/control/mode"] == "manual"  # the earlier Apply stays
    assert written["sensor"] == {"device": "/dev/ttyUSB0"}
    assert _bootstrap_default_snapshot_file(tmp_path) == "tracked/default.yaml"
    assert server.current_parameter_file == "tracked/default.yaml"
    # The earlier active set is left in place as a copy.
    assert _snapshot_path(tmp_path, runtime_snapshot).is_file()
    status = server._require_tuning_store().status()
    assert status["pending_boot_values"] == {"/control/immutable_name": "beta"}
    assert status["last_result"]["persistence_reference"] == "tracked/default.yaml"

    # The session stays consistent: a later GUI Apply is accepted.
    later = server.apply_configuration_transaction_callback(
        SimpleNamespace(
            request_json=_transaction_request(
                request_id="gui-apply-2",
                revision=2,
                edits=[{"node_id": "control", "name": "/control/gains/p", "value": 3.0}],
            )
        ),
        SimpleNamespace(success=False, message="", result_json=""),
    )
    assert later.success, later.message


def test_default_sync_given_sections_replace_the_defaults_other_sections(
    configured_server, monkeypatch
):
    server, tmp_path = configured_server
    _live_graph(server, monkeypatch)
    default = _snapshot_path(tmp_path, "tracked/default.yaml")

    response, _result = _sync_default(
        server,
        request_id="sync-sections",
        revision=0,
        expected_sha256=_sha256(default),
        edits=[{"name": "/control/gains/p", "value": 2.0}],
        sections={"sensor": {"device": "/dev/ttyACM0"}},
    )

    assert response.success, response.message
    assert yaml.safe_load(default.read_text())["sensor"] == {"device": "/dev/ttyACM0"}


def test_default_sync_failure_compensates_and_restores_the_default_and_selector(
    configured_server, monkeypatch
):
    server, tmp_path = configured_server
    live = _live_graph(
        server,
        monkeypatch,
        reject=lambda node, name, value: node == "/node_b" and name == "/control/mode",
    )
    default = _snapshot_path(tmp_path, "tracked/default.yaml")
    selector = tmp_path / "iii_drone" / "profiles" / "sim.yaml"
    default_before, selector_before = default.read_bytes(), selector.read_bytes()

    response, result = _sync_default(
        server,
        request_id="sync-fails",
        revision=0,
        expected_sha256=_sha256(default),
        edits=[
            {"name": "/control/gains/p", "value": 2.5},
            {"name": "/control/mode", "value": "manual"},
            {"name": "/control/immutable_name", "value": "beta"},
        ],
    )

    assert response.success is False
    assert result["status"] == "aborted" and result["restored"] is True
    assert "rejected by node" in result["reason"]
    assert all(values["/control/gains/p"] == 1.5 for values in live.values())
    assert all(values["/control/mode"] == "auto" for values in live.values())
    assert server._pending_boot_values == {}
    assert default.read_bytes() == default_before
    assert selector.read_bytes() == selector_before
    assert result["snapshot"] is None
    assert not list((default.parent.parent / "snapshots").glob("pre_sync_*.yaml"))
    status = server._require_tuning_store().status()
    assert status["revision"] == 0 and status["divergent"] is False


@pytest.mark.parametrize("stale", ["revision", "default"])
def test_default_sync_refuses_a_plan_that_no_longer_matches(
    configured_server, monkeypatch, stale
):
    server, tmp_path = configured_server
    _live_graph(server, monkeypatch)
    default = _snapshot_path(tmp_path, "tracked/default.yaml")
    expected = _sha256(default)
    if stale == "default":
        default.write_text(default.read_text() + "\n# edited\n")
    before = default.read_bytes()

    response, result = _sync_default(
        server,
        request_id="sync-stale",
        revision=5 if stale == "revision" else 0,
        expected_sha256=expected,
        edits=[{"name": "/control/gains/p", "value": 2.5}],
    )

    assert response.success is False and result["status"] == "rejected"
    assert "plan again" in result["reason"]
    assert default.read_bytes() == before
    assert not (default.parent.parent / "snapshots").exists() or not list(
        (default.parent.parent / "snapshots").glob("pre_sync_*.yaml")
    )


def test_default_sync_rejects_noncanonical_or_extended_requests(configured_server):
    server, _ = configured_server
    for raw in (
        '{"schema": "iii.configuration-default-sync-request/v1"}',
        json.dumps(
            {
                "schema": "iii.configuration-default-sync-request/v1",
                "request_id": "x",
                "expected_revision": 0,
                "operator_id": "y",
                "edits": [],
                "expected_default_sha256": None,
                "sections": None,
            },
            sort_keys=True,
            separators=(",", ":"),
        ),
    ):
        response = server.sync_default_parameter_set_callback(
            SimpleNamespace(request_json=raw),
            SimpleNamespace(success=False, message="", result_json=""),
        )
        assert response.success is False and response.result_json == ""


def test_batch_steps_are_checked_against_the_values_the_batch_ends_with(
    configured_server, monkeypatch
):
    server, _ = configured_server
    live = _live_graph(server, monkeypatch)

    # i (max: p) is applied first; only the final p makes 5.0 valid.
    response = server.apply_configuration_transaction_callback(
        SimpleNamespace(
            request_json=_transaction_request(
                request_id="cross-constraint",
                revision=0,
                edits=[
                    {"node_id": "control", "name": "/control/gains/i", "value": 5.0},
                    {"node_id": "control", "name": "/control/gains/p", "value": 6.0},
                ],
            )
        ),
        SimpleNamespace(success=False, message="", result_json=""),
    )

    assert response.success, response.message
    assert live["/node_a"]["/control/gains/i"] == 5.0
    assert live["/node_a"]["/control/gains/p"] == 6.0


def test_a_boot_value_set_back_to_the_booted_value_is_no_longer_pending(
    configured_server, monkeypatch
):
    server, _ = configured_server
    _live_graph(server, monkeypatch)

    def apply(request_id, revision, value):
        return server.apply_configuration_transaction_callback(
            SimpleNamespace(
                request_json=_transaction_request(
                    request_id=request_id,
                    revision=revision,
                    edits=[
                        {"node_id": "control", "name": "/control/immutable_name", "value": value}
                    ],
                )
            ),
            SimpleNamespace(success=False, message="", result_json=""),
        )

    assert apply("boot-1", 0, "beta").success
    assert server._pending_boot_values == {"/control/immutable_name": "beta"}
    assert apply("boot-2", 1, "alpha").success
    assert server._pending_boot_values == {}
    # The runtime and the durable session agree, so further writes proceed.
    assert apply("boot-3", 2, "gamma").success


# -- An always-on, plain node ------------------------------------------------
#
# The configuration server is a boot-level entity of the system daemon: it runs
# whenever III is booted, also while the stack is stopped, and is restarted
# (with a backoff) when it exits.


def _apply(server, *, request_id, revision, edits):
    response = server.apply_configuration_transaction_callback(
        SimpleNamespace(
            request_json=_transaction_request(
                request_id=request_id, revision=revision, edits=edits
            )
        ),
        SimpleNamespace(success=False, message="", result_json=""),
    )
    return response, (json.loads(response.result_json) if response.result_json else None)


def _active_set_values(server):
    from iii_drone_configuration.schema_utils import resolve_active_parameter_file

    # What a managed node reads when it starts: the profile's active set.
    path = resolve_active_parameter_file(server._profile_name)
    return yaml.safe_load(path.read_text(encoding="utf-8"))["/**"]["ros__parameters"]


def test_the_server_is_a_plain_node_ready_once_constructed(configured_server):
    from rclpy.lifecycle import LifecycleNode

    server, _ = configured_server

    assert not isinstance(server, LifecycleNode)
    assert not hasattr(server, "trigger_configure")
    # Everything the lifecycle activation used to create exists at once.
    for service in (
        "apply_configuration_transaction_service",
        "sync_default_parameter_set_service",
        "get_configuration_session_service",
        "get_parameter_yaml_service",
        "activate_pending_boot_parameters_service",
    ):
        assert getattr(server, service) is not None, service
    assert server.reconcile_timer is not None
    assert server._require_tuning_store().status()["runtime_profile"] == "sim"

    published = []
    server._heartbeat_publisher = SimpleNamespace(publish=published.append)
    server.publish_heartbeat()
    assert published and published[-1].frame_id == "sim"

    # Initializing again changes nothing.
    server.initialize()
    assert server.initialized


def test_the_server_refuses_to_start_without_a_loadable_schema(monkeypatch, tmp_path):
    from iii_drone_configuration.configuration_server_node import (
        ConfigurationServerInitializationError,
    )

    monkeypatch.setenv("III_DRONE_SCHEMA_FILE", str(tmp_path / "missing_manifest.yaml"))
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("III_OPERATIONS_ROOT", str(tmp_path / ".iii/operations"))
    monkeypatch.setenv("III_TUNING_STATE_ROOT", str(tmp_path / ".iii/tuning"))
    monkeypatch.setenv("SIMULATION", "true")
    write_bootstrap_parameter_file(tmp_path)

    server = ConfigurationServer(
        node_name="configuration_server_broken_test",
        namespace="/configuration/configuration_server_broken_test",
        initialize=False,
    )
    try:
        with pytest.raises(ConfigurationServerInitializationError, match="sim"):
            server.initialize()
        assert not server.initialized
        assert server.apply_configuration_transaction_service is None
        assert server._heartbeat_publisher is None
    finally:
        server.begin_shutdown()
        server.destroy_node()


def test_a_stopping_server_finishes_the_write_in_progress_then_refuses_writes(
    configured_server,
):
    import threading

    server, _ = configured_server
    # A write in progress holds the state lock from start to end.
    in_write = threading.Event()
    finish_write = threading.Event()

    def write_in_progress():
        with server._state_lock:
            in_write.set()
            finish_write.wait(timeout=5.0)

    writer = threading.Thread(target=write_in_progress)
    writer.start()
    assert in_write.wait(timeout=5.0)

    closed = []
    closer = threading.Thread(target=lambda: closed.append(server.close_writes(timeout_sec=5.0)))
    closer.start()
    closer.join(timeout=0.3)
    assert closer.is_alive(), "close_writes must wait for the write in progress"
    assert not server._writes_closed

    finish_write.set()
    writer.join(timeout=5.0)
    closer.join(timeout=5.0)
    assert closed == [True] and server._writes_closed

    revision = server._require_tuning_store().status()["revision"]
    response, result = _apply(
        server,
        request_id="after-stop",
        revision=revision,
        edits=[{"node_id": "control", "name": "/control/gains/p", "value": 2.0}],
    )
    assert response.success is False and result is None
    assert "stopping" in response.message
    sync = server.sync_default_parameter_set_callback(
        SimpleNamespace(request_json="{}"),
        SimpleNamespace(success=False, message="", result_json=""),
    )
    assert sync.success is False and "stopping" in sync.message
    assert server._require_tuning_store().status()["revision"] == revision
    # Reads keep answering until the node is gone.
    session = server.get_configuration_session_callback(
        SimpleNamespace(), SimpleNamespace(success=False, message="", session_json="")
    )
    assert session.success


# Every parameter of the test schema, one value of each type and kind.
_STOPPED_STACK_EDITS = {
    "/control/gains/p": 4.0,
    "/control/gains/i": 0.5,
    "/control/mode": "manual",
    "/control/enabled": False,
    "/control/immutable_name": "gamma",
    "/perception/pl_mapper/weights": [0.5, 1.5, 2.5],
    "/perception/pl_mapper/ids": [4, 5],
}


def test_an_apply_with_the_stack_stopped_persists_every_parameter_for_the_nodes_start(
    configured_server, monkeypatch
):
    from iii_drone_configuration.tuning import BOOT_ONLY_MESSAGE, NOT_RUNNING_MESSAGE

    server, _ = configured_server
    assert set(_STOPPED_STACK_EDITS) == server.managed_keys
    # The stack is stopped: no managed node runs, so none declares anything.
    monkeypatch.setattr(server, "_get_node_fq_names", lambda: [server.get_fully_qualified_name()])
    calls = []

    def set_on_node(node, name, value):
        calls.append((node, name, value))
        # A running node refuses to change a constant (boot-only) value.
        return (False, "constant") if name == "/control/immutable_name" else (True, "")

    monkeypatch.setattr(server, "_call_set_parameter", set_on_node)

    response, result = _apply(
        server,
        request_id="stack-stopped",
        revision=0,
        edits=[
            {"node_id": "configuration", "name": name, "value": value}
            for name, value in _STOPPED_STACK_EDITS.items()
        ],
    )

    assert response.success, response.message
    assert result["status"] == "committed" and result["revision"] == 1
    messages = {item["name"]: item["message"] for item in result["results"]}
    assert messages == {
        name: BOOT_ONLY_MESSAGE if name == "/control/immutable_name" else NOT_RUNNING_MESSAGE
        for name in _STOPPED_STACK_EDITS
    }
    assert calls == []  # nothing to set live
    assert server._transaction_not_running == sorted(
        name for name in _STOPPED_STACK_EDITS if name != "/control/immutable_name"
    )
    # Every value is in the active set, which each node reads when it starts.
    assert _active_set_values(server) == pytest.approx(_STOPPED_STACK_EDITS)
    assert server._pending_boot_values == {"/control/immutable_name": "gamma"}

    # A node launched at III's next boot reads the active set at its
    # declaration, announces itself, and already holds the server's values.
    started = {
        name: value
        for name, value in _active_set_values(server).items()
        if name.startswith("/control/")
    }
    monkeypatch.setattr(server, "_call_list_parameters", lambda node: list(started))
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda node, names: {name: started[name] for name in names},
    )
    server.managed_node_notification_callback(SimpleNamespace(data="/control/node"))
    record = server.node_registry["/control/node"]
    assert record.values["/control/gains/p"] == 4.0
    assert record.values["/control/mode"] == "manual"
    # Every runtime-changeable value already agrees. The boot-only value is
    # pending until the start is confirmed; the node keeps the new one.
    assert [args[1] for args in calls] == ["/control/immutable_name"]
    assert record.values["/control/immutable_name"] == "gamma"


def test_a_snapshot_load_with_the_stack_stopped_is_persisted(configured_server, monkeypatch):
    server, tmp_path = configured_server
    monkeypatch.setattr(server, "_get_node_fq_names", lambda: [])
    snapshot = _snapshot_path(tmp_path, "snapshots/stopped.yaml")
    snapshot.parent.mkdir(parents=True, exist_ok=True)
    snapshot.write_text(
        yaml.safe_dump({"/**": {"ros__parameters": {"/control/gains/p": 3.25}}}),
        encoding="utf-8",
    )

    loaded = server.load_parameters_callback(
        SimpleNamespace(file="stopped.yaml", set_as_default=False),
        SimpleNamespace(success=False, message=""),
    )

    assert loaded.success, loaded.message
    # Held by the server, which sets it on each node when the node starts.
    assert server.server_values["/control/gains/p"] == 3.25
    assert server.current_parameter_file == "snapshots/stopped.yaml"


def test_a_divergence_left_when_the_stack_stopped_is_reconciled_from_the_persisted_values(
    configured_server, monkeypatch
):
    server, _ = configured_server
    live = {"/node_a": {"/control/gains/p": 1.5, "/control/mode": "auto"}}
    server.node_registry = {
        node: ManagedNodeRecord(node, sorted(values), dict(values))
        for node, values in live.items()
    }

    def set_value(node, name, value):
        if name == "/control/mode":
            return False, "mode rejected"
        if name == "/control/gains/p" and value == 1.5:
            return False, "rollback rejected"
        live[node][name] = value
        return True, ""

    monkeypatch.setattr(server, "_call_set_parameter", set_value)
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda node, names: {name: live[node][name] for name in names if node in live},
    )
    response, result = _apply(
        server,
        request_id="divergent-then-stopped",
        revision=0,
        edits=[
            {"node_id": "control", "name": "/control/gains/p", "value": 2.25},
            {"node_id": "control", "name": "/control/mode", "value": "manual"},
        ],
    )
    assert result["status"] == "divergent"

    # The stack stops: no node runs, so nothing live is left to set back.
    server.node_registry = {}
    live.clear()
    server._retry_divergent_compensation()

    status = server._require_tuning_store().status()
    assert status["divergent"] is False
    assert server.server_values["/control/gains/p"] == 1.5
    assert _active_set_values(server).get("/control/gains/p", 1.5) == 1.5


def _restart(monkeypatch, name):
    from iii_drone_configuration import configuration_server_node

    # The first server seeded the living tree. A second seed would reconcile
    # the active set against the installed (production) contract and drop the
    # test schema's parameters; production seeds against its own schema.
    monkeypatch.setattr(configuration_server_node, "seed_runtime_configuration", lambda profile: None)
    restarted = ConfigurationServer(
        node_name=name, namespace="/configuration/configuration_server"
    )
    assert restarted.initialized
    restarted.pending_node_notifications.clear()
    return restarted


def test_the_journal_stays_consistent_across_a_server_restart(configured_server, monkeypatch):
    server, _ = configured_server
    live = _live_graph(server, monkeypatch)
    response, result = _apply(
        server,
        request_id="before-restart",
        revision=0,
        edits=[
            {"node_id": "control", "name": "/control/gains/p", "value": 2.5},
            {"node_id": "control", "name": "/control/immutable_name", "value": "beta"},
        ],
    )
    assert response.success, response.message
    before = server._require_tuning_store().status()
    active_set = server.current_parameter_file
    assert server.close_writes(timeout_sec=1.0)
    server.begin_shutdown()

    restarted = _restart(monkeypatch, "configuration_server_restarted")
    try:
        after = restarted._require_tuning_store().status()
        for field in ("session_id", "revision", "wal_sequence", "wal_checksum", "pending_boot_values"):
            assert after[field] == before[field], field
        assert restarted.current_parameter_file == active_set
        assert restarted.server_values["/control/gains/p"] == 2.5
        # The boot-only value stays pending across the restart.
        assert restarted._pending_boot_values == {"/control/immutable_name": "beta"}
        journal = restarted._require_tuning_store().journal_batch(
            session_id=after["session_id"], after_sequence=0, limit=100
        )
        assert [entry["kind"] for entry in journal["entries"]][-2:] == ["prepared", "committed"]

        # The running nodes kept their values; the next batch continues the session.
        restarted.node_registry = {
            node: ManagedNodeRecord(node, sorted(values), dict(values))
            for node, values in live.items()
        }
        monkeypatch.setattr(restarted, "_call_set_parameter", lambda node, n, v: (live[node].__setitem__(n, v) or True, ""))
        monkeypatch.setattr(
            restarted,
            "_call_get_parameters",
            lambda node, names: {n: live[node][n] for n in names},
        )
        later, later_result = _apply(
            restarted,
            request_id="after-restart",
            revision=before["revision"],
            edits=[{"node_id": "control", "name": "/control/gains/p", "value": 3.0}],
        )
        assert later.success, later.message
        assert later_result["revision"] == before["revision"] + 1
    finally:
        restarted.begin_shutdown()
        restarted.destroy_node()


def test_a_batch_cut_off_before_its_commit_is_recovered_by_the_restarted_server(
    configured_server, monkeypatch
):
    server, _ = configured_server
    live = _live_graph(server, monkeypatch)

    class Killed(BaseException):
        """The process killed between the live apply and the journal commit."""

    def killed(*args, **kwargs):
        raise Killed()

    monkeypatch.setattr(server._require_tuning_store(), "commit", killed)
    with pytest.raises(Killed):
        _apply(
            server,
            request_id="killed",
            revision=0,
            edits=[{"node_id": "control", "name": "/control/gains/p", "value": 2.5}],
        )
    server.begin_shutdown()

    restarted = _restart(monkeypatch, "configuration_server_recovering")
    try:
        restarted.node_registry = {
            node: ManagedNodeRecord(node, sorted(values), dict(values))
            for node, values in live.items()
        }
        restarted._recover_prepared_transaction()
        status = restarted._require_tuning_store().status()
        assert status["divergent"] is False
        assert status["revision"] == 1
        assert status["last_result"]["status"] == "recovered-commit"
        assert status["active_values"]["/control/gains/p"] == 2.5
    finally:
        restarted.begin_shutdown()
        restarted.destroy_node()


def test_a_node_restarted_in_its_process_is_set_to_the_values_applied_while_the_stack_was_stopped(
    configured_server, monkeypatch
):
    # A stack stop/start keeps each node's process: the node declares the
    # values it was launched with and announces itself at its configure; the
    # server sets every runtime-changeable value applied in between.
    server, _ = configured_server
    monkeypatch.setattr(server, "_get_node_fq_names", lambda: [])
    response, result = _apply(
        server,
        request_id="stopped-then-started",
        revision=0,
        edits=[
            {"node_id": "control", "name": "/control/gains/p", "value": 4.0},
            {"node_id": "control", "name": "/control/mode", "value": "manual"},
        ],
    )
    assert response.success, response.message

    node = {"/control/gains/p": 1.5, "/control/mode": "auto"}

    def set_on_node(node_name, name, value):
        node[name] = value
        return True, ""

    monkeypatch.setattr(server, "_call_list_parameters", lambda name: list(node))
    monkeypatch.setattr(server, "_call_get_parameters", lambda name, names: {n: node[n] for n in names})
    monkeypatch.setattr(server, "_call_set_parameter", set_on_node)
    server.managed_node_notification_callback(SimpleNamespace(data="/control/node"))

    assert node == {"/control/gains/p": 4.0, "/control/mode": "manual"}
    assert server.node_registry["/control/node"].values == node


def _write_snapshot(tmp_path, name, values):
    snapshot = _snapshot_path(tmp_path, f"snapshots/{name}")
    snapshot.parent.mkdir(parents=True, exist_ok=True)
    snapshot.write_text(yaml.safe_dump({"/**": {"ros__parameters": values}}), encoding="utf-8")
    return snapshot


def _load(server, name, *, set_as_default=False):
    return server.load_parameters_callback(
        SimpleNamespace(file=name, set_as_default=set_as_default),
        SimpleNamespace(success=False, message=""),
    )


def test_a_loaded_snapshot_is_what_the_next_boot_reads(configured_server, monkeypatch):
    from iii_drone_configuration.schema_utils import resolve_active_parameter_file

    server, tmp_path = configured_server
    monkeypatch.setattr(server, "_get_node_fq_names", lambda: [])
    _write_snapshot(tmp_path, "field.yaml", {"/control/gains/p": 3.25, "/control/mode": "manual"})

    loaded = _load(server, "field.yaml")

    assert loaded.success, loaded.message
    assert server.current_parameter_file == "snapshots/field.yaml"
    # The active set the selector names exists and holds every durable value.
    active = resolve_active_parameter_file("sim")
    assert active.is_file() and active.name.startswith("runtime_parameters_")
    assert _active_set_values(server) == pytest.approx(server._effective_boot_values())
    assert _active_set_values(server)["/control/gains/p"] == 3.25
    assert server._runtime_snapshot_file_name == f"snapshots/{active.name}"
    server.begin_shutdown()

    # III boots again: the restarted server and every node read the loaded values.
    restarted = _restart(monkeypatch, "configuration_server_after_load")
    try:
        assert resolve_active_parameter_file("sim") == active
        assert restarted.server_values["/control/gains/p"] == 3.25
        assert restarted.server_values["/control/mode"] == "manual"
    finally:
        restarted.begin_shutdown()
        restarted.destroy_node()


def test_a_write_after_a_load_replaces_the_runtime_snapshot_it_kept(configured_server, monkeypatch):
    server, tmp_path = configured_server
    monkeypatch.setattr(server, "_get_node_fq_names", lambda: [])
    _write_snapshot(tmp_path, "field.yaml", {"/control/gains/p": 3.25})
    assert _load(server, "field.yaml").success
    kept = _snapshot_path(tmp_path, server._runtime_snapshot_file_name)
    assert kept.is_file()

    revision = server._require_tuning_store().status()["revision"]
    response, _result = _apply(
        server,
        request_id="after-load",
        revision=revision,
        edits=[{"node_id": "control", "name": "/control/gains/p", "value": 4.5}],
    )

    assert response.success, response.message
    assert not kept.exists()  # replaced, not leaked
    assert _active_set_values(server)["/control/gains/p"] == 4.5


def test_a_snapshot_loaded_as_default_holds_every_durable_value(configured_server, monkeypatch):
    server, tmp_path = configured_server
    monkeypatch.setattr(server, "_get_node_fq_names", lambda: [])
    partial = _write_snapshot(tmp_path, "partial.yaml", {"/control/gains/p": 2.0})

    loaded = _load(server, "partial.yaml", set_as_default=True)

    assert loaded.success, loaded.message
    assert _bootstrap_default_snapshot_file(tmp_path) == "snapshots/partial.yaml"
    values = yaml.safe_load(partial.read_text())["/**"]["ros__parameters"]
    assert values == pytest.approx(server._effective_boot_values())
    assert values["/control/gains/p"] == 2.0
    assert server._runtime_snapshot_file_name is None
    assert not list(_snapshot_path(tmp_path, "snapshots").glob("runtime_parameters_*.yaml"))


def test_the_active_set_is_never_deleted(configured_server):
    server, tmp_path = configured_server
    server._set_default_snapshot_file("snapshots/runtime_parameters_kept.yaml")
    kept = _write_snapshot(tmp_path, "runtime_parameters_kept.yaml", {"/control/gains/p": 1.5})

    server._delete_runtime_snapshot_file("snapshots/runtime_parameters_kept.yaml")

    assert kept.is_file()


def test_server_feeds_flight_records_the_active_set_and_every_write(
    configured_server, monkeypatch
):
    """flight_record_feed: the complete active set at start and after each
    change, one update document per terminal WAL record."""
    server, _ = configured_server
    published = {"active": [], "updates": []}
    monkeypatch.setattr(
        server._active_set_publisher, "publish",
        lambda message: published["active"].append(json.loads(message.data)),
    )
    monkeypatch.setattr(
        server._updates_publisher, "publish",
        lambda message: published["updates"].append(json.loads(message.data)),
    )
    # The start's document was published before the capture: publish again
    # only on a change.
    server._feed_active_set_key = None
    server._publish_flight_record_feed()
    assert len(published["active"]) == 1
    first = published["active"][0]
    assert first["schema"] == "iii.configuration-active-set/v1"
    assert first["values"]["/control/gains/p"] == pytest.approx(1.5)
    assert first["parameter_count"] == len(server.managed_keys)
    assert first["parameter_set"] == "tracked/default.yaml"
    assert first["source_file_sha256"]
    server._publish_flight_record_feed()
    assert len(published["active"]) == 1  # unchanged: not published again

    live = {"/node_a": {"/control/gains/p": 1.5, "/control/mode": "auto"}}
    server.node_registry = {
        node: ManagedNodeRecord(node, sorted(values), dict(values)) for node, values in live.items()
    }
    monkeypatch.setattr(server, "_call_set_parameter", lambda node, name, value: (live[node].__setitem__(name, value), (True, ""))[1])
    monkeypatch.setattr(server, "_call_get_parameters", lambda node, names: {name: live[node][name] for name in names})
    raw = json.dumps({
        "schema": "iii.configuration-transaction-request/v1",
        "request_id": "feed-1",
        "expected_revision": 0,
        "operator_id": "iii-gc-v2-browser",
        "edits": [{"node_id": "control", "name": "/control/gains/p", "value": 2.5}],
    }, sort_keys=True, separators=(",", ":"))
    response = server.apply_configuration_transaction_callback(
        SimpleNamespace(request_json=raw), SimpleNamespace(success=False, message="", result_json="")
    )
    assert response.success
    assert len(published["updates"]) == 1
    update = published["updates"][0]
    assert update["source"] == "gui"
    assert update["kind"] == "committed"
    assert update["changes"][0]["name"] == "/control/gains/p"
    assert update["changes"][0]["old"] == pytest.approx(1.5)
    assert update["changes"][0]["new"] == pytest.approx(2.5)
    assert update["changes"][0]["result"] == "applied_live"
    assert published["active"][-1]["values"]["/control/gains/p"] == pytest.approx(2.5)
    assert published["active"][-1]["revision"] == 1



# -- Boot-only values after a boot ------------------------------------------------
#
# A boot-only value is read only when a process starts. At the first start of
# the server in a new III boot every node process is launched from the active
# set, which holds the values written before: they are in force, not pending.


def _write_boot_only_value(server, monkeypatch, value="beta"):
    _live_graph(server, monkeypatch)
    response, result = _apply(
        server,
        request_id=f"boot-only-{value}",
        revision=server._require_tuning_store().status()["revision"],
        edits=[{"node_id": "control", "name": "/control/immutable_name", "value": value}],
    )
    assert response.success, response.message
    assert server._pending_boot_values == {"/control/immutable_name": value}


def _published_active_set(server):
    published = []
    server._active_set_publisher = SimpleNamespace(publish=published.append)
    server._feed_active_set_key = None
    server._publish_flight_record_feed()
    return json.loads(published[-1].data)


def _session_pending(server):
    response = server.get_configuration_session_callback(
        SimpleNamespace(), SimpleNamespace(success=False, message="", session_json="")
    )
    return json.loads(response.session_json)["pending_boot_values"]


def _service_pending(server):
    response = server.get_pending_boot_parameters_callback(
        SimpleNamespace(), SimpleNamespace(pending_parameters_yaml="", persisted_parameter_file="")
    )
    return yaml.safe_load(response.pending_parameters_yaml) or {}


def test_after_a_boot_the_boot_only_values_are_in_force_not_pending(configured_server, monkeypatch):
    server, tmp_path = configured_server
    monkeypatch.setenv("III_SYSTEM_BOOT_ID", "boot-1")
    _write_boot_only_value(server, monkeypatch)
    server.begin_shutdown()

    # III boots again (or the cold restart): a new boot identity.
    monkeypatch.setenv("III_SYSTEM_BOOT_ID", "boot-2")
    booted = _restart(monkeypatch, "configuration_server_booted")
    try:
        assert booted._pending_boot_values == {}
        assert _session_pending(booted) == {} and _service_pending(booted) == {}
        assert booted.server_values["/control/immutable_name"] == "beta"
        status = booted._require_tuning_store().status()
        assert status["active_values"]["/control/immutable_name"] == "beta"
        assert status["last_result"] is not None  # the session itself continues
        journal = booted._require_tuning_store().journal_batch(
            session_id=status["session_id"], after_sequence=0, limit=100
        )
        last = journal["entries"][-1]
        assert last["kind"] == "boot-confirmed" and last["request_id"] == "system-boot"
        from iii_drone_configuration import flight_record_feed

        [update] = list(flight_record_feed.update_documents([last], profile="sim", parameter_set="x"))
        assert update["source"] == "system"
        assert "III booted" in update["changes"][0]["message"]
        document = _published_active_set(booted)
        assert document["pending_boot_values"] == {}

        # The flight record of this boot: no parameters_pending_at_boot.
        flight = pytest.importorskip("iii_drone_supervision.flight_data.parameters")
        events = []
        record = SimpleNamespace(
            path=tmp_path / "flight",
            started_at=flight.layout.parse_iso8601(document["server_started_at"]),
            update=lambda **fields: None,
            event=lambda name, **fields: events.append(name),
        )
        recorder = flight.ParameterRecorder(lambda: record.started_at)
        recorder.attach(record)
        recorder.on_active_set(document)
        assert "parameters_recorded" in events
        assert "parameters_pending_at_boot" not in events

        # Nothing is left for the cold restart's confirmation either.
        activated = booted.activate_pending_boot_parameters_callback(
            SimpleNamespace(),
            SimpleNamespace(success=False, message="", activated_parameter_names=[]),
        )
        assert activated.success and activated.message == "No boot parameters are pending"
    finally:
        booted.begin_shutdown()
        booted.destroy_node()


def test_a_server_restart_within_the_boot_keeps_the_value_pending(configured_server, monkeypatch):
    server, _tmp_path = configured_server
    monkeypatch.setenv("III_SYSTEM_BOOT_ID", "boot-1")
    # The server's first start in this boot.
    server._confirm_pending_at_new_boot(server._require_tuning_store().status())
    _write_boot_only_value(server, monkeypatch)
    server.begin_shutdown()

    # The same boot: the nodes kept their processes and the old value.
    restarted = _restart(monkeypatch, "configuration_server_same_boot")
    try:
        assert restarted._pending_boot_values == {"/control/immutable_name": "beta"}
        assert _session_pending(restarted) == {"/control/immutable_name": "beta"}
        assert restarted.server_values["/control/immutable_name"] == "alpha"
    finally:
        restarted.begin_shutdown()
        restarted.destroy_node()


def test_without_a_boot_identity_nothing_is_confirmed(configured_server, monkeypatch):
    server, _tmp_path = configured_server
    _write_boot_only_value(server, monkeypatch)
    server.begin_shutdown()

    restarted = _restart(monkeypatch, "configuration_server_by_hand")
    try:
        assert restarted._pending_boot_values == {"/control/immutable_name": "beta"}
    finally:
        restarted.begin_shutdown()
        restarted.destroy_node()


def test_a_node_that_holds_another_boot_only_value_is_reported_pending(configured_server, monkeypatch):
    # Nodes start after the server: what they hold is checked as each one
    # appears, and a boot-only value a node really holds otherwise is pending.
    server, _tmp_path = configured_server
    node = {"/control/immutable_name": "gamma", "/control/mode": "auto"}

    def set_on_node(name_of_node, name, value):
        if name == "/control/immutable_name":
            return False, "constant"
        node[name] = value
        return True, ""

    monkeypatch.setattr(server, "_get_node_fq_names", lambda: ["/control/late_node"])
    monkeypatch.setattr(server, "_call_list_parameters", lambda name: list(node))
    monkeypatch.setattr(server, "_call_get_parameters", lambda name, names: {n: node[n] for n in names})
    monkeypatch.setattr(server, "_call_set_parameter", set_on_node)
    server.managed_node_notification_callback(SimpleNamespace(data="/control/late_node"))

    assert server._pending_boot_values == {}
    assert _service_pending(server) == {"/control/immutable_name": "alpha"}
    assert _session_pending(server) == {"/control/immutable_name": "alpha"}
    assert _published_active_set(server)["pending_boot_values"] == {"/control/immutable_name": "alpha"}
    refused = server.activate_pending_boot_parameters_callback(
        SimpleNamespace(), SimpleNamespace(success=False, message="", activated_parameter_names=[])
    )
    assert not refused.success and "/control/immutable_name" in refused.message

    # Its process starts again with the active set: in force, nothing pending.
    node["/control/immutable_name"] = "alpha"
    server.managed_node_notification_callback(SimpleNamespace(data="/control/late_node"))
    assert _service_pending(server) == {} and _session_pending(server) == {}



def test_a_declarer_that_is_not_running_takes_the_value_when_it_starts(configured_server, monkeypatch):
    # Workstation 2026-12-10 (E6): with the stack stopped, a value of the
    # behavior tree (a node hosted by the mission executor, gone while its
    # host is not active) aborted the batch: "rejected update: Service not
    # available". A declarer that is not running is never a refusal.
    server, _ = configured_server
    monkeypatch.setattr(
        server, "_running_parameter_nodes",
        ConfigurationServer._running_parameter_nodes.__get__(server),
    )
    server.node_registry = {
        "/node_a": ManagedNodeRecord("/node_a", ["/control/mode"], {"/control/mode": "auto"}),
        "/mission/behavior_tree/behavior_tree": ManagedNodeRecord(
            "/mission/behavior_tree/behavior_tree", ["/control/mode"], {"/control/mode": "auto"}),
    }
    # Only /node_a is in the graph; the hosted node left with its host.
    monkeypatch.setattr(server, "_get_node_fq_names", lambda: ["/node_a"])

    class _Client:
        def wait_for_service(self, timeout_sec):
            return True

    monkeypatch.setattr(server, "_parameter_client", lambda *_args: _Client())
    set_on = []
    monkeypatch.setattr(server, "_call_set_parameter",
                        lambda node, name, value: set_on.append(node) or (True, ""))
    monkeypatch.setattr(server, "_call_get_parameters", lambda node, names: {"/control/mode": "manual"})
    targets = []
    success, message = server._apply_shared_parameter_update(
        "/control/mode", "manual", require_targets=False, targets_out=targets)
    assert success, message
    assert set_on == ["/node_a"] and targets == ["/node_a"]
    assert "/mission/behavior_tree/behavior_tree" not in server.node_registry

    # Nothing running at all (a stopped stack): saved, set on no node.
    monkeypatch.setattr(server, "_get_node_fq_names", lambda: [])
    set_on.clear()
    success, message = server._apply_shared_parameter_update(
        "/control/mode", "auto", require_targets=False, targets_out=targets)
    assert success, message
    assert set_on == [] and targets == []


def test_declared_nodes_survive_a_restart_of_the_server(configured_server):
    # Workstation 2026-12-10 (E7): after a restart of the server the manifest
    # attributed parameters to stand-in groups until the nodes re-registered,
    # and an apply keyed on the earlier attribution was refused.
    server, _ = configured_server
    server.node_registry = {
        "/node_b": ManagedNodeRecord("/node_b", ["/control/gains/p", "/control/mode"],
                                     {"/control/gains/p": 1.5, "/control/mode": "auto"}),
    }

    def declared():
        response = server.get_declared_parameters_callback(
            SimpleNamespace(), SimpleNamespace(declared_parameters_yaml=""))
        return yaml.safe_load(response.declared_parameters_yaml)

    before = declared()
    assert before["/control/mode"] == ["/node_b"]
    # A restart: the registry starts empty and the recorded declarers are
    # read again from the durable state.
    server.node_registry = {}
    server._known_declarers = None
    assert declared() == before
    # A node that registers replaces what was recorded for its parameters.
    server.node_registry = {
        "/node_c": ManagedNodeRecord("/node_c", ["/control/mode"], {"/control/mode": "auto"}),
    }
    after = declared()
    assert after["/control/mode"] == ["/node_c"]
    assert after["/control/gains/p"] == ["/node_b"]


class _RecordingLogger:
    def __init__(self):
        self.lines = []

    def debug(self, text):
        self.lines.append(("debug", text))

    def info(self, text):
        self.lines.append(("info", text))

    def warn(self, text):
        self.lines.append(("warn", text))

    warning = warn

    def error(self, text):
        self.lines.append(("error", text))


def _reconcile_with_unreadable_node(server, monkeypatch, readable_at):
    """One node whose parameter reads fail until `readable_at` (monotonic s)."""
    logger = _RecordingLogger()
    clock = {"now": 100.0}
    monkeypatch.setattr(
        "iii_drone_configuration.configuration_server_node.time.monotonic",
        lambda: clock["now"],
    )
    monkeypatch.setattr(server, "get_logger", lambda: logger)
    monkeypatch.setattr(
        server, "_get_node_fq_names", lambda: ["/node_a", server.get_fully_qualified_name()]
    )
    monkeypatch.setattr(server, "_call_list_parameters", lambda _: ["/control/mode"])
    monkeypatch.setattr(
        server,
        "_call_get_parameters",
        lambda *_: None
        if clock["now"] < readable_at
        else {"/control/mode": server.server_values["/control/mode"]},
    )
    monkeypatch.setattr(server, "_call_set_parameter", lambda *_: (True, ""))

    def at(seconds):
        clock["now"] = seconds
        server.reconcile_nodes()
        return [line for line in logger.lines if "node_a" in line[1]]

    return at


def test_server_reconcile_a_node_not_ready_on_one_pass_is_not_a_warning(
    configured_server, monkeypatch
):
    # W7 early pass 2, soak: during a boot the server warned "could not read
    # the managed parameters of /mission/mission_executor/mission_executor"
    # for one pass while that node was still starting.
    server, _ = configured_server
    at = _reconcile_with_unreadable_node(server, monkeypatch, readable_at=115.0)
    at(100.0)
    at(110.0)
    lines = at(120.0)
    assert [level for level, _ in lines] == ["debug"]  # once per text, no warning, no "recovered"
    assert "/node_a" in server.node_registry


def test_server_reconcile_a_node_unreadable_past_the_grace_is_a_warning(
    configured_server, monkeypatch
):
    server, _ = configured_server
    at = _reconcile_with_unreadable_node(server, monkeypatch, readable_at=200.0)
    at(100.0)
    at(110.0)
    at(120.0)
    lines = at(130.0)
    assert [level for level, _ in lines] == ["debug", "warn"]
    assert "failing for 30 s" in lines[-1][1]
    lines = at(140.0)
    assert [level for level, _ in lines] == ["debug", "warn"]  # not repeated
    lines = at(200.0)
    assert [level for level, _ in lines] == ["debug", "warn", "info"]
    assert "recovered" in lines[-1][1]
