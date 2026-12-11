import os
import signal
import subprocess
import threading
import time
from pathlib import Path

import pytest
import yaml

from rcl_interfaces.srv import GetParameters
from rclpy import executors, lifecycle
from rclpy.node import Node
from rclpy.parameter import Parameter, parameter_value_to_python

from iii_drone_interfaces.srv import GetDeclaredParameters, LoadParameters, SaveParameters, SetParameterFromGC
from iii_drone_configuration.configuration_server_node import ConfigurationServer
from iii_drone_configuration.configuration_server_node import create_executor as create_server_executor
from iii_drone_configuration.configurator import Configurator

from conftest import TEST_SCHEMA_FILE, write_bootstrap_parameter_file


def wait_until(predicate, timeout=5.0, period=0.05, message="condition not met"):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(period)
    raise AssertionError(message)


DISCOVERY_TIMEOUT_SECONDS = 10.0


def _resolve_cpp_test_executable() -> Path:
    # colcon test passes the executable from whichever build base built it.
    configured = os.environ.get("III_CONFIGURATOR_MANAGED_TEST_NODE")
    if configured:
        return Path(configured)
    workspace_root = Path(__file__).resolve().parents[3]
    candidates = (
        workspace_root / "build" / "iii_drone_configuration" / "configurator_managed_test_node",
        workspace_root / "configurator_managed_test_node",
    )
    for candidate in candidates:
        if candidate.exists():
            return candidate
    return candidates[0]


class ExecutorHarness:
    def __init__(self, server):
        # The server's own executor (its blocking callbacks need its threads).
        self.executor = create_server_executor()
        self.nodes = []
        self.server = server
        self.executor.add_node(server)
        self._thread = threading.Thread(target=self.executor.spin, daemon=True)
        self._thread.start()

    def add_node(self, node):
        self.nodes.append(node)
        self.executor.add_node(node)

    def shutdown(self):
        managed_nodes = list(reversed(self.nodes))

        self.server.begin_shutdown()

        for node in managed_nodes:
            self.executor.remove_node(node)
        self.nodes.clear()

        self.executor.remove_node(self.server)
        self.executor.shutdown(timeout_sec=2.0)
        self._thread.join(timeout=2.0)

        for node in managed_nodes:
            configurator = getattr(node, "_test_configurator", None)
            if configurator is not None:
                configurator.cleanup()
            node.destroy_node()

        self.server.destroy_node()


def make_managed_node(node_cls, name):
    node = node_cls(name)
    configurator = Configurator(node)
    configurator.declare_parameters(
        ["/control/gains/p", "/control/gains/i", "/control/mode", "/control/immutable_name"],
        [Parameter.Type.DOUBLE, Parameter.Type.DOUBLE, Parameter.Type.STRING, Parameter.Type.STRING],
    )
    configurator.validate()
    node._test_configurator = configurator
    return node


def call_service(client_node, srv_type, service_name, request):
    client = client_node.create_client(srv_type, service_name)
    try:
        wait_until(lambda: client.wait_for_service(timeout_sec=0.1), timeout=5.0, message=f"{service_name} unavailable")
        future = client.call_async(request)
        try:
            future._set_executor(None)
        except Exception:
            pass
        def consume_completed_future(completed_future):
            try:
                completed_future.result()
            except Exception:
                pass

        future.add_done_callback(consume_completed_future)
        wait_until(lambda: future.done(), timeout=5.0, message=f"{service_name} call timed out")
        return future.result()
    finally:
        client_node.destroy_client(client)


def get_remote_parameter(client_node, node_fq_name, parameter_name):
    request = GetParameters.Request()
    request.names = [parameter_name]
    response = call_service(client_node, GetParameters, f"{node_fq_name}/get_parameters", request)
    return parameter_value_to_python(response.values[0])


@pytest.fixture
def running_graph(monkeypatch, tmp_path):
    monkeypatch.setenv("III_DRONE_SCHEMA_FILE", str(TEST_SCHEMA_FILE))
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("III_OPERATIONS_ROOT", str(tmp_path / "operations"))
    monkeypatch.setenv("SIMULATION", "true")
    write_bootstrap_parameter_file(tmp_path)

    server = ConfigurationServer(node_name="configuration_server_e2e", namespace="/configuration/configuration_server")
    assert server.initialized

    harness = ExecutorHarness(server)
    client_node = Node("configuration_e2e_client")
    harness.add_node(client_node)

    try:
        yield harness, server, client_node, tmp_path
    finally:
        harness.shutdown()


@pytest.mark.parametrize("node_cls", [Node, lifecycle.Node], ids=["node", "lifecycle_node"])
def test_python_managed_nodes_sync_and_late_join(running_graph, node_cls):
    harness, server, client_node, _ = running_graph

    node_a = make_managed_node(node_cls, f"py_managed_a_{node_cls.__name__.replace('.', '_')}")
    harness.add_node(node_a)
    wait_until(
        lambda: node_a.get_fully_qualified_name() in server.node_registry,
        timeout=DISCOVERY_TIMEOUT_SECONDS,
        message="node_a not discovered",
    )

    set_request = SetParameterFromGC.Request()
    set_request.parameter_name = "/control/gains/p"
    set_request.parameter_string_value = "4.5"
    set_response = call_service(
        client_node,
        SetParameterFromGC,
        "/configuration/configuration_server/set_parameter_from_gc",
        set_request,
    )
    assert set_response.success
    wait_until(lambda: node_a.get_parameter("/control/gains/p").value == pytest.approx(4.5), message="node_a not synced")

    node_b = make_managed_node(node_cls, f"py_managed_b_{node_cls.__name__.replace('.', '_')}")
    harness.add_node(node_b)
    wait_until(
        lambda: node_b.get_fully_qualified_name() in server.node_registry,
        timeout=DISCOVERY_TIMEOUT_SECONDS,
        message="node_b not discovered",
    )
    wait_until(lambda: node_b.get_parameter("/control/gains/p").value == pytest.approx(4.5), message="late join node not synced")

    declared_response = call_service(
        client_node,
        GetDeclaredParameters,
        "/configuration/configuration_server/get_declared_parameters",
        GetDeclaredParameters.Request(),
    )
    declared = yaml.safe_load(declared_response.declared_parameters_yaml)
    assert node_a.get_fully_qualified_name() in declared["/control/gains/p"]
    assert node_b.get_fully_qualified_name() in declared["/control/gains/p"]


@pytest.mark.parametrize("node_cls", [Node, lifecycle.Node], ids=["node", "lifecycle_node"])
def test_python_late_join_uses_new_default_after_runtime_state_is_saved(running_graph, node_cls):
    harness, server, client_node, _ = running_graph

    node_a = make_managed_node(node_cls, f"py_saved_default_a_{node_cls.__name__.replace('.', '_')}")
    harness.add_node(node_a)
    wait_until(
        lambda: node_a.get_fully_qualified_name() in server.node_registry,
        timeout=DISCOVERY_TIMEOUT_SECONDS,
        message="node_a not discovered",
    )

    set_request = SetParameterFromGC.Request()
    set_request.parameter_name = "/control/gains/p"
    set_request.parameter_string_value = "4.5"
    set_response = call_service(
        client_node,
        SetParameterFromGC,
        "/configuration/configuration_server/set_parameter_from_gc",
        set_request,
    )
    assert set_response.success
    wait_until(lambda: node_a.get_parameter("/control/gains/p").value == pytest.approx(4.5), message="node_a not synced")

    save_request = SaveParameters.Request()
    save_request.file = "saved_default.yaml"
    save_request.set_as_default = True
    save_request.overwrite = True
    save_response = call_service(
        client_node,
        SaveParameters,
        "/configuration/configuration_server/save_parameters",
        save_request,
    )
    assert save_response.success

    node_b = make_managed_node(node_cls, f"py_saved_default_b_{node_cls.__name__.replace('.', '_')}")
    harness.add_node(node_b)
    wait_until(
        lambda: node_b.get_fully_qualified_name() in server.node_registry,
        timeout=DISCOVERY_TIMEOUT_SECONDS,
        message="node_b not discovered",
    )
    wait_until(lambda: node_b.get_parameter("/control/gains/p").value == pytest.approx(4.5), message="late join node not using new default")


@pytest.mark.parametrize("node_cls", [Node, lifecycle.Node], ids=["node", "lifecycle_node"])
def test_python_managed_nodes_reject_invalid_updates_and_accept_snapshot_load(running_graph, node_cls):
    harness, server, client_node, tmp_path = running_graph

    node = make_managed_node(node_cls, f"py_snapshot_{node_cls.__name__.replace('.', '_')}")
    harness.add_node(node)
    wait_until(
        lambda: node.get_fully_qualified_name() in server.node_registry,
        timeout=DISCOVERY_TIMEOUT_SECONDS,
        message="managed node not discovered",
    )

    invalid_request = SetParameterFromGC.Request()
    invalid_request.parameter_name = "/control/gains/i"
    invalid_request.parameter_string_value = "9.0"
    invalid_response = call_service(
        client_node,
        SetParameterFromGC,
        "/configuration/configuration_server/set_parameter_from_gc",
        invalid_request,
    )
    assert not invalid_response.success
    assert node.get_parameter("/control/gains/i").value == pytest.approx(0.3)

    snapshot_path = tmp_path / "iii_drone" / "parameter_sets" / "sim" / "snapshots" / "e2e_snapshot.yaml"
    snapshot_path.parent.mkdir(parents=True, exist_ok=True)
    snapshot_path.write_text(
        yaml.safe_dump(
            {
                "/**": {
                    "ros__parameters": {
                        "/control/gains/p": 2.5,
                        "/control/gains/i": 1.0,
                        "/control/mode": "manual",
                    }
                }
            },
            sort_keys=False,
        )
    )

    load_request = LoadParameters.Request()
    load_request.file = "e2e_snapshot.yaml"
    load_request.set_as_default = False
    load_response = call_service(
        client_node,
        LoadParameters,
        "/configuration/configuration_server/load_parameters",
        load_request,
    )
    assert load_response.success
    wait_until(lambda: node.get_parameter("/control/gains/p").value == pytest.approx(2.5), message="snapshot p not loaded")
    wait_until(lambda: node.get_parameter("/control/mode").value == "manual", message="snapshot mode not loaded")
    assert node.get_parameter("/control/immutable_name").value == "alpha"


@pytest.mark.parametrize("cpp_node_type", ["node", "lifecycle"])
def test_cpp_managed_node_discovers_and_syncs_with_server(running_graph, cpp_node_type):
    harness, server, client_node, _ = running_graph

    executable = _resolve_cpp_test_executable()
    if not executable.exists() and not os.environ.get("III_CONFIGURATOR_MANAGED_TEST_NODE"):
        # colcon test names the executable it built; a plain pytest run of an
        # unbuilt checkout (a worktree) has none to start.
        pytest.skip(f"the C++ test node is not built in this checkout ({executable}): run colcon test, or "
                    "build iii_drone_configuration with --build-base <checkout>/build")
    assert executable.exists(), f"Missing C++ test executable at {executable}"

    node_name = f"cpp_managed_{cpp_node_type}"
    process = subprocess.Popen([str(executable), cpp_node_type, node_name], cwd=str(Path.cwd()))
    node_fq_name = f"/{node_name}"

    try:
        wait_until(lambda: node_fq_name in server.node_registry, timeout=10.0, message="cpp node not discovered")

        request = SetParameterFromGC.Request()
        request.parameter_name = "/control/gains/p"
        request.parameter_string_value = "6.25"
        response = call_service(
            client_node,
            SetParameterFromGC,
            "/configuration/configuration_server/set_parameter_from_gc",
            request,
        )
        assert response.success

        wait_until(
            lambda: get_remote_parameter(client_node, node_fq_name, "/control/gains/p") == pytest.approx(6.25),
            timeout=10.0,
            message="cpp node parameter not updated",
        )
    finally:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5.0)


def test_a_value_applied_with_no_node_running_is_taken_when_the_node_starts(running_graph):
    # The always-on server while the stack is stopped: no managed node runs.
    harness, server, client_node, _ = running_graph
    request = SetParameterFromGC.Request()
    request.parameter_name = "/control/gains/p"
    request.parameter_string_value = "4.75"
    response = call_service(
        client_node,
        SetParameterFromGC,
        "/configuration/configuration_server/set_parameter_from_gc",
        request,
    )
    assert response.success, response.message
    assert "no running node declares it" in response.message

    # The stack starts: the node declares, announces itself, and the server
    # sets the value applied while it was not running.
    node = make_managed_node(Node, "py_started_after_apply")
    harness.add_node(node)
    wait_until(
        lambda: node.get_parameter("/control/gains/p").value == pytest.approx(4.75),
        timeout=DISCOVERY_TIMEOUT_SECONDS,
        message="started node did not take the value applied while it was not running",
    )
    wait_until(
        lambda: node.get_fully_qualified_name() in server.node_registry,
        timeout=DISCOVERY_TIMEOUT_SECONDS,
        message="started node not discovered",
    )


def _server_process(tmp_path, *, namespace, schema=None):
    import sys

    environment = dict(os.environ)
    environment.update(
        {
            "III_DRONE_SCHEMA_FILE": str(schema or TEST_SCHEMA_FILE),
            "CONFIG_BASE_DIR": str(tmp_path),
            "III_OPERATIONS_ROOT": str(tmp_path / "operations"),
            "III_TUNING_STATE_ROOT": str(tmp_path / "tuning"),
            "SIMULATION": "true",
            "III_SYSTEM_PROFILE": "sim",
            "PYTHONUNBUFFERED": "1",
        }
    )
    return subprocess.Popen(
        [
            sys.executable,
            "-m",
            "iii_drone_configuration.configuration_server_node",
            "--ros-args",
            "-r",
            f"__ns:={namespace}",
        ],
        env=environment,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )


def test_the_server_process_reports_ready_and_stops_cleanly_on_sigterm(tmp_path):
    from std_msgs.msg import Header

    from iii_drone_configuration.configuration_server_node import HEARTBEAT_TOPIC

    write_bootstrap_parameter_file(tmp_path)
    namespace = "/configuration/process_test"
    heartbeats = []
    observer = Node("configuration_process_observer")
    observer.create_subscription(Header, HEARTBEAT_TOPIC, heartbeats.append, 10)
    executor = executors.SingleThreadedExecutor()
    executor.add_node(observer)
    process = _server_process(tmp_path, namespace=namespace)
    try:
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline and not heartbeats:
            executor.spin_once(timeout_sec=0.1)
            assert process.poll() is None, process.stdout.read()
        assert heartbeats, "no readiness heartbeat from the server process"
        assert heartbeats[-1].frame_id == "sim"
        # Ready means every service is up.
        from iii_drone_interfaces.srv import ApplyConfigurationTransaction

        client = observer.create_client(
            ApplyConfigurationTransaction, f"{namespace}/apply_configuration_transaction"
        )
        assert client.wait_for_service(timeout_sec=5.0)

        process.send_signal(signal.SIGTERM)
        assert process.wait(timeout=15.0) == 0
        output = process.stdout.read()
        assert "stopping" in output, output
    finally:
        if process.poll() is None:
            process.kill()
            process.wait(timeout=5.0)
        executor.remove_node(observer)
        observer.destroy_node()


def test_the_server_process_exits_with_an_error_when_it_cannot_load(tmp_path):
    write_bootstrap_parameter_file(tmp_path)
    process = _server_process(
        tmp_path, namespace="/configuration/broken_test", schema=tmp_path / "missing.yaml"
    )
    try:
        assert process.wait(timeout=30.0) == 1
        assert "could not start" in process.stdout.read()
    finally:
        if process.poll() is None:
            process.kill()
            process.wait(timeout=5.0)
