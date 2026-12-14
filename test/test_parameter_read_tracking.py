"""Runtime parameter-freshness check with real ROS (docs/configuration-system.md).

A probe changes a runtime-editable parameter of a running node through the
node's own set_parameters service and then polls the Configurator's
~/parameter_read_report until the node has read the parameter again. A node
that reads the value at every use passes within a few seconds; a value read
once at configure stays listed as stale and as read once.

Both Configurator implementations are probed: an in-process Python node and
the C++ configurator_managed_test_node in its own process.
"""

import json
import os
import signal
import subprocess
import threading
import time
from pathlib import Path

import pytest

from rcl_interfaces.srv import SetParameters
from rclpy import executors
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger

from iii_drone_configuration.configuration import ConfigurationEntry
from iii_drone_configuration.configurator import Configurator
from iii_drone_configuration.parameter_read_report import collect_reports, summarize

from conftest import TEST_SCHEMA_FILE

PROBE_TIMEOUT_S = 5.0
FRESH = "/control/gains/p"
READ_ONCE = "/control/gains/i"
MANAGED = ["/control/gains/p", "/control/gains/i", "/control/mode", "/control/immutable_name"]


def wait_until(predicate, timeout=5.0, period=0.05, message="condition not met"):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(period)
    raise AssertionError(message)


def call_service(client_node, srv_type, service_name, request, timeout=5.0):
    client = client_node.create_client(srv_type, service_name)
    try:
        wait_until(lambda: client.wait_for_service(timeout_sec=0.1), timeout=10.0, message=f"{service_name} unavailable")
        future = client.call_async(request)
        wait_until(future.done, timeout=timeout, message=f"{service_name} call timed out")
        return future.result()
    finally:
        client_node.destroy_client(client)


def read_report(client_node, node_fqn):
    response = call_service(client_node, Trigger, f"{node_fqn}/parameter_read_report", Trigger.Request())
    assert response.success
    return json.loads(response.message)


def entry(report, name):
    return next(item for item in report["parameters"] if item["name"] == name)


def set_remote(client_node, node_fqn, name, value):
    request = SetParameters.Request()
    request.parameters = [Parameter(name, value=value).to_parameter_msg()]
    response = call_service(client_node, SetParameters, f"{node_fqn}/set_parameters", request)
    assert response.results[0].successful, response.results[0].reason


def probe_reread(client_node, node_fqn, name, value, timeout=PROBE_TIMEOUT_S):
    """Change name on the node and wait for the node to read it again; returns the delay."""
    before = entry(read_report(client_node, node_fqn), name)["changes"]
    started = time.monotonic()
    set_remote(client_node, node_fqn, name, value)
    last = None
    while time.monotonic() - started < timeout:
        last = read_report(client_node, node_fqn)
        item = entry(last, name)
        if item["changes"] > before and item["read_since_change"]:
            return time.monotonic() - started
        time.sleep(0.1)
    raise AssertionError(f"{node_fqn} did not read {name} again within {timeout} s: {json.dumps(last)}")


def assert_stale_read_once(client_node, node_fqn):
    set_remote(client_node, node_fqn, READ_ONCE, 0.2)
    time.sleep(1.0)
    report = read_report(client_node, node_fqn)
    assert READ_ONCE in report["stale_after_change"], report
    assert READ_ONCE in report["read_once"], report
    assert FRESH not in report["stale_after_change"], report
    item = entry(report, READ_ONCE)
    assert item["reads"] == 1 and item["changes"] >= 1 and not item["read_since_change"]
    assert entry(report, "/control/immutable_name")["constant"] is True
    return report


class Spinner:
    def __init__(self, *nodes):
        # Single-threaded: rclpy's MultiThreadedExecutor (a thread per CPU)
        # held the test process's GIL for seconds at a time (N63).
        self.executor = executors.SingleThreadedExecutor()
        for node in nodes:
            self.executor.add_node(node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def shutdown(self):
        self.executor.shutdown(timeout_sec=2.0)
        self.thread.join(timeout=2.0)


@pytest.fixture
def schema_env(monkeypatch):
    monkeypatch.setenv("III_DRONE_SCHEMA_FILE", str(TEST_SCHEMA_FILE))


def test_python_configurator_node_rereads_after_change(schema_env):
    node = Node("py_freshness_probe_target")
    configurator = Configurator(node)
    configurator.declare_parameters(MANAGED, [Parameter.Type.DOUBLE, Parameter.Type.DOUBLE, Parameter.Type.STRING, Parameter.Type.STRING])
    configurator.validate()
    # The fresh reader goes through a derived view, the stale one is read once.
    view = configurator.create_configuration("gains", [ConfigurationEntry(FRESH, Parameter.Type.DOUBLE)])
    gain_i_read_once = configurator.get_parameter(READ_ONCE).value
    assert gain_i_read_once == pytest.approx(0.3)
    node.create_timer(0.1, lambda: view.get_parameter(FRESH).value)

    client = Node("py_freshness_probe")
    spinner = Spinner(node, client)
    try:
        node_fqn = node.get_fully_qualified_name()
        delay = probe_reread(client, node_fqn, FRESH, 2.5)
        assert delay < PROBE_TIMEOUT_S
        report = assert_stale_read_once(client, node_fqn)
        assert report["implementation"] == "python"

        # The reporting tool sees the node and lists the stale parameter.
        reporter = Node("py_freshness_reporter")
        try:
            reports = collect_reports(reporter, timeout_s=3.0, discovery_s=1.0)
        finally:
            reporter.destroy_node()
        assert node_fqn in reports
        stale_lines = "\n".join(summarize({node_fqn: reports[node_fqn]}, "stale"))
        assert READ_ONCE in stale_lines and FRESH not in stale_lines
        assert READ_ONCE in "\n".join(summarize({node_fqn: reports[node_fqn]}, "read-once"))
    finally:
        spinner.shutdown()
        configurator.cleanup()
        client.destroy_node()
        node.destroy_node()


def _cpp_test_node() -> Path:
    """The C++ test node colcon test names, or the one built in this checkout."""
    configured = os.environ.get("III_CONFIGURATOR_MANAGED_TEST_NODE")
    if configured:
        assert Path(configured).exists(), f"Missing C++ test executable at {configured}"
        return Path(configured)
    built = Path(__file__).resolve().parents[3] / "build" / "iii_drone_configuration" / "configurator_managed_test_node"
    if not built.exists():
        pytest.skip(f"the C++ test node is not built in this checkout ({built}): run colcon test, or build "
                    "iii_drone_configuration with --build-base <checkout>/build")
    return built


@pytest.mark.parametrize("node_type", ["node", "lifecycle"])
def test_cpp_configurator_node_rereads_after_change(schema_env, node_type):
    name = f"cpp_freshness_probe_target_{node_type}"
    process = subprocess.Popen(
        [str(_cpp_test_node()), node_type, name, "freshness"],
        env=dict(os.environ),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    client = Node(f"cpp_freshness_probe_{node_type}")
    spinner = Spinner(client)
    try:
        node_fqn = f"/{name}"
        wait_until(
            lambda: any(n == f"{node_fqn}/parameter_read_report" for n, _ in client.get_service_names_and_types()),
            timeout=15.0,
            message=f"{node_fqn} did not come up",
        )
        delay = probe_reread(client, node_fqn, FRESH, 2.5)
        assert delay < PROBE_TIMEOUT_S
        report = assert_stale_read_once(client, node_fqn)
        assert report["implementation"] == "cpp"
        assert report["node"] == node_fqn
    finally:
        spinner.shutdown()
        client.destroy_node()
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
