"""The configuration server holds arming around every ground-only write (arming audit D2).

Every ground-only write path, whoever calls it (the GUI and ``iii`` through
the Runtime API, the cold restart's activation, ``iii config sync``, the MCP,
``ros2 service call``): a hold of its own while it runs, released after, also
when it fails. With the authority unreachable it is refused and changes
nothing. A live write holds nothing (it may run in a mission, which arms the
vehicle itself) and runs whether the authority is reachable or not.
"""

from types import SimpleNamespace
import json

import pytest

from iii_drone_configuration import arming_hold
# The real client (every server a test builds gets conftest's fake instead).
from iii_drone_configuration.arming_hold import ConfigurationArmingHolds as RealArmingHolds
from iii_drone_configuration.configuration_server_node import ConfigurationServer

from conftest import TEST_SCHEMA_FILE, write_bootstrap_parameter_file
from test_configuration_server import _transaction_request


@pytest.fixture
def server(monkeypatch, tmp_path):
    monkeypatch.setenv("III_DRONE_SCHEMA_FILE", str(TEST_SCHEMA_FILE))
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("III_OPERATIONS_ROOT", str(tmp_path / ".iii/operations"))
    monkeypatch.setenv("III_TUNING_STATE_ROOT", str(tmp_path / ".iii/tuning"))
    monkeypatch.setenv("SIMULATION", "true")
    write_bootstrap_parameter_file(tmp_path)
    node = ConfigurationServer(node_name="configuration_server_arming_test",
                               namespace="/configuration/configuration_server_arming_test")
    node.pending_node_notifications.clear()
    yield node
    node.begin_shutdown()
    node.destroy_node()


def _observe(server, monkeypatch, method):
    """What the server held while ``method`` ran."""
    seen = []
    original = getattr(server, method)

    def observed(*args, **kwargs):
        seen.append(dict(server.arming_holds.active))
        return original(*args, **kwargs)

    monkeypatch.setattr(server, method, observed)
    return seen


def _batch(name, value, request_id="r-1"):
    return SimpleNamespace(request_json=_transaction_request(
        request_id=request_id, revision=0, edits=[{"node_id": "configuration", "name": name, "value": value}]))


def _response(**fields):
    return SimpleNamespace(success=False, message="", **fields)


WRITES = {
    "apply_configuration_transaction_boot_only": (
        "apply_configuration_transaction_callback", "_execute_configuration_transaction",
        lambda: (_batch("/control/immutable_name", "beta"), _response(result_json="")),
    ),
    "apply_configuration_transaction": (
        "apply_configuration_transaction_callback", "_execute_configuration_transaction",
        lambda: (_batch("/control/gains/p", 2.0), _response(result_json="")),
    ),
    "set_parameter_from_gc": (
        "set_parameter_from_gc_callback", "_legacy_transaction",
        lambda: (SimpleNamespace(parameter_name="/control/gains/p", parameter_string_value="2.0"), _response()),
    ),
    "set_boot_parameter": (
        "set_boot_parameter_callback", "_legacy_transaction",
        lambda: (SimpleNamespace(parameter_name="/control/immutable_name", parameter_string_value="beta"),
                 _response(persisted_parameter_file="")),
    ),
    "load_parameters": (
        "load_parameters_callback", "_normalize_parameter_file_reference",
        lambda: (SimpleNamespace(file="tracked/default.yaml", set_as_default=False), _response()),
    ),
    "sync_default_parameter_set": (
        "sync_default_parameter_set_callback", "_sync_default_parameter_set",
        lambda: (SimpleNamespace(request_json="{}"), _response(result_json="")),
    ),
}


GROUND_ONLY = [
    "apply_configuration_transaction_boot_only", "set_boot_parameter", "load_parameters", "sync_default_parameter_set",
]
LIVE = ["apply_configuration_transaction", "set_parameter_from_gc"]


@pytest.mark.parametrize("operation", GROUND_ONLY)
def test_every_ground_only_write_holds_arming_while_it_runs_and_releases_after(server, monkeypatch, operation):
    callback, inner, request = WRITES[operation]
    if operation == "sync_default_parameter_set":
        monkeypatch.setattr(server, "_parse_default_sync_request", lambda raw: {})
    seen = _observe(server, monkeypatch, inner)
    getattr(server, callback)(*request())
    service = operation.removesuffix("_boot_only")
    owner = f"configuration_server/{service}/1"
    assert seen and owner in seen[0], seen
    assert server.arming_holds.active == {}
    assert server.arming_holds.log[-1] == ("release", owner)


def test_the_activation_of_pending_boot_values_holds_arming(server, monkeypatch):
    staged = server.set_boot_parameter_callback(
        SimpleNamespace(parameter_name="/control/immutable_name", parameter_string_value="beta"),
        _response(persisted_parameter_file=""),
    )
    assert staged.success, staged.message
    seen = _observe(server, monkeypatch, "reconcile_nodes")
    server.activate_pending_boot_parameters_callback(SimpleNamespace(), _response(activated_parameter_names=[]))
    assert seen and "configuration_server/activate_pending_boot_parameters/2" in seen[0]
    assert server.arming_holds.active == {}


@pytest.mark.parametrize("operation", LIVE)
def test_a_live_write_holds_nothing(server, monkeypatch, operation):
    """A live write may run in a mission, which arms the vehicle itself (Leave Cable)."""
    callback, inner, request = WRITES[operation]
    ran = _observe(server, monkeypatch, inner)
    getattr(server, callback)(*request())
    assert ran == [{}]
    assert server.arming_holds.log == [] and server.arming_holds.waited == []


def test_a_write_that_fails_still_releases_its_hold(server, monkeypatch):
    def broken(*_args, **_kwargs):
        raise RuntimeError("node service timed out")

    monkeypatch.setattr(server, "_execute_configuration_transaction", broken)
    response = server.apply_configuration_transaction_callback(
        *WRITES["apply_configuration_transaction_boot_only"][2]())
    assert response.success is False and "timed out" in response.message
    assert server.arming_holds.active == {}


def test_reads_and_snapshot_saves_hold_nothing(server):
    server.get_parameter_yaml_callback(SimpleNamespace(), SimpleNamespace(yaml=""))
    server.save_parameters_callback(
        SimpleNamespace(file="", set_as_default=False, overwrite=False),
        SimpleNamespace(success=False, message="", file=""),
    )
    assert server.arming_holds.log == []


def test_overlapping_writes_have_their_own_holds(server):
    holds = server.arming_holds
    first = holds.acquire("apply_configuration_transaction", "a")
    second = holds.acquire("apply_configuration_transaction", "b")
    holds.release(first)
    assert holds.active == {second: "b"}


# -- an unreachable authority -----------------------------------------------------------


@pytest.mark.parametrize("operation", ["set_boot_parameter", "load_parameters", "sync_default_parameter_set"])
def test_a_ground_only_write_is_refused_and_changes_nothing_without_the_authority(server, monkeypatch, operation):
    callback, inner, request = WRITES[operation]
    server.arming_holds.reachable = False
    ran = _observe(server, monkeypatch, inner)
    response = getattr(server, callback)(*request())
    assert response.success is False
    assert response.message.startswith("arming cannot be held for this write")
    assert ran == [] and server.arming_holds.log == []
    # It waited for an authority that may be restarting (the cold restart).
    assert server.arming_holds.waited == [arming_hold.REACHABLE_WAIT_S]


def test_a_batch_with_a_boot_only_value_is_ground_only(server, monkeypatch):
    server.arming_holds.reachable = False
    ran = _observe(server, monkeypatch, "_execute_configuration_transaction")
    response = server.apply_configuration_transaction_callback(
        _batch("/control/immutable_name", "beta"), _response(result_json=""))
    assert response.success is False and "arming cannot be held" in response.message
    assert ran == []


@pytest.mark.parametrize("operation", LIVE)
def test_a_live_write_runs_without_the_authority(server, monkeypatch, operation):
    """D10: live tuning (PX4 Hold or an active mission) is never blocked; it runs unheld."""
    callback, inner, request = WRITES[operation]
    server.arming_holds.reachable = False
    ran = _observe(server, monkeypatch, inner)
    getattr(server, callback)(*request())
    assert len(ran) == 1
    assert server.arming_holds.waited == [] and server.arming_holds.log == []


# -- the client itself, without ROS -------------------------------------------------------


class _Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


class _Client:
    def __init__(self, ready=True):
        self.ready = ready
        self.requests = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.requests.append((request.op, request.owner, request.reason, request.ttl_s))
        return SimpleNamespace()


class _Logger:
    def __init__(self):
        self.lines = []

    def warning(self, text):
        self.lines.append(text)


def _real_holds(ready=True):
    clock, logger = _Clock(), _Logger()
    holds = RealArmingHolds(
        SimpleNamespace(get_logger=lambda: logger), clock=clock, sleep=lambda s: setattr(clock, "now", clock.now + s),
        create=False,
    )
    holds._client = _Client(ready)
    holds._request_type = lambda: SimpleNamespace()
    return holds, clock, logger


def test_a_hold_is_sent_refreshed_released_and_ends_at_its_timeout():
    holds, clock, logger = _real_holds()
    owner = holds.acquire("load_parameters", "configuration snapshot load running", timeout_s=60.0)
    assert holds._client.requests == [(0, owner, "configuration snapshot load running", arming_hold.TTL_S)]
    clock.now += arming_hold.REFRESH_S
    holds.send_due()
    assert len(holds._client.requests) == 2
    clock.now += 60.0
    holds.send_due()
    assert holds._client.requests[-1][:2] == (1, owner) and holds.wanted() == {}
    assert "ended at its timeout" in logger.lines[-1]


def test_reachability_follows_the_status_and_the_service():
    holds, clock, logger = _real_holds(ready=False)
    assert "has not reported" in holds.unreachable()
    holds.handle_status(SimpleNamespace(holds=[]))
    assert holds.unreachable() == "III's arming authority's hold service is not available"
    # Waiting gives a restarting authority its chance, bounded.
    assert holds.wait_reachable(1.0) is not None and clock.now >= 101.0
    holds._client.ready = True
    holds.handle_status(SimpleNamespace(holds=[]))
    assert holds.unreachable() is None
    clock.now += 4.0
    assert "has not reported for 4 s" in holds.unreachable()


def test_unsent_holds_are_logged_once_and_sent_when_the_authority_is_back():
    holds, clock, logger = _real_holds(ready=False)
    owner = holds.acquire("set_parameter_from_gc", "configuration write running")
    holds.send_due()
    assert [line for line in logger.lines if "NOT held" in line] == [
        f"III's arming authority is unreachable: arming is NOT held for {owner}; sent once it is back"
    ]
    holds._client.ready = True
    holds.send_due()
    assert holds._client.requests[-1][:2] == (0, owner)
    assert "reachable again" in logger.lines[-1]


def test_a_hold_the_restarted_authority_lost_is_sent_again():
    holds, clock, _ = _real_holds()
    owner = holds.acquire("activate_pending_boot_parameters", "activating")
    clock.now += 2.0
    holds.handle_status(SimpleNamespace(holds=[]))
    holds.send_due()
    assert [request[0] for request in holds._client.requests] == [0, 0]
    clock.now += 1.0
    holds.handle_status(SimpleNamespace(holds=[SimpleNamespace(owner=owner)]))
    holds.send_due()
    assert len(holds._client.requests) == 2
