#!/usr/bin/python3

###############################################################################
# Imports
###############################################################################

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
import functools
import hashlib
import json
import os
from pathlib import Path
import signal
import sys
from typing import Callable, Mapping, Optional, Sequence, TYPE_CHECKING

import threading
import time
import traceback
import yaml

import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import MultiThreadedExecutor
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.service import Service
from rclpy.signals import SignalHandlerOptions
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile

from std_msgs.msg import Header, String

from rcl_interfaces.srv import GetParameters, ListParameters, SetParameters

from iii_drone_interfaces.srv import (
    ActivatePendingBootParameters,
    ApplyConfigurationTransaction,
    DeclareParameters,
    GetConfigurationJournal,
    GetCurrentParameterFile,
    GetConfigurationSession,
    GetDeclaredParameters,
    GetParameterFiles,
    GetParameterFile,
    GetParameterYaml,
    GetPendingBootParameters,
    LoadParameters,
    SaveParameters,
    SetCurrentParameterFileAsDefault,
    SetBootParameter,
    SetParameterFromGC,
    UndeclareParameters,
)
# A node outside the managed parameter nodes that declared III managed
# parameters: '<node>: <reason>' (transient local, so a late reader sees it).
MANAGED_NODE_REFUSED_TOPIC = "/configuration/configuration_server/managed_node_refused"
MANAGED_PARAMETER_NODES_ENV = "III_CONFIGURATION_MANAGED_PARAMETER_NODES"
# One identity per III boot, set by the system daemon on every service it
# starts at that boot (a restart of the server within the boot keeps it).
BOOT_ID_ENV = "III_SYSTEM_BOOT_ID"
# Published once a second from the moment every service is up: the system
# daemon's readiness heartbeat for this boot-level entity (its frame_id is the
# runtime profile the server holds).
HEARTBEAT_TOPIC = "/configuration/configuration_server/heartbeat"
HEARTBEAT_PERIOD_SEC = 1.0
# The answer to a write that arrives once the process is stopping.
WRITES_CLOSED_MESSAGE = (
    "the configuration server is stopping; nothing was written (retry once it runs again)"
)

from iii_drone_configuration.installed_contracts import (
    load_installed_contract,
    resolve_installed_contract_root,
)
from iii_drone_configuration.parameter_handler import ParameterHandler, coerce_to_schema_type
from iii_drone_configuration.schema_utils import (
    build_parameter_file_data,
    normalize_parameter_set_reference,
    persist_active_parameter_set_reference,
    resolve_active_parameter_file,
    resolve_default_parameter_file_name,
    resolve_parameter_set_path,
    resolve_profile_selector_file,
    resolve_schema_file,
    runtime_profile_name_from_environment,
    seed_runtime_configuration,
    save_parameter_file,
)
from iii_drone_configuration import arming_hold, flight_record_feed
from iii_drone_configuration.tuning import (
    NOT_RUNNING_MESSAGE,
    TransactionPlan,
    TuningError,
    TuningSessionStore,
)

if TYPE_CHECKING:
    from iii_drone_configuration._native import NativeConfiguratorCore

###############################################################################
# Helpers
###############################################################################


@dataclass
class ManagedNodeRecord:
    fq_name: str
    parameter_names: list[str] = field(default_factory=list)
    values: dict[str, object] = field(default_factory=dict)
    last_seen_monotonic: float = 0.0
    offline_since_monotonic: Optional[float] = None


def _fsync_directory(path: Path) -> None:
    descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def _file_bytes(path: Path) -> Optional[bytes]:
    return path.read_bytes() if path.is_file() else None


def _restore_file(path: Path, content: Optional[bytes]) -> None:
    """Put a file back as it was: these bytes, or absent."""

    if content is None:
        try:
            path.unlink()
        except FileNotFoundError:  # silent: teardown or cleanup, best effort
            pass
        return
    if _file_bytes(path) == content:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.restore")
    with open(temporary, "wb") as stream:
        stream.write(content)
        stream.flush()
        os.fsync(stream.fileno())
    os.chmod(temporary, 0o640)
    os.replace(temporary, path)
    _fsync_directory(path.parent)


def _write_service(callback):
    """A service that writes: refused once the process is stopping.

    The check runs under the state lock, which every write holds from start
    to end, so a write is either refused before it touches anything or runs
    to its end before the process stops (``close_writes``).
    """

    @functools.wraps(callback)
    def wrapper(self, request, response):
        with self._state_lock:
            if self._writes_closed:
                response.success = False
                response.message = WRITES_CLOSED_MESSAGE
                return response
            try:
                return callback(self, request, response)
            finally:
                # Every write: the flight records see the result and the
                # active set it leaves (flight_record_feed).
                self._publish_flight_record_feed()

    return wrapper


def _held_write_service(operation: str, reason: str, *, ground_only):
    """A ground-only write holds arming at III's arming authority while it runs (arming audit D2).

    ``ground_only`` (a bool, or a function of the server and the request): a
    write made only disarmed and landed. It holds arming while it runs; with
    the authority unreachable it waits up to ``REACHABLE_WAIT_S`` for it, then
    is refused and changes nothing. A live write (runtime-changeable values
    only) holds nothing: it may run during an active mission or Custom
    Operation, which arms the vehicle itself (Leave Cable arms on the cable),
    and a hold must never deny that arm. See ``arming_hold``.
    """

    def decorate(callback):
        written = _write_service(callback)

        @functools.wraps(callback)
        def wrapper(self, request, response):
            # Field 2026-12-16 (user): configuration writes never hold
            # arming, whatever their kind; the vehicle-state and mission
            # gates of each write stay.
            holds = None
            if holds is None:
                return written(self, request, response)
            try:
                ground = bool(ground_only(self, request)) if callable(ground_only) else bool(ground_only)
            except Exception:
                ground = False  # an unreadable request changes nothing
            if not ground:
                # A live write never holds arming: it may run in a mission,
                # whose own arm (Leave Cable) a hold would deny.
                return written(self, request, response)
            unreachable = holds.wait_reachable(arming_hold.REACHABLE_WAIT_S)
            if unreachable is not None:
                response.success = False
                response.message = (
                    f"arming cannot be held for this write: {unreachable}; nothing was changed. "
                    "Boot III ('iii system boot') and try again"
                )
                self.get_logger().warning(f"{operation} refused: {response.message}")
                return response
            owner = holds.acquire(operation, reason)
            try:
                return written(self, request, response)
            finally:
                holds.release(owner)

        return wrapper

    return decorate


def _batch_has_boot_only_values(server, request) -> bool:
    """A batch Apply with a boot-only value is made disarmed and landed only."""
    document = json.loads(request.request_json or "{}")
    names = [str(edit.get("name")) for edit in document.get("edits") or [] if isinstance(edit, dict)]
    return any(server._restart_semantics(name) != "none" for name in names if name in server.managed_keys)


class ConfigurationServerInitializationError(RuntimeError):
    """The server could not load its profile's configuration at start."""


###############################################################################
# Class
###############################################################################


class ConfigurationServer(Node):
    _RUNTIME_SNAPSHOT_PREFIX = "runtime_parameters_"
    _OFFLINE_PRUNE_GRACE_SEC = 10.0
    _PARAMETER_SERVICE_TIMEOUT_SEC = 2.0
    # The reconcile timer (2 s) handles announced nodes at once; a sweep of
    # every node in the graph (list_parameters on each, incl. workstation and
    # TF helper nodes) runs at this period instead of every tick.
    _FULL_GRAPH_SCAN_PERIOD_SEC = 10.0
    # A node whose parameters cannot be read is usually still starting (its
    # parameter services are not up yet during a boot): a WARN only when that
    # persists this long, retried at each pass meanwhile.
    _SYNC_READ_GRACE_SEC = 30.0
    _PARAMETER_READBACK_ATTEMPTS = 3
    _PARAMETER_READBACK_RETRY_SEC = 0.1

    def __init__(
        self,
        node_name: str = "configuration_server",
        namespace: str = "/configuration/configuration_server",
        *,
        initialize: bool = True,
    ):
        """A plain (not lifecycle) node, always on while III is booted.

        The system daemon runs it as a boot-level entity: started at ``iii
        system boot``, restarted with a backoff when it exits, stopped at the
        shutdown; ``iii system start``, ``stop`` and ``restart`` leave it
        alone. It initializes here: the profile's living set and schema are
        loaded, the tuning session (WAL) is opened and every service is
        created; a failure raises ``ConfigurationServerInitializationError``
        and the process exits for the daemon to restart it.
        ``initialize=False`` is for tests that set the environment first.
        """
        super().__init__(node_name=node_name, namespace=namespace)

        # Serialize public services and reconciliation. Several callbacks perform
        # synchronous calls to managed-node parameter services while holding the
        # configuration state lock. If public callbacks are reentrant, concurrent
        # status polling can occupy every executor thread waiting for that lock,
        # starving the response needed by the transaction that owns it.
        self.cb_group = MutuallyExclusiveCallbackGroup()
        # A whole-graph scan may spend seconds waiting for managed-node
        # parameter services. Keep that work out of the public service group so
        # status and configuration reads remain responsive during reconciliation.
        # `_reconcile_lock` still prevents timer and discovery-triggered scans
        # from overlapping.
        self.reconcile_cb_group = MutuallyExclusiveCallbackGroup()
        self.client_cb_group = ReentrantCallbackGroup()
        # The arming hold client's replies, status and refresh: answered while
        # a write occupies the public group.
        self.arming_cb_group = ReentrantCallbackGroup()
        self.arming_holds: Optional[arming_hold.ConfigurationArmingHolds] = None
        self._parameter_clients: dict[tuple[str, str], object] = {}
        self._parameter_clients_lock = threading.Lock()
        self._profile_name = runtime_profile_name_from_environment()

        self.schema_file_path = resolve_schema_file()
        self.get_logger().info(
            f"Configuration server initialized with schema file: {self.schema_file_path}"
        )
        self.parameter_handler: Optional[ParameterHandler] = None
        self.native_core: Optional[NativeConfiguratorCore] = None
        self.managed_keys: set[str] = set()
        self.server_values: dict[str, object] = {}
        self.node_registry: dict[str, ManagedNodeRecord] = {}
        self._state_lock = threading.RLock()
        self._reconcile_lock = threading.Lock()
        self._last_full_graph_scan_monotonic = float("-inf")
        # Reconciliation failures reported (deduplicated): (node, parameter, kind) -> text.
        self._sync_failures_reported: dict[tuple[str, str, str], str] = {}
        self._sync_failures_first_seen: dict[tuple[str, str, str], float] = {}
        # Set once the process is stopping: in-flight reconcile passes and
        # parameter-service waits end instead of using destroyed handles.
        self._shutdown_requested = threading.Event()
        self.current_parameter_file: str = ""
        self._default_parameter_file_path: Optional[Path] = None
        self._boot_server_values: dict[str, object] = {}
        self._boot_current_parameter_file: str = ""
        self._boot_default_parameter_file_path: Optional[Path] = None
        self._boot_default_snapshot_file_name: str = ""
        self._runtime_snapshot_file_name: Optional[str] = None
        self._pending_boot_values: dict[str, object] = {}
        # Each parameter's declaring nodes as last seen (durable, see
        # _serialize_declared_parameters); loaded on first use.
        self._known_declarers: Optional[dict[str, list[str]]] = None
        # Boot-only values a running node holds otherwise than the server's
        # (and not pending a restart): reported as pending, since they are
        # not in force on that node. Observed by reconciliation.
        self._boot_mismatches: dict[str, object] = {}
        self._tuning_store: Optional[TuningSessionStore] = None
        # Runtime-changeable values of the current batch that no running node
        # declares: persisted only, taken by their node when it starts.
        self._transaction_not_running: list[str] = []
        # Set while this thread runs a batch: a reconcile it starts itself
        # (to find a node that just started) must not terminalize the
        # batch's own prepared journal record as an interrupted one.
        self._transaction_in_progress = False
        # Set under the state lock once the process stops: writes are refused.
        self._writes_closed = False
        self.heartbeat_cb_group = MutuallyExclusiveCallbackGroup()
        self._heartbeat_publisher = None
        # The flight records' feed (flight_record_feed): the active set and
        # every tuning WAL record from this process's start on.
        self._server_started_at = self._utc_now()
        self._active_set_publisher = None
        self._updates_publisher = None
        self._feed_active_set_key: Optional[str] = None
        self._feed_session_id: Optional[str] = None
        self._feed_sequence = 0
        self.heartbeat_timer = None
        self.initialized = False

        self.declare_parameters_service: Optional[Service] = None
        self.undeclare_parameters_service: Optional[Service] = None
        self.get_parameter_yaml_service: Optional[Service] = None
        self.get_declared_parameters_service: Optional[Service] = None
        self.save_parameters_service: Optional[Service] = None
        self.get_parameter_files_service: Optional[Service] = None
        self.load_parameters_service: Optional[Service] = None
        self.set_parameter_from_gc_service: Optional[Service] = None
        self.apply_configuration_transaction_service: Optional[Service] = None
        self.sync_default_parameter_set_service: Optional[Service] = None
        self.get_configuration_session_service: Optional[Service] = None
        self.get_configuration_journal_service: Optional[Service] = None
        self.get_parameter_file_service: Optional[Service] = None
        self.set_boot_parameter_service: Optional[Service] = None
        self.get_pending_boot_parameters_service: Optional[Service] = None
        self.activate_pending_boot_parameters_service: Optional[Service] = None
        self.get_current_parameter_file_service: Optional[Service] = None
        self.set_current_parameter_file_as_default_service: Optional[Service] = None
        self.managed_node_notification_subscription = None
        self.reconcile_timer = None
        self.pending_node_notifications: set[str] = set()

        # Only managed nodes may use III managed parameters: the nodes the
        # system specification lists for the profile (its managed entities'
        # parameter_nodes), passed at launch as the managed_parameter_nodes
        # parameter or III_CONFIGURATION_MANAGED_PARAMETER_NODES (comma
        # separated). Without a list (tests, a server started by hand) every
        # node is served, as before.
        self.managed_parameter_nodes: Optional[frozenset[str]] = self._read_managed_parameter_nodes()
        self.refused_nodes: dict[str, str] = {}
        self._refusal_publisher = self.create_publisher(
            String,
            MANAGED_NODE_REFUSED_TOPIC,
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        if self.managed_parameter_nodes is None:
            self.get_logger().warn(
                "No managed_parameter_nodes given: serving III managed parameters to every node that asks. "
                "The system daemon passes the system specification's managed parameter nodes."
            )
        else:
            self.get_logger().info(
                "Serving III managed parameters only to the managed parameter nodes of the system "
                f"specification: {', '.join(sorted(self.managed_parameter_nodes)) or '(none)'}"
            )
        if initialize:
            self.initialize()

    def initialize(self) -> None:
        """Load the profile's configuration and open every service (once)."""
        if self.initialized:
            return
        self._load_configuration()
        self._create_interfaces()
        self.initialized = True
        self.get_logger().info(
            f"Configuration server ready for profile '{self._profile_name}': "
            f"{len(self.managed_keys)} managed parameters, active set {self.current_parameter_file}."
        )

    @staticmethod
    def normalize_fq_name(name: str) -> str:
        """'/ns/node' for any spelling ('ns/node', '//ns//node/')."""
        parts = [part for part in str(name).strip().split("/") if part]
        return "/" + "/".join(parts)

    def _read_managed_parameter_nodes(self) -> Optional[frozenset[str]]:
        names: Optional[list[str]] = None
        try:
            if not self.has_parameter("managed_parameter_nodes"):
                self.declare_parameter("managed_parameter_nodes", Parameter.Type.STRING_ARRAY)
            value = self.get_parameter("managed_parameter_nodes").value
            if value is not None:
                names = [str(item) for item in value]
        except ParameterUninitializedException:  # silent: not passed at launch; the environment decides below
            # Not passed at launch: the system daemon passes the list in the
            # environment, which decides below (not a warning at every boot).
            pass
        except Exception as exc:  # a mistyped parameter: the environment decides
            self.get_logger().warn(f"managed_parameter_nodes could not be read: {exc}")
        if names is None:
            text = os.environ.get(MANAGED_PARAMETER_NODES_ENV)
            if text is not None:
                names = [item for item in text.split(",") if item.strip()]
        if names is None:
            return None
        return frozenset(self.normalize_fq_name(name) for name in names)

    def serves(self, node_fq_name: str) -> bool:
        allowed = self.managed_parameter_nodes
        return allowed is None or self.normalize_fq_name(node_fq_name) in allowed

    def _refuse_node(self, node_fq_name: str, parameter_names: list[str]) -> None:
        """A node outside the managed parameter nodes declared III managed parameters."""
        name = self.normalize_fq_name(node_fq_name)
        reason = (
            f"node '{name}' is not a managed parameter node of profile '{self._profile_name}' (the system "
            "specification's parameter_nodes): only managed nodes may use III managed parameters, so its "
            f"{len(parameter_names)} managed parameter(s) ({', '.join(parameter_names[:3])}"
            f"{', ...' if len(parameter_names) > 3 else ''}) are not served"
        )
        if self.refused_nodes.get(name) == reason:
            return
        self.refused_nodes[name] = reason
        self.get_logger().error(f"Refused {reason}.")
        msg = String()
        msg.data = f"{name}: {reason}"
        try:
            self._refusal_publisher.publish(msg)
        except Exception:  # silent: the refusal is logged above; its topic copy is best effort
            pass

    def _default_snapshot_file_name(self) -> str:
        return resolve_default_parameter_file_name(self._profile_name)

    @staticmethod
    def _utc_now() -> str:
        return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")

    def _tuning_state_root(self) -> Path:
        explicit = os.environ.get("III_TUNING_STATE_ROOT")
        if explicit:
            return Path(os.path.expanduser(explicit)).absolute()
        workspace = os.environ.get("WORKSPACE_DIR")
        if self._profile_name == "sim" and workspace:
            return Path(workspace).expanduser().absolute() / ".iii/tuning"
        config_base = Path(
            os.path.expanduser(os.environ.get("CONFIG_BASE_DIR", "~/.config"))
        ).absolute()
        return config_base / ".iii/tuning"

    def _configuration_manifest_id(self) -> str:
        explicit_schema = os.environ.get("III_DRONE_SCHEMA_FILE")
        if explicit_schema:
            return hashlib.sha256(Path(explicit_schema).read_bytes()).hexdigest()
        return load_installed_contract(
            resolve_installed_contract_root()
        ).contract.manifest_id

    def _initialize_tuning_store(self) -> None:
        manifest_id = self._configuration_manifest_id()
        # The installed configuration contract identifies the configuration
        # source; the session records keep it in their release and workspace
        # identity fields.
        self._tuning_store = TuningSessionStore(
            root=self._tuning_state_root(),
            target_id="sim" if self._profile_name == "sim" else "drone",
            runtime_profile=self._profile_name,
            release_id=manifest_id,
            workspace_id=manifest_id,
            manifest_id=manifest_id,
            now=self._utc_now,
        )
        status = self._tuning_store.status()
        status = self._confirm_pending_at_new_boot(status)
        if status["session_id"] is None:
            return
        self._pending_boot_values = dict(status["pending_boot_values"])
        if status["divergent"]:
            # A failed compensation may have left both the living YAML and this
            # process at mixed values. Re-establish the prior durable authority;
            # a later full-graph pass must still prove exact fresh readbacks
            # before the fault is cleared.
            restored = {
                name: value
                for name, value in status["active_values"].items()
                if name in self.managed_keys
            }
            self.server_values.update(restored)
            if self.parameter_handler is not None:
                self.parameter_handler.set_params(restored)
        # Persisted boot values may already be present in the active YAML while
        # the running graph still reports the prior active value.  The journal,
        # not the file alone, distinguishes those states.
        active_pending = {
            name: status["active_values"][name]
            for name in self._pending_boot_values
            if name in status["active_values"]
        }
        self.server_values.update(active_pending)
        if self.parameter_handler is not None:
            self.parameter_handler.set_params(active_pending)

    def _confirm_pending_at_new_boot(self, status: dict) -> dict:
        """At the first start of a new III boot, the pending values are in force.

        A boot-only value is read only when a process starts. The server is a
        boot-level entity: its first start in a boot (a new ``III_SYSTEM_BOOT_ID``)
        means every node process of the boot is launched from the active set
        as it is now, which holds every value written before the boot, pending
        ones included. So they are recorded as in force (``boot-confirmed``,
        ``system-boot``) before anything is published, with the values that
        set holds (the server has just loaded them). A restart of the server
        within the same boot changes nothing: the nodes kept their processes.
        A node that turns out to hold another value is reported as pending by
        reconciliation (``_boot_mismatches``). Without a boot identity (a
        server started by hand) nothing is confirmed here.
        """
        store = self._tuning_store
        boot_id = os.environ.get(BOOT_ID_ENV, "").strip()
        if store is None or not boot_id:
            return status
        try:
            new_boot = store.last_boot_id() != boot_id
            pending = dict(status.get("pending_boot_values") or {})
            if new_boot and status.get("session_id") is not None and pending:
                in_force = {
                    name: self.server_values.get(name, status["active_values"].get(name))
                    for name in pending
                }
                differing = sorted(name for name, value in pending.items() if in_force[name] != value)
                store.confirm_pending_boot(
                    observed_values=in_force, request_id="system-boot", exact=False
                )
                self.get_logger().info(
                    "III booted: the boot-only values pending a restart are in force "
                    f"({', '.join(sorted(pending))})"
                    + (
                        f"; the active set holds other values than pending for {', '.join(differing)}"
                        if differing
                        else ""
                    )
                )
                status = store.status()
            if new_boot:
                store.record_boot_id(boot_id)
        except Exception as exc:
            self.get_logger().error(f"Could not confirm the pending boot-only values at boot: {exc}")
            return store.status()
        return status

    def _reported_pending_boot_values(self) -> dict[str, object]:
        """Pending a restart: the durable pending values, and the boot-only
        values a running node holds otherwise than the server's."""
        return {**self._boot_mismatches, **self._pending_boot_values}

    def _refresh_boot_mismatches(self) -> None:
        """Which boot-only values a running node really holds otherwise (state lock held)."""
        mismatches: dict[str, object] = {}
        for record in self.node_registry.values():
            for name, value in record.values.items():
                if name in self._pending_boot_values or name not in self.server_values:
                    continue
                try:
                    if self._restart_semantics(name) == "none":
                        continue
                except Exception:
                    continue
                if value != self.server_values[name]:
                    mismatches[name] = self.server_values[name]
        if mismatches != self._boot_mismatches:
            for name in sorted(set(mismatches) - set(self._boot_mismatches)):
                self.get_logger().error(
                    f"A running node holds boot-only parameter {name} at another value than "
                    f"{mismatches[name]!r}: it is pending until its process starts again"
                )
            self._boot_mismatches = mismatches
            self._publish_flight_record_feed()

    def _normalize_parameter_file_reference(
        self, file_name: str, *, default_subdir: str
    ) -> str:
        return normalize_parameter_set_reference(
            file_name, default_subdir=default_subdir
        )

    def _current_parameter_file_reference_for_boot_path(
        self, parameter_file_path: Path
    ) -> str:
        active_reference = self._default_snapshot_file_name()
        try:
            if (
                resolve_parameter_set_path(self._profile_name, active_reference)
                == parameter_file_path
            ):
                return active_reference
        except Exception:  # silent: a status read never fails; the fallback stands in
            pass
        return str(parameter_file_path)

    def _load_configuration(self) -> None:
        """Load the schema and the profile's active living set; open the WAL."""
        try:
            from iii_drone_configuration._native import NativeConfiguratorCore
        except ImportError as exc:
            raise ConfigurationServerInitializationError(
                "iii_drone_configuration native bindings are not available. Build the "
                f"iii_drone_configuration package before using the configuration server: {exc}"
            ) from exc
        try:
            seed_runtime_configuration(self._profile_name)

            self.get_logger().info(f"Loading parameter schema: {self.schema_file_path}")
            self.native_core = NativeConfiguratorCore(str(self.schema_file_path))
            self.parameter_handler = ParameterHandler.from_parameter_file(
                str(self.schema_file_path)
            )
            with self._state_lock:
                self.managed_keys = set(self.native_core.schema_parameter_names())
                self.server_values = {
                    key: self.native_core.get_schema_entry(key)["default_value"]
                    for key in sorted(self.managed_keys)
                }
                self.node_registry.clear()
                self._pending_boot_values.clear()
                self._load_boot_parameter_file_if_available()
                self._capture_boot_configuration()
                self._initialize_tuning_store()
        except Exception as exc:
            self.get_logger().error(traceback.format_exc())
            raise ConfigurationServerInitializationError(
                f"Failed to load the configuration of profile '{self._profile_name}' with schema "
                f"'{self.schema_file_path}': {exc}"
            ) from exc
        self.get_logger().info(
            f"Configuration server loaded {len(self.managed_keys)} managed parameters."
        )

    def _create_interfaces(self) -> None:
        """Every service, the reconcile timer and, last, the readiness heartbeat."""
        # Every ground-only write holds arming at III's arming authority (arming_hold).
        self.arming_holds = arming_hold.ConfigurationArmingHolds(
            self, callback_group=self.arming_cb_group
        )
        self.declare_parameters_service = self.create_service(
            DeclareParameters,
            "declare_parameters",
            self.declare_parameters_callback,
            callback_group=self.cb_group,
        )
        self.undeclare_parameters_service = self.create_service(
            UndeclareParameters,
            "undeclare_parameters",
            self.undeclare_parameters_callback,
            callback_group=self.cb_group,
        )
        self.get_parameter_yaml_service = self.create_service(
            GetParameterYaml,
            "get_parameter_yaml",
            self.get_parameter_yaml_callback,
            callback_group=self.cb_group,
        )
        self.get_declared_parameters_service = self.create_service(
            GetDeclaredParameters,
            "get_declared_parameters",
            self.get_declared_parameters_callback,
            callback_group=self.cb_group,
        )
        self.save_parameters_service = self.create_service(
            SaveParameters,
            "save_parameters",
            self.save_parameters_callback,
            callback_group=self.cb_group,
        )
        self.get_parameter_files_service = self.create_service(
            GetParameterFiles,
            "get_parameter_files",
            self.get_parameter_files_callback,
            callback_group=self.cb_group,
        )
        self.load_parameters_service = self.create_service(
            LoadParameters,
            "load_parameters",
            self.load_parameters_callback,
            callback_group=self.cb_group,
        )
        self.set_parameter_from_gc_service = self.create_service(
            SetParameterFromGC,
            "set_parameter_from_gc",
            self.set_parameter_from_gc_callback,
            callback_group=self.cb_group,
        )
        self.apply_configuration_transaction_service = self.create_service(
            ApplyConfigurationTransaction,
            "apply_configuration_transaction",
            self.apply_configuration_transaction_callback,
            callback_group=self.cb_group,
        )
        # Same JSON request/result service type as the batch Apply.
        self.sync_default_parameter_set_service = self.create_service(
            ApplyConfigurationTransaction,
            "sync_default_parameter_set",
            self.sync_default_parameter_set_callback,
            callback_group=self.cb_group,
        )
        self.get_configuration_session_service = self.create_service(
            GetConfigurationSession,
            "get_configuration_session",
            self.get_configuration_session_callback,
            callback_group=self.cb_group,
        )
        self.get_configuration_journal_service = self.create_service(
            GetConfigurationJournal,
            "get_configuration_journal",
            self.get_configuration_journal_callback,
            callback_group=self.cb_group,
        )
        self.get_parameter_file_service = self.create_service(
            GetParameterFile,
            "get_parameter_file",
            self.get_parameter_file_callback,
            callback_group=self.cb_group,
        )
        self.set_boot_parameter_service = self.create_service(
            SetBootParameter,
            "set_boot_parameter",
            self.set_boot_parameter_callback,
            callback_group=self.cb_group,
        )
        self.get_pending_boot_parameters_service = self.create_service(
            GetPendingBootParameters,
            "get_pending_boot_parameters",
            self.get_pending_boot_parameters_callback,
            callback_group=self.cb_group,
        )
        self.activate_pending_boot_parameters_service = self.create_service(
            ActivatePendingBootParameters,
            "activate_pending_boot_parameters",
            self.activate_pending_boot_parameters_callback,
            callback_group=self.cb_group,
        )
        self.get_current_parameter_file_service = self.create_service(
            GetCurrentParameterFile,
            "get_current_parameter_file",
            self.get_current_parameter_file_callback,
            callback_group=self.cb_group,
        )
        self.set_current_parameter_file_as_default_service = self.create_service(
            SetCurrentParameterFileAsDefault,
            "set_current_parameter_file_as_default",
            self.set_current_parameter_file_as_default_callback,
            callback_group=self.cb_group,
        )

        self.managed_node_notification_subscription = self.create_subscription(
            String,
            "/configuration/configuration_server/managed_node_available",
            self.managed_node_notification_callback,
            10,
            callback_group=self.reconcile_cb_group,
        )
        with self._state_lock:
            self.pending_node_notifications.update(self._get_node_fq_names())
        self.reconcile_timer = self.create_timer(
            2.0, self.reconcile_nodes, callback_group=self.reconcile_cb_group
        )
        # Ready: the daemon's readiness heartbeat starts only now.
        self._heartbeat_publisher = self.create_publisher(Header, HEARTBEAT_TOPIC, 10)
        self.heartbeat_timer = self.create_timer(
            HEARTBEAT_PERIOD_SEC, self.publish_heartbeat, callback_group=self.heartbeat_cb_group
        )
        self.publish_heartbeat()
        feed_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._active_set_publisher = self.create_publisher(
            String, flight_record_feed.ACTIVE_SET_TOPIC, feed_qos
        )
        self._updates_publisher = self.create_publisher(
            String,
            flight_record_feed.UPDATES_TOPIC,
            QoSProfile(
                depth=flight_record_feed.UPDATES_DEPTH,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        with self._state_lock:
            # The records written before this start were fed by the process
            # that wrote them.
            try:
                status = self._tuning_store.status() if self._tuning_store is not None else None
            except Exception:
                status = None
            if status is not None and status.get("session_id"):
                self._feed_session_id = status["session_id"]
                self._feed_sequence = int(status.get("wal_sequence") or 0)
            self._publish_flight_record_feed()

    def _publish_flight_record_feed(self) -> None:
        """Publish new tuning WAL records and the active set when it changed.

        Called after every write and recovery; never raises.
        """
        if getattr(self, "_active_set_publisher", None) is None:
            return
        if self._shutdown_requested.is_set():
            return
        with self._state_lock:
            try:
                store = self._tuning_store
                status = store.status() if store is not None else None
                if store is not None and status is not None and status.get("session_id"):
                    session_id = status["session_id"]
                    after = self._feed_sequence if session_id == self._feed_session_id else 0
                    head = int(status.get("wal_sequence") or 0)
                    while after < head:
                        batch = store.journal_batch(
                            session_id=session_id, after_sequence=after, limit=1000
                        )
                        entries = list(batch.get("entries") or [])
                        for document in flight_record_feed.update_documents(
                            entries,
                            profile=self._profile_name,
                            parameter_set=self.current_parameter_file,
                        ):
                            message = String()
                            message.data = self._canonical_json(document)
                            self._updates_publisher.publish(message)
                        through = int(batch.get("through_sequence") or after)
                        if through <= after:
                            break
                        after = through
                    self._feed_session_id = session_id
                    self._feed_sequence = after
                document = flight_record_feed.active_set_document(
                    profile=self._profile_name,
                    published_at=self._utc_now(),
                    server_started_at=self._server_started_at,
                    parameter_set=self.current_parameter_file,
                    default_parameter_set=self._default_snapshot_file_name(),
                    source_file=self._default_parameter_file_path,
                    values=self.server_values,
                    pending_boot_values=self._reported_pending_boot_values(),
                    status=status,
                )
                key = self._canonical_json({k: v for k, v in document.items() if k != "published_at"})
                if key != self._feed_active_set_key:
                    message = String()
                    message.data = self._canonical_json(document)
                    self._active_set_publisher.publish(message)
                    self._feed_active_set_key = key
            except Exception as exc:
                self.get_logger().warning(f"flight record feed not published: {exc}")

    def publish_heartbeat(self) -> None:
        if self._heartbeat_publisher is None or self._shutdown_requested.is_set():
            return
        message = Header()
        message.stamp = self.get_clock().now().to_msg()
        message.frame_id = self._profile_name
        try:
            self._heartbeat_publisher.publish(message)
        except Exception as exc:
            # The heartbeat is the daemon's liveness check: a failure is said
            # once per text, and the recovery once.
            failure = f"{type(exc).__name__}: {exc}"
            if failure != getattr(self, "_heartbeat_failure", None):
                self.get_logger().warning(  # log: edge _heartbeat_failure
                    f"publishing the configuration heartbeat failed: {failure}; the daemon may restart the server"
                )
            self._heartbeat_failure = failure
            return
        if getattr(self, "_heartbeat_failure", None) is not None:
            self._heartbeat_failure = None
            self.get_logger().info("the configuration heartbeat is published again")  # log: edge _heartbeat_failure

    def close_writes(self, timeout_sec: float = 15.0) -> bool:
        """Refuse every further write once the write in progress has ended.

        Every write holds the state lock from start to end, so taking it here
        waits for a batch Apply or sync in progress (its journal commit or
        compensation included) instead of cutting it off. The caller keeps
        spinning meanwhile, so the batch's node calls are still answered.
        Returns whether the lock was taken in time; when not, the WAL's
        prepared record is recovered at the next start.
        """
        if not self._state_lock.acquire(timeout=timeout_sec):
            self.get_logger().warning(
                f"Configuration server: a write was still in progress after {timeout_sec:.1f} s "
                "at shutdown; its prepared journal record is recovered at the next start"
            )
            return False
        try:
            self._writes_closed = True
        finally:
            self._state_lock.release()
        return True


    def managed_node_notification_callback(self, msg: String) -> None:
        with self._state_lock:
            self.pending_node_notifications.add(msg.data)
        self.reconcile_nodes()

    def _get_node_fq_names(self) -> list[str]:
        names = []
        for name, namespace in self.get_node_names_and_namespaces():
            fq_name = (namespace.rstrip("/") + "/" + name).replace("//", "/")
            names.append(fq_name)
        return names

    def _service_path(self, node_fq_name: str, service_name: str) -> str:
        return f"{node_fq_name.rstrip('/')}/{service_name}"

    def begin_shutdown(self, timeout_sec: float = 10.0) -> None:
        """Stop reconciling and wait for an in-flight pass before teardown.

        A reconcile pass walks every node with bounded service waits; the
        node must not be destroyed underneath it.
        """
        self._shutdown_requested.set()
        for timer in (getattr(self, "reconcile_timer", None), getattr(self, "heartbeat_timer", None)):
            if timer is not None:
                timer.cancel()
        if self._reconcile_lock.acquire(timeout=timeout_sec):
            self._reconcile_lock.release()
        else:
            self.get_logger().warning(
                "Configuration server: reconcile pass still running after "
                f"{timeout_sec:.1f} s at shutdown"
            )

    def _parameter_client(self, srv_type, node_fq_name: str, service_name: str):
        """Return a cached parameter-service client for a managed node.

        The reconcile timer scans the graph every two seconds. Creating and
        destroying clients on every call produced continuous DDS discovery
        churn across hosts and made late responses land on destroyed clients.
        Clients are kept per node and released when the node leaves the graph.
        """
        key = (srv_type.__name__, self._service_path(node_fq_name, service_name))
        with self._parameter_clients_lock:
            client = self._parameter_clients.get(key)
            if client is None:
                client = self.create_client(
                    srv_type, key[1], callback_group=self.client_cb_group
                )
                self._parameter_clients[key] = client
            return client

    def _release_parameter_clients(self, keep_node_fq_names=None) -> None:
        """Destroy cached clients, except those of nodes still in the graph."""
        keep_prefixes = {
            f"{name.rstrip('/')}/" for name in (keep_node_fq_names or ())
        }
        with self._parameter_clients_lock:
            for key in list(self._parameter_clients):
                node_prefix = key[1].rsplit("/", 1)[0] + "/"
                if node_prefix in keep_prefixes:
                    continue
                self.destroy_client(self._parameter_clients.pop(key))

    @staticmethod
    def _consume_future_result(future) -> None:
        try:
            future.result()
        except Exception:  # silent: nobody waits for this result; it is only consumed
            pass

    def _call_client(self, client, request, timeout_sec: float):
        future = client.call_async(request)
        try:
            future._set_executor(None)
        except Exception:  # silent: an rclpy without this private call needs none
            pass
        # Without an executor the done callbacks run where the response is
        # delivered: wait for that instead of polling every 10 ms.
        done = threading.Event()
        future.add_done_callback(self._consume_future_result)
        future.add_done_callback(lambda _future: done.set())
        deadline = time.monotonic() + timeout_sec
        while not done.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0 or self._shutdown_requested.is_set():
                future.cancel()
                return None
            done.wait(timeout=min(0.1, remaining))
        try:
            return future.result()
        except Exception:  # silent: the caller reports a missing answer (None)
            return None

    def _call_list_parameters(self, node_fq_name: str) -> Optional[list[str]]:
        client = self._parameter_client(ListParameters, node_fq_name, "list_parameters")
        if self._shutdown_requested.is_set():
            return None
        if not client.wait_for_service(timeout_sec=0.2):
            return None
        request = ListParameters.Request()
        request.prefixes = []
        request.depth = 1000
        response = self._call_client(
            client,
            request,
            timeout_sec=self._PARAMETER_SERVICE_TIMEOUT_SEC,
        )
        if response is None:
            return None
        return list(response.result.names)

    def _call_get_parameters(
        self, node_fq_name: str, parameter_names: list[str]
    ) -> Optional[dict[str, object]]:
        client = self._parameter_client(GetParameters, node_fq_name, "get_parameters")
        if self._shutdown_requested.is_set():
            return None
        if not client.wait_for_service(timeout_sec=0.2):
            return None
        request = GetParameters.Request()
        request.names = parameter_names
        response = self._call_client(
            client,
            request,
            timeout_sec=self._PARAMETER_SERVICE_TIMEOUT_SEC,
        )
        if response is None:
            return None
        if len(response.values) != len(parameter_names):
            return None
        values = {}
        for name, value in zip(parameter_names, response.values):
            values[name] = rclpy.parameter.parameter_value_to_python(value)
        return values

    def _running_parameter_nodes(self, node_fq_names: list[str]) -> list[str]:
        """The nodes that run now: in the graph and with their parameter service.

        A known declarer that does not (it stopped, or its host is not
        active) is left out and forgotten; it is reconciled again when it
        announces itself.
        """
        if not node_fq_names:
            return []
        try:
            in_graph = set(self._get_node_fq_names())
        except Exception:  # silent: an unreadable graph leaves the service check to decide
            in_graph = None
        running = []
        for node_fq_name in node_fq_names:
            present = in_graph is None or node_fq_name in in_graph
            if present:
                client = self._parameter_client(SetParameters, node_fq_name, "set_parameters")
                present = client.wait_for_service(timeout_sec=0.5)
            if present:
                running.append(node_fq_name)
                continue
            self.node_registry.pop(node_fq_name, None)
            self.get_logger().info(
                f"{node_fq_name} is not running: its parameters are saved and taken when it starts"
            )
        return running

    def _call_set_parameter(
        self, node_fq_name: str, parameter_name: str, value: object
    ) -> tuple[bool, str]:
        client = self._parameter_client(SetParameters, node_fq_name, "set_parameters")
        if self._shutdown_requested.is_set():
            return (False, "Configuration server is shutting down")
        if not client.wait_for_service(timeout_sec=0.5):
            return False, f"Service not available for {node_fq_name}"

        request = SetParameters.Request()
        try:
            parameter = self._typed_parameter(parameter_name, value)
        except (TypeError, ValueError) as exc:
            return False, str(exc)
        request.parameters = [parameter.to_parameter_msg()]

        response = self._call_client(
            client,
            request,
            timeout_sec=self._PARAMETER_SERVICE_TIMEOUT_SEC,
        )
        if response is None:
            return False, f"Timed out waiting for {node_fq_name}"
        if not response.results:
            return False, f"No result returned by {node_fq_name}"
        result = response.results[0]
        return bool(result.successful), str(result.reason)

    def _typed_parameter(self, parameter_name: str, value: object) -> Parameter:
        """The parameter message value in the schema's type.

        rclpy infers a parameter's type from the Python value, so an integer
        for a double parameter would be refused by the node. A managed
        parameter is set in its schema type; a name the schema does not know
        keeps rclpy's inference.
        """

        if self.native_core is not None and parameter_name in self.managed_keys:
            entry = self.native_core.get_schema_entry(parameter_name)
            return Parameter(
                name=parameter_name,
                type_=Parameter.Type(int(entry["parameter_type"])),
                value=coerce_to_schema_type(parameter_name, entry["type"], value),
            )
        return Parameter(name=parameter_name, value=value)

    def _report_sync(self, key: tuple[str, str, str], failure: Optional[str]) -> None:
        """A reconciliation failure once per (node, parameter, text); its recovery once."""

        reported = self._sync_failures_reported
        if failure is None:
            self._sync_failures_first_seen.pop(key, None)
            if reported.pop(key, None) is not None:
                node, parameter, _ = key
                subject = f"{node} {parameter}".strip()
                self.get_logger().info(f"synchronization of {subject} recovered")
            return
        if reported.get(key) == failure:
            return
        if key[2] == "read":
            now = time.monotonic()
            first_seen = self._sync_failures_first_seen.setdefault(key, now)
            if now - first_seen < self._SYNC_READ_GRACE_SEC:
                if first_seen == now:
                    self.get_logger().debug(
                        f"{failure} (retried; a warning if it persists {self._SYNC_READ_GRACE_SEC:.0f} s)"
                    )
                return
            reported[key] = failure
            self.get_logger().warn(f"{failure} (failing for {now - first_seen:.0f} s)")
            return
        reported[key] = failure
        self.get_logger().warn(failure)

    def reconcile_nodes(self) -> None:
        if self._shutdown_requested.is_set():
            return
        if not self._reconcile_lock.acquire(blocking=False):
            return

        full_graph_scan = False
        try:
            with self._state_lock:
                if self.parameter_handler is None:
                    return
                managed_keys = set(self.managed_keys)
                pending_node_notifications = set(self.pending_node_notifications)
                full_graph_scan = not pending_node_notifications
                if full_graph_scan:
                    if (
                        time.monotonic() - self._last_full_graph_scan_monotonic
                        < self._FULL_GRAPH_SCAN_PERIOD_SEC
                    ):
                        return
                    self._last_full_graph_scan_monotonic = time.monotonic()
                target_fq_names = pending_node_notifications or set(
                    self._get_node_fq_names()
                )

            now_monotonic = time.monotonic()
            discovered_fq_names = set(target_fq_names)
            discovered_fq_names.discard(self.get_fully_qualified_name())
            discovered_records: dict[str, ManagedNodeRecord] = {}

            for node_fq_name in sorted(discovered_fq_names):
                if self._shutdown_requested.is_set():
                    return
                parameter_names = self._call_list_parameters(node_fq_name)
                if parameter_names is None:
                    continue

                managed_parameter_names = sorted(
                    set(parameter_names).intersection(managed_keys)
                )
                if not managed_parameter_names:
                    continue
                if not self.serves(node_fq_name):
                    self._refuse_node(node_fq_name, managed_parameter_names)
                    continue

                values = self._call_get_parameters(
                    node_fq_name, managed_parameter_names
                )
                if values is None:
                    if not self._shutdown_requested.is_set():
                        self._report_sync(
                            (node_fq_name, "", "read"),
                            f"could not read the managed parameters of {node_fq_name}; "
                            "it is not synchronized this pass",
                        )
                    continue
                self._report_sync((node_fq_name, "", "read"), None)

                reconciled_values: dict[str, object] = {}
                corrections: list[str] = []

                for parameter_name in managed_parameter_names:
                    # A GC update may complete after the graph/readback work
                    # above. Serialize authority lookup and node synchronization
                    # with live updates so this pass cannot restore its stale
                    # initial snapshot over the newly accepted value.
                    with self._state_lock:
                        # Should the authority be cleared while this pass
                        # waits on a managed-node service (a stopping
                        # process), treat the pass as cancelled rather than
                        # indexing cleared state and crashing the node.
                        if (
                            self.parameter_handler is None
                            or parameter_name not in self.server_values
                        ):
                            return
                        authoritative_value = self.server_values[parameter_name]
                        if values.get(parameter_name) != authoritative_value:
                            success, message = self._call_set_parameter(
                                node_fq_name,
                                parameter_name,
                                authoritative_value,
                            )
                            if not success:
                                self._report_sync(
                                    (node_fq_name, parameter_name, "set"),
                                    f"Failed to synchronize node '{node_fq_name}' "
                                    f"parameter '{parameter_name}': {message}; retried at the next pass",
                                )
                            else:
                                self._report_sync((node_fq_name, parameter_name, "set"), None)
                                corrections.append(
                                    f"{parameter_name}: {_short(values.get(parameter_name))} -> "
                                    f"{_short(authoritative_value)}"
                                )
                                values[parameter_name] = authoritative_value

                        reconciled_values[parameter_name] = values.get(parameter_name)

                if corrections:
                    shown = corrections[: self._LOGGED_CHANGES]
                    if len(corrections) > len(shown):
                        shown.append(f"(+{len(corrections) - len(shown)} more)")
                    self.get_logger().info(  # log: edge (a correction was made)
                        f"synchronized {node_fq_name}: {', '.join(shown)}"
                    )

                discovered_records[node_fq_name] = ManagedNodeRecord(
                    fq_name=node_fq_name,
                    parameter_names=managed_parameter_names,
                    values=reconciled_values,
                    last_seen_monotonic=now_monotonic,
                )

            with self._state_lock:
                if self.parameter_handler is None:
                    return
                for node_fq_name, record in discovered_records.items():
                    record.offline_since_monotonic = None
                    self.node_registry[node_fq_name] = record

                if full_graph_scan:
                    for node_fq_name in list(self.node_registry.keys()):
                        record = self.node_registry[node_fq_name]
                        if node_fq_name in discovered_fq_names:
                            record.offline_since_monotonic = None
                            continue

                        if record.offline_since_monotonic is None:
                            record.offline_since_monotonic = now_monotonic
                            continue

                        if (
                            now_monotonic - record.offline_since_monotonic
                            >= self._OFFLINE_PRUNE_GRACE_SEC
                        ):
                            del self.node_registry[node_fq_name]

                self.pending_node_notifications.clear()
                self._refresh_boot_mismatches()
            if full_graph_scan:
                self._release_parameter_clients(discovered_fq_names)
        finally:
            self._reconcile_lock.release()
        if full_graph_scan and not self._transaction_in_progress:
            self._recover_prepared_transaction()
            self._retry_divergent_compensation()

    def _recover_prepared_transaction(self) -> None:
        with self._state_lock:
            if self._tuning_store is None:
                return
            try:
                status = self._tuning_store.status()
                if status["session_id"] is None:
                    return
                active_truth = dict(self.server_values)
                for name in sorted(self.managed_keys):
                    values = {
                        node: record.values[name]
                        for node, record in self.node_registry.items()
                        if name in record.values
                    }
                    if values:
                        encoded = {
                            json.dumps(value, sort_keys=True)
                            for value in values.values()
                        }
                        active_truth[name] = (
                            next(iter(values.values())) if len(encoded) == 1 else values
                        )
                result = self._tuning_store.recover_prepared(
                    active_values=active_truth,
                    persisted_values=self._effective_boot_values(),
                    pending_boot_values=self._pending_boot_values,
                    persistence_reference=self.current_parameter_file,
                )
                if result is not None:
                    self._publish_flight_record_feed()
                if result is not None and result.get("status") == "divergent":
                    self.get_logger().error(
                        "Interrupted configuration transaction recovered as divergent; "
                        "further parameter writes are blocked."
                    )
            except Exception as exc:
                self.get_logger().error(
                    f"Failed to recover interrupted configuration transaction: {exc}"
                )

    def _retry_divergent_compensation(self) -> None:
        with self._state_lock:
            if self._tuning_store is None:
                return
            try:
                status = self._tuning_store.status()
                if not status["divergent"]:
                    return

                active_values = dict(status["active_values"])
                affected_names = sorted(status["divergent_observations"])
                self._pending_boot_values = dict(status["pending_boot_values"])
                for name, value in active_values.items():
                    if name not in self.managed_keys:
                        raise TuningError(
                            f"durable divergent state names an unmanaged parameter: {name}"
                        )
                    self.server_values[name] = value
                if self.parameter_handler is not None:
                    self.parameter_handler.set_params(active_values)

                for name in affected_names:
                    if self._restart_semantics(name) != "none":
                        continue
                    target_nodes = self._group_nodes_for_parameter(name)
                    # No running node declares it (the stack is stopped):
                    # nothing live to set back; the persisted value below is
                    # what its node takes when it starts.
                    for node in target_nodes:
                        success, message = self._call_set_parameter(
                            node, name, active_values[name]
                        )
                        if not success:
                            raise TuningError(
                                f"{node} rejected divergent compensation for {name}: {message}"
                            )
                        readback = self._call_get_parameters(node, [name])
                        if (
                            readback is None
                            or readback.get(name) != active_values[name]
                        ):
                            raise TuningError(
                                f"{node} did not confirm divergent compensation for {name}"
                            )
                        record = self.node_registry.get(node)
                        if record is not None:
                            record.values[name] = active_values[name]

                self._sync_runtime_parameter_file()
                observations = self._transaction_observations(sorted(active_values))
                result = self._tuning_store.reconcile_divergence(
                    observed_values=observations,
                    persisted_values=self._effective_boot_values(),
                    pending_boot_values=self._pending_boot_values,
                    persistence_reference=self.current_parameter_file,
                )
                self._publish_flight_record_feed()
                if result["reconciled"]:
                    self.get_logger().info(
                        "Configuration divergence reconciled to the exact prior durable state."
                    )
            except Exception as exc:
                self.get_logger().warn(
                    "Configuration remains divergent; exact compensation retry failed: "
                    f"{exc}"
                )

    def _group_nodes_for_parameter(self, parameter_name: str) -> list[str]:
        with self._state_lock:
            return [
                node_fq_name
                for node_fq_name, record in self.node_registry.items()
                if parameter_name in record.parameter_names
            ]

    def _parameter_type(self, parameter_name: str) -> int:
        if self.native_core is None:
            raise RuntimeError("Configuration server native core is not initialized")
        return int(self.native_core.get_schema_entry(parameter_name)["parameter_type"])

    def _parameter_is_constant(self, parameter_name: str) -> bool:
        if self.native_core is None:
            raise RuntimeError("Configuration server native core is not initialized")
        return bool(
            self.native_core.get_schema_entry(parameter_name).get("constant", False)
        )

    def _candidate_parameter_map(
        self, values: dict[str, object]
    ) -> dict[str, dict[str, object]]:
        return {
            name: {
                "type": self._parameter_type(name),
                "value": value,
            }
            for name, value in values.items()
        }

    def _rollback_parameter_updates(
        self,
        parameter_name: str,
        previous_values: dict[str, object],
        updated_nodes: list[str],
    ) -> None:
        with self._state_lock:
            for node_fq_name in reversed(updated_nodes):
                rollback_value = previous_values.get(node_fq_name)
                updated_record = self.node_registry.get(node_fq_name)
                if rollback_value is None or updated_record is None:
                    continue
                self._call_set_parameter(node_fq_name, parameter_name, rollback_value)
                updated_record.values[parameter_name] = rollback_value

    def _apply_shared_parameter_update(
        self,
        parameter_name: str,
        value: object,
        require_targets: bool = True,
        allow_constant_override: bool = False,
        validation_values: Optional[Mapping[str, object]] = None,
        targets_out: Optional[list[str]] = None,
    ) -> tuple[bool, str]:
        """Set one parameter on every running node that declares it.

        ``validation_values`` is the whole parameter map the value is checked
        in. A batch passes the values it ends with, so constraints between
        parameters it changes together are not judged halfway through; it
        then sets the parameter handler's values together once all steps are
        done. With no node known to declare it, a node that has just
        announced itself is reconciled first; ``require_targets=False`` then
        accepts the value for the server alone (persisted by the caller; the
        server sets it on the node when the node starts and announces
        itself). ``targets_out`` receives the nodes the value was set on.
        """

        with self._state_lock:
            if self.parameter_handler is None or self.native_core is None:
                return False, "Configuration server is not configured"

            try:
                candidate_values = dict(
                    self.server_values if validation_values is None else validation_values
                )
                candidate_values[parameter_name] = value
                self.native_core.validate_parameter_value(
                    parameter_name,
                    value,
                    self._parameter_type(parameter_name),
                    self._candidate_parameter_map(candidate_values),
                    allow_constant_override,
                )
                self.native_core.validate_parameter_map(
                    self._candidate_parameter_map(candidate_values),
                    True,
                    [parameter_name],
                )
            except Exception as exc:
                return False, str(exc)

            target_nodes = [
                node_fq_name
                for node_fq_name in self._group_nodes_for_parameter(parameter_name)
                if node_fq_name in self.node_registry
            ]
            # A node that has just announced itself is reconciled first. Only
            # a value that must be live scans the whole graph for one.
            if not target_nodes and (require_targets or self.pending_node_notifications):
                self.reconcile_nodes()
                target_nodes = [
                    node_fq_name
                    for node_fq_name in self._group_nodes_for_parameter(parameter_name)
                    if node_fq_name in self.node_registry
                ]
            # A declarer that is not running takes the value when it starts:
            # a stopped stack, or a hosted node (the behavior tree's) whose
            # host is not active. Its registry entry outlives it for a grace
            # period; it is never a node that refuses the update.
            target_nodes = self._running_parameter_nodes(target_nodes)
            if require_targets and not target_nodes:
                return False, f"No running nodes currently declare '{parameter_name}'"
            if targets_out is not None:
                targets_out[:] = target_nodes

            previous_values = {
                node_fq_name: self.node_registry[node_fq_name].values.get(
                    parameter_name
                )
                for node_fq_name in target_nodes
            }
            successfully_updated_nodes: list[str] = []

            for node_fq_name in target_nodes:
                success, message = self._call_set_parameter(
                    node_fq_name, parameter_name, value
                )
                if not success:
                    self._rollback_parameter_updates(
                        parameter_name, previous_values, successfully_updated_nodes
                    )
                    return False, f"{node_fq_name} rejected update: {message}"

                successfully_updated_nodes.append(node_fq_name)
                updated_record = self.node_registry.get(node_fq_name)
                if updated_record is not None:
                    updated_record.values[parameter_name] = value

            for node_fq_name in target_nodes:
                readback = self._call_get_parameters(node_fq_name, [parameter_name])
                if readback is None:
                    self._rollback_parameter_updates(
                        parameter_name, previous_values, successfully_updated_nodes
                    )
                    return False, f"{node_fq_name} did not confirm the applied value"

                applied_value = readback.get(parameter_name)
                if applied_value != value:
                    self._rollback_parameter_updates(
                        parameter_name, previous_values, successfully_updated_nodes
                    )
                    return False, (
                        f"{node_fq_name} reported {applied_value!r} after applying "
                        f"{parameter_name}={value!r}"
                    )

            if validation_values is None:
                self.parameter_handler.set_param(
                    parameter_name, value, parameter_initialized=False, force_constant=True
                )
            self.server_values[parameter_name] = value
            return True, ""

    def _serialize_current_yaml(self) -> str:
        with self._state_lock:
            if self.parameter_handler is None:
                return ""
            return self.parameter_handler.get_parameters_yaml_string()

    def _serialize_declared_parameters(self) -> str:
        """Each parameter's declaring nodes: the live ones, else the ones last seen.

        After a restart of this server the nodes register again over tens of
        seconds; until then the nodes recorded in the durable state stand in,
        so a client's view (the Runtime API's manifest, a GUI draft keyed on
        it) never flips to a stand-in attribution and back.
        """
        with self._state_lock:
            live = {
                parameter_name: sorted(self._group_nodes_for_parameter(parameter_name))
                for parameter_name in sorted(self.server_values.keys())
                if self._group_nodes_for_parameter(parameter_name)
            }
            known = self._known_declarers_locked()
            changed = {name: nodes for name, nodes in live.items() if known.get(name) != nodes}
            if changed:
                known.update(changed)
                self._record_known_declarers_locked(known)
            grouped = {
                parameter_name: live.get(parameter_name) or known[parameter_name]
                for parameter_name in sorted(self.server_values.keys())
                if live.get(parameter_name) or known.get(parameter_name)
            }
            return yaml.dump(grouped, sort_keys=False)

    def _known_declarers_locked(self) -> dict[str, list[str]]:
        if self._known_declarers is None:
            store = self._tuning_store
            self._known_declarers = store.known_declarers() if store is not None else {}
        return self._known_declarers

    def _record_known_declarers_locked(self, known: dict[str, list[str]]) -> None:
        store = self._tuning_store
        if store is None:
            return
        try:
            store.record_declarers(known)
        except Exception as exc:
            self.get_logger().warning(f"Could not record the parameter declarers: {exc}")

    def _load_snapshot_values(self, file_name: str) -> dict[str, object]:
        reference = self._normalize_parameter_file_reference(
            file_name, default_subdir="snapshots"
        )
        path = resolve_parameter_set_path(self._profile_name, reference)
        with open(path, "r") as file:
            data = yaml.safe_load(file) or {}
        ros_parameters = data.get("/**", {}).get("ros__parameters", {})
        return {
            name: value
            for name, value in ros_parameters.items()
            if name in self.managed_keys
        }

    def _load_parameter_values_from_path(self, path: Path) -> dict[str, object]:
        with open(path, "r", encoding="utf-8") as file:
            data = yaml.safe_load(file) or {}
        ros_parameters = data.get("/**", {}).get("ros__parameters", {})
        return {
            name: value
            for name, value in ros_parameters.items()
            if name in self.managed_keys
        }

    def _write_snapshot_file(
        self,
        file_name: str,
        overwrite: bool,
        *,
        validate_live_nodes: bool = True,
    ) -> Path:
        with self._state_lock:
            reference = self._normalize_parameter_file_reference(
                file_name, default_subdir="snapshots"
            )
            path = resolve_parameter_set_path(self._profile_name, reference)
            path.parent.mkdir(parents=True, exist_ok=True)
            if path.exists() and not overwrite:
                raise FileExistsError(f"Snapshot file '{file_name}' already exists")

            if validate_live_nodes:
                # The registry is a discovery/reconciliation cache and may lag
                # a just-completed SetParameters response. Explicit saves audit
                # fresh live values; transactional runtime snapshots skip this
                # broader audit because the changed value was already read back
                # synchronously by _apply_shared_parameter_update().
                for node_fq_name, record in self.node_registry.items():
                    parameter_names = sorted(
                        set(record.parameter_names).intersection(self.server_values)
                    )
                    if not parameter_names:
                        continue
                    live_values = None
                    for attempt in range(self._PARAMETER_READBACK_ATTEMPTS):
                        live_values = self._call_get_parameters(
                            node_fq_name, parameter_names
                        )
                        if live_values is not None and all(
                            live_values.get(name) == self.server_values[name]
                            for name in parameter_names
                        ):
                            break
                        if attempt + 1 < self._PARAMETER_READBACK_ATTEMPTS:
                            time.sleep(self._PARAMETER_READBACK_RETRY_SEC)
                    if live_values is None:
                        raise RuntimeError(
                            f"Refusing to save because '{node_fq_name}' did not provide fresh parameter readback"
                        )
                    record.values.update(live_values)
                    for parameter_name in parameter_names:
                        node_value = live_values.get(parameter_name)
                        if node_value != self.server_values[parameter_name]:
                            raise RuntimeError(
                                f"Refusing to save inconsistent parameter '{parameter_name}': "
                                f"{node_fq_name} has {node_value!r}, server has {self.server_values[parameter_name]!r}"
                            )

            parameter_file_data = build_parameter_file_data(
                self._effective_boot_values()
            )
            save_parameter_file(path, parameter_file_data)
            return path

    def _set_default_snapshot_file(self, file_name: str) -> None:
        normalized = self._normalize_parameter_file_reference(
            file_name, default_subdir="tracked"
        )
        persist_active_parameter_set_reference(self._profile_name, normalized)
        self._default_parameter_file_path = resolve_parameter_set_path(
            self._profile_name, normalized
        )

    def _capture_boot_configuration(self) -> None:
        self._boot_server_values = dict(self.server_values)
        self._boot_current_parameter_file = self.current_parameter_file
        self._boot_default_parameter_file_path = self._default_parameter_file_path
        self._boot_default_snapshot_file_name = self._default_snapshot_file_name()
        self._runtime_snapshot_file_name = None

    def _new_runtime_snapshot_file_name(self) -> str:
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        return f"{self._RUNTIME_SNAPSHOT_PREFIX}{timestamp}.yaml"

    def _is_active_set(self, file_name: Optional[str]) -> bool:
        """Whether the profile's selector names this set: the file a boot reads."""
        if not file_name:
            return False
        try:
            reference = self._normalize_parameter_file_reference(
                file_name, default_subdir="snapshots"
            )
            return reference == self._default_snapshot_file_name()
        except Exception:  # silent: a status read never fails; the fallback stands in
            return False

    def _delete_runtime_snapshot_file(self, file_name: Optional[str]) -> None:
        if not file_name or not Path(file_name).name.startswith(
            self._RUNTIME_SNAPSHOT_PREFIX
        ):
            return
        if self._is_active_set(file_name):
            # Never delete the set a boot reads: the next boot would fall back
            # to the tracked default without a word.
            self.get_logger().warning(
                f"Kept runtime parameter snapshot {file_name}: it is the active set"
            )
            return

        try:
            resolve_parameter_set_path(
                self._profile_name,
                self._normalize_parameter_file_reference(
                    file_name, default_subdir="snapshots"
                ),
            ).unlink()
        except FileNotFoundError:  # silent: teardown or cleanup, best effort
            pass

    def _restore_boot_default_parameter_file(self) -> None:
        if self._boot_default_snapshot_file_name:
            persist_active_parameter_set_reference(
                self._profile_name, self._boot_default_snapshot_file_name
            )
        self.current_parameter_file = self._boot_current_parameter_file
        self._default_parameter_file_path = self._boot_default_parameter_file_path

    def _mark_current_configuration_as_default_baseline(
        self, file_name: str, path: Path
    ) -> None:
        self._boot_server_values = dict(self.server_values)
        self._boot_current_parameter_file = file_name
        self._boot_default_parameter_file_path = path
        self._boot_default_snapshot_file_name = file_name

    def _effective_boot_values(self) -> dict[str, object]:
        values = dict(self.server_values)
        values.update(self._pending_boot_values)
        return values

    def _sync_runtime_parameter_file(self) -> str:
        if self._effective_boot_values() == self._boot_server_values:
            removed_file_name = self._runtime_snapshot_file_name
            self._runtime_snapshot_file_name = None
            self._restore_boot_default_parameter_file()
            self._delete_runtime_snapshot_file(removed_file_name)
            if removed_file_name:
                return "Runtime parameter snapshot removed; restored boot default parameter file"
            return ""

        previous_runtime_file_name = self._runtime_snapshot_file_name
        file_name = self._new_runtime_snapshot_file_name()
        reference = self._normalize_parameter_file_reference(
            file_name, default_subdir="snapshots"
        )
        while resolve_parameter_set_path(self._profile_name, reference).exists():
            file_name = self._new_runtime_snapshot_file_name()
            reference = self._normalize_parameter_file_reference(
                file_name, default_subdir="snapshots"
            )

        self._write_snapshot_file(reference, overwrite=False, validate_live_nodes=False)
        try:
            self._set_default_snapshot_file(reference)
        except Exception:
            self._delete_runtime_snapshot_file(reference)
            raise

        self.current_parameter_file = reference
        self._runtime_snapshot_file_name = reference

        if previous_runtime_file_name != reference:
            self._delete_runtime_snapshot_file(previous_runtime_file_name)

        return f"Runtime parameter snapshot updated: {reference}"

    def _load_boot_parameter_file_if_available(self) -> None:
        parameter_file_path = resolve_active_parameter_file(self._profile_name)
        self.current_parameter_file = (
            self._current_parameter_file_reference_for_boot_path(parameter_file_path)
        )
        self._default_parameter_file_path = parameter_file_path
        if not parameter_file_path.exists():
            return

        values = self._load_parameter_values_from_path(parameter_file_path)
        if self.native_core is None:
            raise RuntimeError("Configuration server native core is not initialized")

        self.native_core.validate_parameter_map(
            self._candidate_parameter_map(values),
            True,
        )

        self.parameter_handler.set_params(values)
        self.server_values.update(values)

    def _require_tuning_store(self) -> TuningSessionStore:
        if self._tuning_store is None:
            raise TuningError("configuration tuning store is unavailable")
        return self._tuning_store

    def _restart_semantics(self, parameter_name: str) -> str:
        if self.native_core is None:
            raise TuningError("configuration server is not initialized")
        entry = self.native_core.get_schema_entry(parameter_name)
        if bool(entry.get("constant", False)):
            return "runtime"
        if bool(entry.get("static", False)):
            return "node"
        return "none"

    def _validate_transaction_candidate(
        self, candidate_values: Mapping[str, object]
    ) -> None:
        if self.native_core is None:
            raise TuningError("configuration server is not initialized")
        # The changed parameters first, so a refusal names the edited one
        # (a bound may depend on another parameter: LOW <= HIGH).
        in_force = self.server_values
        changed = sorted(
            name for name, value in candidate_values.items()
            if name not in in_force or in_force[name] != value
        )
        self.native_core.validate_parameter_map(
            self._candidate_parameter_map(dict(candidate_values)),
            True,
            changed,
        )

    def _transaction_observations(
        self, parameter_names: Sequence[str]
    ) -> dict[str, object]:
        observed: dict[str, object] = {}
        for parameter_name in sorted(set(parameter_names)):
            nodes = self._group_nodes_for_parameter(parameter_name)
            if not nodes:
                observed[parameter_name] = self.server_values.get(parameter_name)
                continue
            by_node: dict[str, object] = {}
            for node in sorted(nodes):
                values = self._call_get_parameters(node, [parameter_name])
                by_node[node] = None if values is None else values.get(parameter_name)
            unique = {json.dumps(value, sort_keys=True) for value in by_node.values()}
            observed[parameter_name] = (
                next(iter(by_node.values())) if len(unique) == 1 else by_node
            )
        return observed

    @staticmethod
    def _canonical_json(value: Mapping[str, object]) -> str:
        return json.dumps(
            value,
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
            allow_nan=False,
        )

    def _parse_transaction_request(self, raw: str) -> dict[str, object]:
        try:
            value = json.loads(raw)
        except (TypeError, json.JSONDecodeError) as exc:
            raise TuningError(
                f"configuration transaction request is invalid JSON: {exc}"
            ) from exc
        if not isinstance(value, dict) or raw != self._canonical_json(value):
            raise TuningError(
                "configuration transaction request must be canonical JSON"
            )
        if set(value) != {
            "schema",
            "request_id",
            "expected_revision",
            "operator_id",
            "edits",
        }:
            raise TuningError(
                "configuration transaction request fields do not match the fixed contract"
            )
        if value["schema"] != "iii.configuration-transaction-request/v1":
            raise TuningError("configuration transaction request schema is unsupported")
        if not isinstance(value["edits"], list):
            raise TuningError("configuration transaction edits must be a list")
        return value

    def _prepare_transaction_edits(
        self, request_edits: Sequence[Mapping[str, object]]
    ) -> list[dict[str, object]]:
        prepared: list[dict[str, object]] = []
        for edit in request_edits:
            if not isinstance(edit, dict) or set(edit) != {"node_id", "name", "value"}:
                raise TuningError(
                    "configuration edit fields do not match the fixed request contract"
                )
            name = edit["name"]
            if not isinstance(name, str) or name not in self.managed_keys:
                raise TuningError("configuration edit names an unmanaged parameter")
            if self.native_core is None:
                raise TuningError("configuration server is not initialized")
            entry = self.native_core.get_schema_entry(name)
            if bool(entry.get("readonly", False) or entry.get("read_only", False)):
                raise TuningError(f"configuration parameter is read-only: {name}")
            # Every write (GUI, CLI sync, snapshot load, legacy service)
            # passes here: the value takes the schema's type, so a whole
            # float sent as JSON 3 is set, persisted and journalled as 3.0.
            try:
                value = coerce_to_schema_type(name, entry["type"], edit["value"])
            except (TypeError, ValueError) as exc:
                raise TuningError(str(exc)) from exc
            prepared.append(
                {
                    "node_id": edit["node_id"],
                    "name": name,
                    "value": value,
                    "restart_required": self._restart_semantics(name),
                }
            )
        return prepared

    def _legacy_transaction(
        self, *, parameter_name: str, value: object
    ) -> dict[str, object]:
        status = self._require_tuning_store().status()
        request_seed = {
            "parameter": parameter_name,
            "value": value,
            "revision": status["revision"],
            "timestamp": self._utc_now(),
        }
        request_id = (
            "legacy-"
            + hashlib.sha256(
                self._canonical_json(request_seed).encode("utf-8")
            ).hexdigest()[:32]
        )
        return self._execute_configuration_transaction(
            {
                "schema": "iii.configuration-transaction-request/v1",
                "request_id": request_id,
                "expected_revision": status["revision"],
                "operator_id": "legacy-service",
                "edits": [
                    {
                        "node_id": "configuration",
                        "name": parameter_name,
                        "value": value,
                    }
                ],
            }
        )

    def _rollback_transaction(
        self,
        plan: TransactionPlan,
        *,
        updated_live_names: Sequence[str],
        restore: Optional[Callable[[], object]] = None,
        require_live_targets: bool = True,
    ) -> tuple[bool, dict[str, object], str | None]:
        errors: list[str] = []
        self._pending_boot_values = dict(plan.previous_pending_boot_values)
        previous_values = {
            **plan.previous_active_values,
            **plan.previous_pending_boot_values,
        }
        for name in reversed(list(updated_live_names)):
            success, message = self._apply_shared_parameter_update(
                name,
                plan.previous_active_values[name],
                require_targets=require_live_targets,
                allow_constant_override=True,
                validation_values=previous_values,
            )
            if not success:
                errors.append(f"{name}: {message}")
        if updated_live_names:
            try:
                self.parameter_handler.set_params(
                    {name: self.server_values[name] for name in updated_live_names}
                )
            except Exception as exc:
                errors.append(f"parameter handler: {exc}")
        try:
            (restore or self._sync_runtime_parameter_file)()
        except Exception as exc:
            errors.append(f"persistence: {exc}")
        observations = self._transaction_observations(
            [edit["name"] for edit in plan.edits]
        )
        for name in updated_live_names:
            if observations.get(name) != plan.previous_active_values.get(name):
                errors.append(
                    f"{name}: observed {observations.get(name)!r}, expected rollback value "
                    f"{plan.previous_active_values.get(name)!r}"
                )
        return not errors, observations, "; ".join(errors) or None

    def _execute_configuration_transaction(
        self,
        document: Mapping[str, object],
        *,
        persist: Optional[Callable[[], object]] = None,
        restore: Optional[Callable[[], object]] = None,
        require_live_targets: bool = False,
    ) -> dict[str, object]:
        """Prepare, apply, persist and commit one durable batch.

        ``persist`` writes the accepted values to disk; by default a runtime
        snapshot that becomes the active set (GUI Apply). ``restore`` undoes
        a custom ``persist`` when the batch is compensated.

        A runtime-changeable value no running node declares (the stack is
        stopped, or its node is not running) is accepted: it is persisted in
        the active set, which the node reads when it starts, and the server
        holds it for the node's reconciliation. Its result says so
        (``tuning.NOT_RUNNING_MESSAGE``); the names are kept in
        ``_transaction_not_running``. ``require_live_targets=True`` refuses
        such a value instead.
        """

        self._transaction_not_running = []
        self._transaction_in_progress = True
        try:
            return self._run_configuration_transaction(
                document,
                persist=persist,
                restore=restore,
                require_live_targets=require_live_targets,
            )
        finally:
            self._transaction_in_progress = False

    def _run_configuration_transaction(
        self,
        document: Mapping[str, object],
        *,
        persist: Optional[Callable[[], object]],
        restore: Optional[Callable[[], object]],
        require_live_targets: bool,
    ) -> dict[str, object]:
        store = self._require_tuning_store()
        request_edits = self._prepare_transaction_edits(document["edits"])
        current_status = store.status()
        active_values = (
            dict(current_status["active_values"])
            if current_status["session_id"] is not None
            else dict(self.server_values)
        )
        persisted_values = (
            dict(current_status["persisted_values"])
            if current_status["session_id"] is not None
            else self._effective_boot_values()
        )
        plan_or_result = store.prepare(
            baseline_values=active_values,
            persisted_values=persisted_values,
            pending_boot_values=self._pending_boot_values,
            request_id=document["request_id"],
            expected_revision=document["expected_revision"],
            operator_id=document["operator_id"],
            edits=request_edits,
            validate_candidate=self._validate_transaction_candidate,
        )
        if not isinstance(plan_or_result, TransactionPlan):
            return plan_or_result
        plan = plan_or_result
        updated_live_names: list[str] = []
        not_running: list[str] = []
        commit_started = False
        # The batch is validated as a whole by prepare(); each live step is
        # checked against the values the batch ends with.
        final_values = {
            **plan.desired_active_values,
            **plan.desired_pending_boot_values,
        }
        try:
            for edit in plan.edits:
                name = edit["name"]
                if edit["restart_required"] != "none":
                    # A value set back to the one the running graph booted
                    # with is no longer pending; follow the durable plan.
                    if name in plan.desired_pending_boot_values:
                        self._pending_boot_values[name] = edit["value"]
                    else:
                        self._pending_boot_values.pop(name, None)
                    continue
                targets: list[str] = []
                success, message = self._apply_shared_parameter_update(
                    name,
                    edit["value"],
                    require_targets=require_live_targets,
                    validation_values=final_values,
                    targets_out=targets,
                )
                if not success:
                    raise TuningError(message)
                updated_live_names.append(name)
                if not targets:
                    not_running.append(name)
            if updated_live_names:
                self.parameter_handler.set_params(
                    {name: self.server_values[name] for name in updated_live_names}
                )
            (persist or self._sync_runtime_parameter_file)()
            observations = self._transaction_observations(updated_live_names)
            commit_started = True
            result = store.commit(
                plan,
                observed_values=observations,
                persistence_reference=self.current_parameter_file,
                not_running=not_running,
            )
            self._transaction_not_running = sorted(not_running)
            return result
        except Exception as exc:
            # If a commit WAL record reached disk but its state replacement was
            # interrupted, replay it instead of compensating an accepted revision.
            if commit_started:
                try:
                    last_result = store.status().get("last_result")
                except Exception:
                    last_result = None
                if (
                    isinstance(last_result, dict)
                    and last_result.get("transaction_id") == plan.transaction_id
                    and last_result.get("ok") is True
                ):
                    return last_result
            compensated, observations, rollback_error = self._rollback_transaction(
                plan,
                updated_live_names=updated_live_names,
                restore=restore,
                require_live_targets=require_live_targets,
            )
            reason = str(exc)
            if rollback_error:
                reason += f"; compensation failed: {rollback_error}"
            return store.abort(
                plan,
                reason=reason,
                observed_values=observations,
                compensation_succeeded=compensated,
            )

    @_held_write_service(
        "apply_configuration_transaction", "configuration write (batch apply) running", ground_only=_batch_has_boot_only_values
    )
    def apply_configuration_transaction_callback(self, request, response):
        with self._state_lock:
            try:
                document = self._parse_transaction_request(request.request_json)
                before = dict(self.server_values)
                result = self._execute_configuration_transaction(document)
                response.success = bool(result.get("ok"))
                response.message = str(result.get("reason") or "")
                response.result_json = self._canonical_json(result)
                self._log_transaction_result(result, before)
            except Exception as exc:
                response.success = False
                response.message = str(exc)
                response.result_json = ""
                self.get_logger().warn(f"configuration transaction failed: {exc}")
            return response

    _LOGGED_CHANGES = 8

    def _log_transaction_result(
        self, result: Mapping[str, object], before: Mapping[str, object]
    ) -> None:
        """One line per transaction: the values applied, or why it was refused."""

        if not result.get("ok"):
            self.get_logger().warn(f"configuration refused: {result.get('reason') or 'no reason given'}")
            return
        entries = [entry for entry in (result.get("results") or []) if isinstance(entry, Mapping)]
        changes = [
            f"{entry.get('name')}: {_short(before.get(entry.get('name')))} -> {_short(entry.get('persisted_value'))}"
            for entry in entries
        ]
        shown = changes[: self._LOGGED_CHANGES]
        if len(changes) > len(shown):
            shown.append(f"(+{len(changes) - len(shown)} more)")
        nodes = sorted({str(entry.get("node_id")) for entry in entries if entry.get("node_id")})
        restart = sorted({str(entry.get("restart_required")) for entry in entries}) or ["none"]
        replay = " (replayed)" if result.get("idempotent_replay") else ""
        self.get_logger().info(
            f"configuration applied{replay}: {len(changes)} parameter(s) [{', '.join(shown)}] "
            f"to {', '.join(nodes) or 'no running node'}; "
            f"persisted={result.get('persistence_reference') is not None}; restart={'/'.join(restart)}"
        )

    _DEFAULT_SYNC_REQUEST_SCHEMA = "iii.configuration-default-sync-request/v1"
    _DEFAULT_SYNC_RESULT_SCHEMA = "iii.configuration-default-sync-result/v1"
    _DEFAULT_SET_REFERENCE = "tracked/default.yaml"
    _PRE_SYNC_SNAPSHOT_PREFIX = "pre_sync_"

    def _parse_default_sync_request(self, raw: str) -> dict[str, object]:
        document = self._parse_canonical_request(
            raw,
            schema=self._DEFAULT_SYNC_REQUEST_SCHEMA,
            fields={
                "schema",
                "request_id",
                "expected_revision",
                "operator_id",
                "edits",
                "expected_default_sha256",
                "sections",
            },
            label="default parameter set sync request",
        )
        edits = document["edits"]
        if (
            not isinstance(edits, list)
            or not edits
            or any(not isinstance(edit, dict) or set(edit) != {"name", "value"} for edit in edits)
        ):
            raise TuningError("default sync edits must be a non-empty list of {name, value}")
        expected = document["expected_default_sha256"]
        if expected is not None and (
            not isinstance(expected, str)
            or len(expected) != 64
            or any(character not in "0123456789abcdef" for character in expected)
        ):
            raise TuningError("expected_default_sha256 must be null or a SHA-256 hex digest")
        sections = document["sections"]
        if sections is not None and (not isinstance(sections, dict) or "/**" in sections):
            raise TuningError("sections must be null or a mapping without the '/**' scope")
        return document

    def _write_pre_sync_snapshot(self, content: bytes) -> str:
        """Copy the living default into a new snapshot; never replaces a file."""

        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        for attempt in range(100):
            suffix = "" if attempt == 0 else f"_{attempt}"
            reference = f"snapshots/{self._PRE_SYNC_SNAPSHOT_PREFIX}{stamp}{suffix}.yaml"
            path = resolve_parameter_set_path(self._profile_name, reference)
            path.parent.mkdir(parents=True, exist_ok=True)
            try:
                descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o640)
            except FileExistsError:
                continue
            with os.fdopen(descriptor, "wb") as stream:
                stream.write(content)
                stream.flush()
                os.fsync(stream.fileno())
            _fsync_directory(path.parent)
            return reference
        raise TuningError("no free pre-sync snapshot name")

    def _sync_default_parameter_set(
        self, document: Mapping[str, object]
    ) -> dict[str, object]:
        """Write values into the living default set and select it, as one batch.

        The values go through the durable batch Apply: runtime-changeable
        values are set on the running nodes and read back, boot-only values
        are persisted and stay pending until III restarts. Instead
        of a runtime snapshot, the accepted values are written into
        ``tracked/default.yaml``, which becomes the active set. The default it
        replaces is first copied to ``snapshots/pre_sync_<UTC>.yaml``. When
        the batch fails, the live values are compensated and the default file
        and selector are put back byte for byte.
        """

        store = self._require_tuning_store()
        if self.native_core is None or self.parameter_handler is None:
            raise TuningError("configuration server is not initialized")
        status = store.status()
        result: dict[str, object] = {
            "schema": self._DEFAULT_SYNC_RESULT_SCHEMA,
            "ok": False,
            "status": "rejected",
            "reason": None,
            "runtime_profile": self._profile_name,
            "set": self._DEFAULT_SET_REFERENCE,
            "snapshot": None,
            "selected": False,
            "live": [],
            "pending": [],
            "not_running": [],
            "restored": None,
            "revision": status["revision"],
            "transaction": None,
        }

        def rejected(reason: str) -> dict[str, object]:
            return {**result, "reason": reason}

        if status["divergent"]:
            return rejected(
                "configuration is divergent; reconcile exact observed values before further writes"
            )
        if document["expected_revision"] != status["revision"]:
            return rejected(
                f"the configuration changed after planning (revision {status['revision']}, "
                f"planned at {document['expected_revision']}); plan again"
            )
        default_path = resolve_parameter_set_path(
            self._profile_name, self._DEFAULT_SET_REFERENCE
        )
        if default_path.is_symlink() or (
            default_path.exists() and not default_path.is_file()
        ):
            return rejected(f"the living default set is not a regular file: {default_path}")
        previous_default = default_path.read_bytes() if default_path.is_file() else None
        actual_sha256 = (
            hashlib.sha256(previous_default).hexdigest()
            if previous_default is not None
            else None
        )
        if actual_sha256 != document["expected_default_sha256"]:
            return rejected("the living default set changed after planning; plan again")
        edits: list[dict[str, object]] = []
        restart: dict[str, str] = {}
        for edit in document["edits"]:
            name = edit["name"]
            if not isinstance(name, str) or name not in self.managed_keys:
                return rejected(f"not a managed parameter: {name}")
            restart[name] = self._restart_semantics(name)
            edits.append({"node_id": "configuration", "name": name, "value": edit["value"]})

        if document["sections"] is not None:
            sections = dict(document["sections"])
        else:
            # A partial sync keeps the replaced default's other sections.
            previous_document = (
                yaml.safe_load(previous_default.decode("utf-8")) if previous_default else None
            )
            sections = (
                {key: value for key, value in previous_document.items() if key != "/**"}
                if isinstance(previous_document, dict)
                else {}
            )

        selector_path = resolve_profile_selector_file(self._profile_name)
        previous_selector = (
            selector_path.read_bytes() if selector_path.is_file() else None
        )
        previous_state = (
            self.current_parameter_file,
            self._default_parameter_file_path,
            dict(self._boot_server_values),
            self._boot_current_parameter_file,
            self._boot_default_parameter_file_path,
            self._boot_default_snapshot_file_name,
            self._runtime_snapshot_file_name,
        )
        # Never overwrite without a copy.
        snapshot = (
            self._write_pre_sync_snapshot(previous_default)
            if previous_default is not None
            else None
        )

        def persist() -> None:
            values = self._effective_boot_values()
            save_parameter_file(
                default_path, {**build_parameter_file_data(values), **sections}
            )
            persist_active_parameter_set_reference(
                self._profile_name, self._DEFAULT_SET_REFERENCE
            )
            self.current_parameter_file = self._DEFAULT_SET_REFERENCE
            self._default_parameter_file_path = default_path
            self._mark_current_configuration_as_default_baseline(
                self._DEFAULT_SET_REFERENCE, default_path
            )
            # The default file now holds the pending boot values too.
            self._boot_server_values = values
            self._runtime_snapshot_file_name = None

        def restore() -> None:
            _restore_file(default_path, previous_default)
            _restore_file(selector_path, previous_selector)
            (
                self.current_parameter_file,
                self._default_parameter_file_path,
                self._boot_server_values,
                self._boot_current_parameter_file,
                self._boot_default_parameter_file_path,
                self._boot_default_snapshot_file_name,
                self._runtime_snapshot_file_name,
            ) = previous_state

        try:
            transaction = self._execute_configuration_transaction(
                {
                    "schema": "iii.configuration-transaction-request/v1",
                    "request_id": document["request_id"],
                    "expected_revision": document["expected_revision"],
                    "operator_id": document["operator_id"],
                    "edits": edits,
                },
                persist=persist,
                restore=restore,
                require_live_targets=False,
            )
        except Exception:
            if snapshot is not None and _file_bytes(default_path) == previous_default:
                self._delete_parameter_set_file(snapshot)
            raise
        durable = store.status()
        ok = bool(transaction.get("ok"))
        # Runtime-changeable values no running node declared: persisted only.
        not_running = list(self._transaction_not_running) if ok else sorted(
            name
            for name, kind in restart.items()
            if kind == "none" and not self._group_nodes_for_parameter(name)
        )
        unchanged = (
            _file_bytes(default_path) == previous_default
            and _file_bytes(selector_path) == previous_selector
        )
        # A previously active set other than the default (also a runtime
        # snapshot of earlier Applies) is left in place as a copy.
        if not ok and snapshot is not None and _file_bytes(default_path) == previous_default:
            # Nothing was replaced, so the copy is not needed.
            self._delete_parameter_set_file(snapshot)
            snapshot = None
        return {
            **result,
            "ok": ok,
            "status": str(transaction.get("status") or ("committed" if ok else "rejected")),
            "reason": transaction.get("reason"),
            "snapshot": snapshot,
            "selected": ok and self.current_parameter_file == self._DEFAULT_SET_REFERENCE,
            "live": sorted(
                name
                for name, kind in restart.items()
                if kind == "none" and name not in not_running
            ),
            "pending": sorted(
                name for name in restart if name in durable["pending_boot_values"]
            ),
            "not_running": not_running,
            "restored": None if ok else unchanged,
            "revision": durable["revision"],
            "transaction": transaction,
        }

    def _delete_parameter_set_file(self, reference: str) -> None:
        try:
            resolve_parameter_set_path(self._profile_name, reference).unlink()
        except FileNotFoundError:  # silent: teardown or cleanup, best effort
            pass

    @_held_write_service(
        "sync_default_parameter_set", "configuration default sync running", ground_only=True
    )
    def sync_default_parameter_set_callback(self, request, response):
        with self._state_lock:
            try:
                document = self._parse_default_sync_request(request.request_json)
                result = self._sync_default_parameter_set(document)
                response.success = bool(result.get("ok"))
                response.message = str(result.get("reason") or "")
                response.result_json = self._canonical_json(result)
            except Exception as exc:
                response.success = False
                response.message = str(exc)
                response.result_json = ""
            return response

    def get_configuration_session_callback(self, request, response):
        del request
        with self._state_lock:
            try:
                status = self._require_tuning_store().status()
                status["pending_boot_values"] = self._reported_pending_boot_values()
                response.success = True
                response.message = ""
                response.session_json = self._canonical_json(
                    {
                        "schema": "iii.configuration-session-status/v1",
                        **status,
                    }
                )
            except Exception as exc:
                response.success = False
                response.message = str(exc)
                response.session_json = ""
            return response

    def get_configuration_journal_callback(self, request, response):
        with self._state_lock:
            try:
                document = self._parse_canonical_request(
                    request.request_json,
                    schema="iii.configuration-journal-request/v1",
                    fields={"schema", "session_id", "after_sequence", "limit"},
                    label="configuration journal request",
                )
                batch = self._require_tuning_store().journal_batch(
                    session_id=document["session_id"],
                    after_sequence=document["after_sequence"],
                    limit=document["limit"],
                )
                response.success = True
                response.message = ""
                response.journal_json = self._canonical_json(batch)
            except Exception as exc:
                response.success = False
                response.message = str(exc)
                response.journal_json = ""
            return response

    def get_parameter_file_callback(self, request, response):
        with self._state_lock:
            try:
                reference, path, content = self._read_parameter_file(request.file)
                response.success = True
                response.message = ""
                response.parameter_yaml = content.decode("utf-8")
                response.content_sha256 = hashlib.sha256(content).hexdigest()
                del reference
            except Exception as exc:
                response.success = False
                response.message = str(exc)
                response.parameter_yaml = ""
                response.content_sha256 = ""
            return response

    def _parse_canonical_request(
        self,
        raw: str,
        *,
        schema: str,
        fields: set[str],
        label: str,
    ) -> dict[str, object]:
        try:
            value = json.loads(raw)
        except (TypeError, json.JSONDecodeError) as exc:
            raise TuningError(f"{label} is invalid JSON: {exc}") from exc
        if not isinstance(value, dict) or raw != self._canonical_json(value):
            raise TuningError(f"{label} must be canonical JSON")
        if set(value) != fields or value.get("schema") != schema:
            raise TuningError(f"{label} fields or schema are invalid")
        return value

    def _read_parameter_file(self, file_name: str) -> tuple[str, Path, bytes]:
        reference = self._normalize_parameter_file_reference(
            file_name, default_subdir="snapshots"
        )
        path = resolve_parameter_set_path(self._profile_name, reference)
        if path.is_symlink() or not path.is_file():
            raise TuningError("configuration snapshot is missing or linked")
        content = path.read_bytes()
        if len(content) > 8 * 1024 * 1024:
            raise TuningError("configuration snapshot exceeds the fixed size limit")
        try:
            values = self._load_parameter_values_from_path(path)
            if self.native_core is None:
                raise TuningError("configuration server is not initialized")
            self.native_core.validate_parameter_map(
                self._candidate_parameter_map(values), True
            )
        except (OSError, UnicodeDecodeError, yaml.YAMLError) as exc:
            raise TuningError(f"configuration snapshot is invalid: {exc}") from exc
        return reference, path, content

    def declare_parameters_callback(self, request, response):
        response.succeeded = False
        response.message = "Remote parameter declaration is no longer supported"
        response.values = []
        return response

    def undeclare_parameters_callback(self, request, response):
        response.succeeded = False
        response.message = "Remote parameter undeclaration is no longer supported"
        return response

    def get_parameter_yaml_callback(self, request, response):
        response.yaml = self._serialize_current_yaml()
        return response

    def get_declared_parameters_callback(self, request, response):
        response.declared_parameters_yaml = self._serialize_declared_parameters()
        return response

    @_write_service
    def save_parameters_callback(self, request, response):
        with self._state_lock:
            file_name = request.file or datetime.now().strftime(
                "snapshot_%Y%m%d_%H%M%S.yaml"
            )
            file_reference = self._normalize_parameter_file_reference(
                file_name, default_subdir="snapshots"
            )
            try:
                self._write_snapshot_file(file_reference, request.overwrite)
            except Exception as exc:
                response.success = False
                response.message = str(exc)
                response.file = ""
                return response

            if request.set_as_default:
                self.current_parameter_file = file_reference
                previous_runtime_file_name = self._runtime_snapshot_file_name
                saved_path = resolve_parameter_set_path(
                    self._profile_name, file_reference
                )
                self._set_default_snapshot_file(file_reference)
                self._mark_current_configuration_as_default_baseline(
                    file_reference, saved_path
                )
                self._runtime_snapshot_file_name = None
                if previous_runtime_file_name != file_reference:
                    self._delete_runtime_snapshot_file(previous_runtime_file_name)

            response.success = True
            response.message = ""
            response.file = file_reference
            return response

    def get_parameter_files_callback(self, request, response):
        parameter_set_root = resolve_parameter_set_path(
            self._profile_name, "tracked/default.yaml"
        ).parents[1]
        response.parameter_files = sorted(
            str(file.relative_to(parameter_set_root))
            for file in parameter_set_root.rglob("*.yaml")
            if file.is_file()
        )
        return response

    @_held_write_service(
        "load_parameters", "configuration snapshot load running", ground_only=True
    )
    def load_parameters_callback(self, request, response):
        with self._state_lock:
            try:
                file_reference = self._normalize_parameter_file_reference(
                    request.file, default_subdir="snapshots"
                )
                values = self._load_snapshot_values(file_reference)
                status = self._require_tuning_store().status()
                active_values = (
                    dict(status["active_values"])
                    if status["session_id"] is not None
                    else dict(self.server_values)
                )
                persisted_values = (
                    dict(status["persisted_values"])
                    if status["session_id"] is not None
                    else self._effective_boot_values()
                )
                edits = []
                for name, value in sorted(values.items()):
                    restart_required = self._restart_semantics(name)
                    current = (
                        persisted_values.get(name)
                        if restart_required != "none"
                        else active_values.get(name)
                    )
                    live_node_drift = (
                        restart_required == "none"
                        and any(
                            record.values.get(name) != value
                            for node_fq_name, record in self.node_registry.items()
                            if node_fq_name in self._group_nodes_for_parameter(name)
                        )
                    )
                    if current != value or live_node_drift:
                        edits.append(
                            {
                                "node_id": "configuration",
                                "name": name,
                                "value": value,
                            }
                        )
            except Exception as exc:
                response.success = False
                response.message = str(exc)
                return response

            if edits:
                request_seed = {
                    "snapshot": file_reference,
                    "revision": status["revision"],
                    "values": values,
                }
                request_id = (
                    "snapshot-load-"
                    + hashlib.sha256(
                        self._canonical_json(request_seed).encode("utf-8")
                    ).hexdigest()[:32]
                )
                result = self._execute_configuration_transaction(
                    {
                        "schema": "iii.configuration-transaction-request/v1",
                        "request_id": request_id,
                        "expected_revision": status["revision"],
                        "operator_id": "legacy-snapshot-load",
                        "edits": edits,
                    }
                )
                if not result.get("ok"):
                    response.success = False
                    response.message = str(
                        result.get("reason") or "snapshot transaction was rejected"
                    )
                    return response

            # The requested file is now reported as the loaded snapshot, even
            # when it already matched and no transaction was required. The
            # active set (the selector, what the next boot reads) keeps the
            # durable values: the runtime snapshot the transaction wrote, or
            # the set already active. A runtime snapshot the selector still
            # names is kept and tracked, so the next write replaces it.
            previous_runtime_file_name = self._runtime_snapshot_file_name
            self.current_parameter_file = file_reference
            if not self._is_active_set(previous_runtime_file_name):
                self._runtime_snapshot_file_name = None
                if previous_runtime_file_name != file_reference:
                    self._delete_runtime_snapshot_file(previous_runtime_file_name)

            if request.set_as_default:
                active_reference = self.current_parameter_file
                active_path = resolve_parameter_set_path(
                    self._profile_name, active_reference
                )
                # The default must hold every durable value: a snapshot that
                # names only some parameters would boot the rest at their
                # schema defaults. Complete it with the values now in force.
                if self._load_parameter_values_from_path(active_path) != self._effective_boot_values():
                    self._write_snapshot_file(
                        active_reference, overwrite=True, validate_live_nodes=False
                    )
                previous_runtime_file_name = self._runtime_snapshot_file_name
                self._set_default_snapshot_file(active_reference)
                self._mark_current_configuration_as_default_baseline(
                    active_reference, active_path
                )
                self._runtime_snapshot_file_name = None
                if previous_runtime_file_name != active_reference:
                    self._delete_runtime_snapshot_file(previous_runtime_file_name)

            response.success = True
            response.message = (
                f"Loaded {file_reference} through configuration transaction"
                if edits
                else f"{file_reference} already matches the durable configuration"
            )
            return response

    @_held_write_service(
        "set_parameter_from_gc", "configuration write (live parameter) running", ground_only=False
    )
    def set_parameter_from_gc_callback(self, request, response):
        with self._state_lock:
            if self.parameter_handler is None or self.native_core is None:
                response.success = False
                response.message = "Configuration server is not configured"
                return response

            try:
                cast_value = self.parameter_handler.cast_param_value(
                    request.parameter_name, request.parameter_string_value
                )
            except Exception as exc:
                response.success = False
                response.message = str(exc)
                return response

            if self._parameter_is_constant(request.parameter_name):
                response.success = False
                response.message = (
                    f"'{request.parameter_name}' is boot-only and cannot be changed live. "
                    "Stop the system, update the parameter set, then start again."
                )
                return response

            result = self._legacy_transaction(
                parameter_name=request.parameter_name, value=cast_value
            )
            response.success = bool(result.get("ok"))
            if response.success:
                response.message = (
                    "Runtime parameter snapshot removed; restored boot default parameter file"
                    if self.current_parameter_file == self._boot_current_parameter_file
                    else f"Runtime parameter snapshot updated: {self.current_parameter_file}"
                )
                if request.parameter_name in self._transaction_not_running:
                    response.message += f"; {NOT_RUNNING_MESSAGE}"
            else:
                response.message = str(
                    result.get("reason") or "parameter update rejected"
                )
            return response

    @_held_write_service(
        "set_boot_parameter", "configuration write (boot-only parameter) running", ground_only=True
    )
    def set_boot_parameter_callback(self, request, response):
        with self._state_lock:
            if self.parameter_handler is None or self.native_core is None:
                response.success = False
                response.message = "Configuration server is not configured"
                return response

            try:
                if not self._parameter_is_constant(request.parameter_name):
                    raise ValueError(
                        f"'{request.parameter_name}' is not a constant parameter"
                    )
                cast_value = self.parameter_handler.cast_param_value(
                    request.parameter_name,
                    request.parameter_string_value,
                )
            except Exception as exc:
                response.success = False
                response.message = str(exc)
                return response

            result = self._legacy_transaction(
                parameter_name=request.parameter_name, value=cast_value
            )
            response.success = bool(result.get("ok"))
            response.message = (
                "Boot parameter persisted; only valid after system restart"
                if response.success
                else str(result.get("reason") or "boot parameter update rejected")
            )
            response.persisted_parameter_file = self.current_parameter_file
            return response

    def get_pending_boot_parameters_callback(self, request, response):
        del request
        with self._state_lock:
            response.pending_parameters_yaml = yaml.safe_dump(
                self._reported_pending_boot_values(),
                sort_keys=True,
            )
            response.persisted_parameter_file = self.current_parameter_file
            return response

    @_held_write_service(
        "activate_pending_boot_parameters", "activating pending boot parameters", ground_only=True
    )
    def activate_pending_boot_parameters_callback(self, request, response):
        del request
        with self._state_lock:
            if self.parameter_handler is None or self.native_core is None:
                response.success = False
                response.message = "Configuration server is not configured"
                return response
            if not self._pending_boot_values:
                if self._boot_mismatches:
                    # Re-read the whole graph: a node started since holds the value.
                    self.node_registry.clear()
                    self.pending_node_notifications.update(self._get_node_fq_names())
                    self.reconcile_nodes()
                    if self._boot_mismatches:
                        response.success = False
                        response.message = (
                            "running nodes hold other boot-only values than the active set: "
                            + ", ".join(sorted(self._boot_mismatches))
                        )
                        response.activated_parameter_names = []
                        return response
                response.success = True
                response.message = "No boot parameters are pending"
                response.activated_parameter_names = []
                return response

            activated_names = sorted(self._pending_boot_values)
            try:
                effective_values = self._effective_boot_values()
                self.native_core.validate_parameter_map(
                    self._candidate_parameter_map(effective_values),
                    True,
                )
                activated = {
                    parameter_name: self._pending_boot_values[parameter_name]
                    for parameter_name in activated_names
                }
                self.parameter_handler.set_params(activated)
                self.server_values.update(activated)
                self.node_registry.clear()
                self.pending_node_notifications.update(self._get_node_fq_names())
                self.reconcile_nodes()
                missing = [
                    name
                    for name in activated_names
                    if not self._group_nodes_for_parameter(name)
                ]
                if missing:
                    raise TuningError(
                        "fresh runtime did not declare pending parameters: "
                        + ", ".join(missing)
                    )
                observations = self._transaction_observations(activated_names)
                confirmation = self._require_tuning_store().confirm_pending_boot(
                    observed_values=observations
                )
                self._pending_boot_values.clear()
                active_path = resolve_parameter_set_path(
                    self._profile_name, self.current_parameter_file
                )
                self._mark_current_configuration_as_default_baseline(
                    self.current_parameter_file,
                    active_path,
                )
                self._runtime_snapshot_file_name = None
            except Exception as exc:
                try:
                    durable = self._require_tuning_store().status()
                    durable_values = {
                        parameter_name: durable["active_values"][parameter_name]
                        for parameter_name in activated_names
                        if parameter_name in durable["active_values"]
                    }
                    self.server_values.update(durable_values)
                    self.parameter_handler.set_params(durable_values)
                except Exception as restore_exc:
                    self.get_logger().error(
                        f"activating pending boot parameters failed ({exc}) and restoring the durable values "
                        f"failed too: {restore_exc}; the server values may differ from the nodes until the next "
                        "reconcile"
                    )
                response.success = False
                response.message = str(exc)
                return response

            response.success = True
            response.message = (
                "Pending boot parameters activated after fresh whole-graph readback; "
                f"revision {confirmation['revision']}"
            )
            response.activated_parameter_names = activated_names
            return response

    def get_current_parameter_file_callback(self, request, response):
        with self._state_lock:
            response.current_parameter_file = self.current_parameter_file
            response.default_parameter_file = self._default_snapshot_file_name()
            return response

    @_write_service
    def set_current_parameter_file_as_default_callback(self, request, response):
        with self._state_lock:
            if not self.current_parameter_file:
                response.success = False
                response.message = "No current parameter file selected"
                return response

            try:
                previous_runtime_file_name = self._runtime_snapshot_file_name
                saved_path = self._write_snapshot_file(
                    self.current_parameter_file, overwrite=True
                )
                self._set_default_snapshot_file(self.current_parameter_file)
                self._mark_current_configuration_as_default_baseline(
                    self.current_parameter_file, saved_path
                )
                self._runtime_snapshot_file_name = None
                if previous_runtime_file_name != self.current_parameter_file:
                    self._delete_runtime_snapshot_file(previous_runtime_file_name)
                response.success = True
                response.message = ""
            except Exception as exc:
                response.success = False
                response.message = str(exc)
            return response


# How long a stop waits for a write in progress before the process ends; the
# daemon's stop timeout for this service is longer (system_spec).
STOP_WRITE_DRAIN_TIMEOUT_SEC = 15.0

# The server's callbacks block on purpose: a public service (cb_group) and the
# graph reconciliation (reconcile_cb_group) each wait for managed nodes'
# parameter-service responses, and those responses (client_cb_group) need a
# thread of their own; the heartbeat and the arming-hold replies a fourth, so
# they keep running while both waits are under way. Exactly that many threads,
# not one per CPU (rclpy's default): a larger pool only adds threads contending
# for the GIL (N63, 2026-12-11).
EXECUTOR_THREADS = 4


def create_executor() -> MultiThreadedExecutor:
    """The executor the server must spin on (see EXECUTOR_THREADS)."""
    return MultiThreadedExecutor(num_threads=EXECUTOR_THREADS)


def main(args=None) -> int:
    """Run the server until SIGTERM or SIGINT; 1 when it cannot initialize.

    A boot-level entity of the system daemon: the daemon stops it with
    SIGTERM at the shutdown and restarts it with a backoff when it exits.
    rclpy's own signal handling is off: on a signal the executor keeps
    spinning while the write in progress (a batch Apply or sync, holding the
    state lock) runs to its end, then every further write is refused and the
    node is torn down. Each journal record is written atomically, so even a
    hard kill leaves a consistent WAL whose prepared record is recovered at
    the next start.
    """
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = threading.Event()

    def request_stop(signum, _frame) -> None:
        stop_requested.set()

    for signum in (signal.SIGTERM, signal.SIGINT):
        signal.signal(signum, request_stop)

    try:
        node = ConfigurationServer()
    except Exception as exc:
        get_logger("configuration_server").error(
            f"Configuration server could not start: {exc}"
        )
        if rclpy.ok():
            rclpy.shutdown()
        return 1

    executor = create_executor()
    executor.add_node(node)
    closer: Optional[threading.Thread] = None
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
            if stop_requested.is_set():
                if closer is None:
                    node.get_logger().info(
                        "Configuration server stopping: finishing the write in progress, refusing new ones."
                    )
                    closer = threading.Thread(
                        target=node.close_writes,
                        kwargs={"timeout_sec": STOP_WRITE_DRAIN_TIMEOUT_SEC},
                        daemon=True,
                    )
                    closer.start()
                elif not closer.is_alive():
                    break
    finally:
        node.begin_shutdown()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def _short(value: object, limit: int = 60) -> str:
    """A value for a log line, cut to ``limit`` characters."""

    text = repr(value)
    return text if len(text) <= limit else text[: limit - 3] + "..."


if __name__ == "__main__":
    sys.exit(main())
