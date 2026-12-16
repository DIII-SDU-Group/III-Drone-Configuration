"""The configuration server's holds at III's arming authority (arming audit D2).

III's arming authority (``arming_authority`` in III-Drone-Mission, a boot
service of the system daemon) has PX4 deny arming while any hold is active.
The configuration server holds arming around every *ground-only* write it
serves (a snapshot load, the default sync, a boot-only value, the activation
of pending boot values, or a batch with a boot-only value), so the aircraft
is never armed on a half-written parameter set, whoever asks: the GUI and
``iii`` through the Runtime API, the parameter cold restart's activation,
``iii config sync``, the MCP and a plain ``ros2 service call``.

A *live* write (runtime-changeable values only) holds nothing: it is allowed
during an active mission or Custom Operation (tuning without ending the
mission), and the mission arms the vehicle itself (Leave Cable arms on the
cable); a hold must never deny that arm. A live value is taken by its node
when the node next reads it, so arming on a live value being written is no
different from arming just before or after the write.

Every ground-only write gets its own hold (owner
``configuration_server/<service>/<n>``), so two writes never release each
other's hold. A hold is refreshed every ``REFRESH_S`` with a ttl of
``TTL_S`` and ends at ``WRITE_HOLD_TIMEOUT_S`` even if the write never
returns (it is released and logged then; D7). Holds are best effort like the
daemon's: PX4 asks its external arming checks every 3 s, so an arm in the
first seconds of a write can still pass.

When the authority is unreachable (no fresh status on
``/arming_authority/status``, or its hold service not available), a
ground-only write waits up to ``REACHABLE_WAIT_S`` for it, then is refused
and changes nothing: these writes are made disarmed and landed, where the
hold matters.
"""

from __future__ import annotations

import itertools
import threading
import time
from typing import Any, Callable

HOLD_SERVICE = "/arming_authority/hold"
STATUS_TOPIC = "/arming_authority/status"
OWNER_PREFIX = "configuration_server"
TTL_S = 10.0
REFRESH_S = 3.0
# The authority publishes its status about once a second.
STATUS_STALE_S = 3.5
# A write's hold ends at this bound even if the write hangs (the Runtime API
# waits 30 s for a transaction).
WRITE_HOLD_TIMEOUT_S = 60.0
# A ground-only write waits this long for an authority that is restarting
# (the parameter cold restart's activation right after III's boot).
REACHABLE_WAIT_S = 5.0
POLL_S = 0.1

OP_HOLD = 0
OP_RELEASE = 1


class ConfigurationArmingHolds:
    """The server's operation holds, sent over its own node; never waits for a reply."""

    def __init__(
        self,
        node: Any,
        *,
        callback_group: Any = None,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
        create: bool = True,
    ):
        self._node = node
        self._clock = clock
        self._sleep = sleep
        self._lock = threading.Lock()
        self._sequence = itertools.count(1)
        # owner -> [reason, sent_at | None, deadline]
        self._wanted: dict[str, list[Any]] = {}
        self._releases: list[str] = []
        self._status_at: float | None = None
        self._client: Any = None
        self._request_type: Any = None
        self._unsent_since: float | None = None
        if create:
            self._create(callback_group)

    def _create(self, callback_group: Any) -> None:
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from iii_drone_interfaces.msg import ArmingAuthorityStatus
        from iii_drone_interfaces.srv import SetArmingHold

        self._request_type = SetArmingHold.Request
        self._client = self._node.create_client(SetArmingHold, HOLD_SERVICE, callback_group=callback_group)
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._node.create_subscription(
            ArmingAuthorityStatus, STATUS_TOPIC, self.handle_status, qos, callback_group=callback_group
        )
        self._node.create_timer(1.0, self.send_due, callback_group=callback_group)

    def _log(self) -> Any:
        return self._node.get_logger()

    # -- the authority --------------------------------------------------------------

    def handle_status(self, message: Any) -> None:
        now = self._clock()
        listed = {str(hold.owner) for hold in getattr(message, "holds", [])}
        with self._lock:
            self._status_at = now
            for owner, wanted in self._wanted.items():
                # Lost by the authority (it restarted): send again at once.
                if wanted[1] is not None and now - wanted[1] > 1.5 and owner not in listed:
                    wanted[1] = None

    def unreachable(self) -> str | None:
        """None while holds reach the authority, else why not."""
        with self._lock:
            status_at = self._status_at
        if status_at is None:
            return "III's arming authority has not reported (it runs while III is booted)"
        age = self._clock() - status_at
        if age > STATUS_STALE_S:
            return f"III's arming authority has not reported for {age:.0f} s"
        if self._client is None or not self._client.service_is_ready():
            return "III's arming authority's hold service is not available"
        return None

    def wait_reachable(self, timeout_s: float) -> str | None:
        """``unreachable()``, after waiting up to ``timeout_s`` for the authority."""
        deadline = self._clock() + max(0.0, timeout_s)
        while True:
            why = self.unreachable()
            if why is None or self._clock() >= deadline:
                return why
            self._sleep(POLL_S)

    # -- the holds ------------------------------------------------------------------

    def acquire(self, operation: str, reason: str, timeout_s: float = WRITE_HOLD_TIMEOUT_S) -> str:
        with self._lock:
            owner = f"{OWNER_PREFIX}/{operation}/{next(self._sequence)}"
            self._wanted[owner] = [reason, None, self._clock() + max(0.0, timeout_s)]
        self.send_due()
        return owner

    def release(self, owner: str) -> bool:
        with self._lock:
            if self._wanted.pop(owner, None) is None:
                return False
            if owner not in self._releases:
                self._releases.append(owner)
        self.send_due()
        return True

    def wanted(self) -> dict[str, str]:
        with self._lock:
            return {owner: wanted[0] for owner, wanted in self._wanted.items()}

    def send_due(self) -> None:
        """Releases, new holds, refreshes and timeouts; never waits for a reply."""
        now = self._clock()
        expired: list[tuple[str, str]] = []
        with self._lock:
            for owner, wanted in list(self._wanted.items()):
                if now >= wanted[2]:
                    del self._wanted[owner]
                    expired.append((owner, wanted[0]))
                    if owner not in self._releases:
                        self._releases.append(owner)
        for owner, reason in expired:
            self._log().warning(
                f"arming hold {owner} ({reason}) ended at its timeout while the write still ran; "
                "arming is no longer held for it"
            )
        client = self._client
        if client is None or not client.service_is_ready():
            with self._lock:
                wanted = sorted(self._wanted)
            if wanted and self._unsent_since is None:
                self._unsent_since = now
                self._log().warning(
                    "III's arming authority is unreachable: arming is NOT held for "
                    f"{', '.join(wanted)}; sent once it is back"
                )
            return
        if self._unsent_since is not None:
            self._log().warning(
                f"III's arming authority is reachable again after {now - self._unsent_since:.0f} s: holds sent"
            )
            self._unsent_since = None
        with self._lock:
            releases, self._releases = self._releases, []
            holds = []
            for owner, wanted in self._wanted.items():
                if wanted[1] is None or now - wanted[1] >= REFRESH_S:
                    wanted[1] = now
                    holds.append((owner, wanted[0]))
        for owner in releases:
            self._call(OP_RELEASE, owner, "")
        for owner, reason in holds:
            self._call(OP_HOLD, owner, reason)

    def _call(self, op: int, owner: str, reason: str) -> None:
        request = self._request_type()
        request.op = op
        request.owner = owner
        request.reason = reason
        request.ttl_s = TTL_S if op == OP_HOLD else 0.0
        future = self._client.call_async(request)

        def done(completed: Any) -> None:
            try:
                response = completed.result()
            except Exception as exc:  # the authority went away
                self._log().warning(f"arming hold {owner}: {exc}")
                return
            if response is not None and not response.accepted:
                self._log().warning(f"the arming authority refused {owner}: {response.message}")

        if hasattr(future, "add_done_callback"):
            future.add_done_callback(done)
