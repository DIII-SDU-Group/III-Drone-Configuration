"""The configuration server's feed for flight records (docs/flight-data.md "Parameters").

ROS-free. The configuration server publishes two JSON documents
(``std_msgs/String``, reliable, transient local) that the system daemon
writes into every flight record:

- ``ACTIVE_SET_TOPIC`` (depth 1): the complete active parameter set, every
  managed parameter value the server holds in force, with the set's
  reference (name), source file and its SHA-256, the tuning revision, the
  session and WAL position and the boot-only values pending a restart.
  Published at start and after every change of any of these.
- ``UPDATES_TOPIC`` (depth ``UPDATES_DEPTH``): one document per record of
  the tuning WAL (every write goes through it: GUI and CLI Apply, the
  default-set sync, MCP and other ROS service writes, snapshot loads,
  boot-only values and their confirmation after a cold restart), with the
  time, the source, and per parameter the old and new value and the result.

API:

- ``source_of(operator_id) -> str``: ``gui``, ``cli``, ``mcp``, ``sync``,
  ``calibration``, ``snapshot_load``, ``ros_service``, ``runtime_api``,
  ``system`` or ``other:<operator id>``.
- ``active_set_document(...)``: the active set document.
- ``update_documents(entries, *, profile, parameter_set) -> list[dict]``: the
  update documents of WAL records (``prepared`` records are left out: their
  terminal record follows).
- ``RESULT_*``: the per-parameter results.
"""

from __future__ import annotations

import hashlib
from pathlib import Path
from typing import Any, Iterable, Mapping

from .tuning import BOOT_ONLY_MESSAGE, LIVE_MESSAGE, NOT_RUNNING_MESSAGE

ACTIVE_SET_TOPIC = "/configuration/configuration_server/active_set"
UPDATES_TOPIC = "/configuration/configuration_server/parameter_updates"
UPDATES_DEPTH = 200
ACTIVE_SET_SCHEMA = "iii.configuration-active-set/v1"
UPDATE_SCHEMA = "iii.configuration-parameter-update/v1"

RESULT_LIVE = "applied_live"
RESULT_NOT_RUNNING = "saved_for_node_start"
RESULT_BOOT_ONLY = "pending_boot_only"
RESULT_BOOT_CONFIRMED = "boot_value_confirmed"
RESULT_REJECTED = "rejected"
RESULT_ABORTED = "aborted"
RESULT_DIVERGENT = "divergent"
RESULT_RECONCILED = "divergence_reconciled"

# operator_id -> source. The Runtime API passes the client's label: the GUI's
# browser session, the CLI's remote commands.
_SOURCES = {
    "iii-gc-v2-browser": "gui",
    "remote-cli": "cli",
    "iii-config-sync": "sync",
    "iii-mcp": "mcp",
    "opti-track-calibration": "calibration",
    "legacy-snapshot-load": "snapshot_load",
    "legacy-service": "ros_service",
    "runtime-api": "runtime_api",
    "operator": "runtime_api",
    "system-cold-restart": "system",
    "system-boot": "system",
}

_TERMINAL_KINDS = frozenset({
    "committed", "recovered-commit", "rejected", "aborted", "divergent",
    "boot-confirmed", "divergence-reconciled",
})


def source_of(operator_id: Any) -> str:
    text = str(operator_id or "")
    if text in _SOURCES:
        return _SOURCES[text]
    if text.startswith("iii-gc"):
        return "gui"
    if text.startswith("mcp") or text.startswith("iii-mcp"):
        return "mcp"
    return f"other:{text}" if text else "unknown"


def file_sha256(path: Path | str | None) -> str | None:
    if not path:
        return None
    try:
        return hashlib.sha256(Path(path).read_bytes()).hexdigest()
    except OSError:  # silent: absent or unreadable; the fallback stands in
        return None


def active_set_document(
    *,
    profile: str,
    published_at: str,
    server_started_at: str,
    parameter_set: str,
    default_parameter_set: str,
    source_file: Path | str | None,
    values: Mapping[str, Any],
    pending_boot_values: Mapping[str, Any],
    status: Mapping[str, Any] | None,
) -> dict[str, Any]:
    status = dict(status or {})
    return {
        "schema": ACTIVE_SET_SCHEMA,
        "profile": profile,
        "published_at": published_at,
        "server_started_at": server_started_at,
        "parameter_set": parameter_set,
        "default_parameter_set": default_parameter_set,
        "source_file": str(source_file) if source_file else None,
        "source_file_sha256": file_sha256(source_file),
        "revision": int(status.get("revision") or 0),
        "session_id": status.get("session_id"),
        "wal_sequence": int(status.get("wal_sequence") or 0),
        "divergent": bool(status.get("divergent", False)),
        "parameter_count": len(values),
        "values": {name: values[name] for name in sorted(values)},
        "pending_boot_values": {name: pending_boot_values[name] for name in sorted(pending_boot_values)},
    }


def _result_kind(message: Any, success: Any) -> str:
    text = str(message or "")
    if not success:
        return RESULT_REJECTED
    if text == LIVE_MESSAGE:
        return RESULT_LIVE
    if text == NOT_RUNNING_MESSAGE:
        return RESULT_NOT_RUNNING
    if text == BOOT_ONLY_MESSAGE:
        return RESULT_BOOT_ONLY
    return RESULT_LIVE


def _changes_of(entry: Mapping[str, Any]) -> tuple[list[dict[str, Any]], str | None, str]:
    """(changes, reason, operator id) of one terminal WAL record."""
    kind = entry.get("kind")
    body = entry.get("body") or {}
    plan = body.get("plan") or {}
    result = body.get("result") or {}
    operator_id = str(plan.get("operator_id") or body.get("operator_id") or "")
    reason = result.get("reason")
    if kind == "boot-confirmed":
        confirmed = list((result or {}).get("confirmed") or [])
        observed = body.get("observed_values") or {}
        at_boot = entry.get("request_id") == "system-boot"
        message = (
            "boot-only value in force: III booted from the active set holding it"
            if at_boot
            else "boot-only value in force after the cold restart, read back"
        )
        return (
            [{"name": name, "new": observed.get(name), "result": RESULT_BOOT_CONFIRMED,
              "message": message} for name in confirmed],
            None,
            "system-boot" if at_boot else "system-cold-restart",
        )
    if kind == "divergence-reconciled":
        observed = body.get("observed_values") or result.get("observed_values") or {}
        return (
            [{"name": name, "new": value, "result": RESULT_RECONCILED} for name, value in sorted(observed.items())],
            None,
            operator_id or "system",
        )
    previous_active = plan.get("previous_active_values") or {}
    previous_persisted = plan.get("previous_persisted_values") or {}
    results = {item.get("name"): item for item in result.get("results") or [] if isinstance(item, Mapping)}
    if kind == "rejected" and not plan:
        # A rejection before planning: only the result names the edits.
        return (
            [{"name": name, "node_id": item.get("node_id"), "old": item.get("applied_value"),
              "new": None, "result": RESULT_REJECTED, "message": item.get("message"),
              "restart_required": item.get("restart_required")} for name, item in sorted(results.items())],
            reason,
            operator_id,
        )
    changes = []
    for edit in plan.get("edits") or []:
        name = edit.get("name")
        restart = edit.get("restart_required")
        old = previous_persisted.get(name) if restart not in (None, "none") else previous_active.get(name)
        item = results.get(name) or {}
        if kind in ("committed", "recovered-commit"):
            outcome = _result_kind(item.get("message"), item.get("success", True))
        elif kind == "divergent":
            outcome = RESULT_DIVERGENT
        elif kind == "aborted":
            outcome = RESULT_ABORTED
        else:
            outcome = RESULT_REJECTED
        changes.append({
            "name": name,
            "node_id": edit.get("node_id"),
            "old": old,
            "new": edit.get("value"),
            "result": outcome,
            "message": item.get("message"),
            "restart_required": restart,
        })
    return changes, reason, operator_id


def update_documents(
    entries: Iterable[Mapping[str, Any]], *, profile: str, parameter_set: str
) -> list[dict[str, Any]]:
    documents = []
    for entry in entries:
        kind = entry.get("kind")
        if kind not in _TERMINAL_KINDS:
            continue
        changes, reason, operator_id = _changes_of(entry)
        documents.append({
            "schema": UPDATE_SCHEMA,
            "t": entry.get("timestamp"),
            "profile": profile,
            "kind": kind,
            "session_id": entry.get("session_id"),
            "wal_sequence": entry.get("sequence"),
            "revision": entry.get("revision"),
            "request_id": entry.get("request_id"),
            "transaction_id": entry.get("transaction_id"),
            "operator_id": operator_id,
            "source": source_of(operator_id),
            "parameter_set": parameter_set,
            "reason": reason,
            "changes": changes,
        })
    return documents
