"""The configuration server's feed for flight records (flight_record_feed)."""

from __future__ import annotations

from pathlib import Path

from iii_drone_configuration import flight_record_feed as feed
from iii_drone_configuration.tuning import TransactionPlan, TuningSessionStore

BASELINE = {"/control/gain": 1.0, "/control/mode": "auto", "/frame": "map"}


class Clock:
    def __init__(self) -> None:
        self.value = 0

    def __call__(self) -> str:
        self.value += 1
        return f"2026-12-09T12:00:{self.value:02d}Z"


def store(tmp_path: Path) -> TuningSessionStore:
    return TuningSessionStore(
        root=tmp_path / "tuning",
        target_id="drone",
        runtime_profile="real",
        release_id="a" * 64,
        workspace_id="a" * 64,
        manifest_id="b" * 64,
        now=Clock(),
    )


def _prepare(tuning, *, request_id, revision, operator_id, requested, values=None, pending=None):
    return tuning.prepare(
        baseline_values=values or BASELINE,
        persisted_values={**(values or BASELINE), **(pending or {})},
        pending_boot_values=pending or {},
        request_id=request_id,
        expected_revision=revision,
        operator_id=operator_id,
        edits=[
            {"node_id": "controller", "name": name, "value": value, "restart_required": restart}
            for name, value, restart in requested
        ],
        validate_candidate=lambda _candidate: None,
    )


def entries(tuning: TuningSessionStore) -> list[dict]:
    return tuning.journal_batch(session_id=None, after_sequence=0, limit=1000)["entries"]


def test_source_of_maps_every_writer() -> None:
    assert feed.source_of("iii-gc-v2-browser") == "gui"
    assert feed.source_of("remote-cli") == "cli"
    assert feed.source_of("iii-mcp") == "mcp"
    assert feed.source_of("iii-config-sync") == "sync"
    assert feed.source_of("legacy-service") == "ros_service"
    assert feed.source_of("legacy-snapshot-load") == "snapshot_load"
    assert feed.source_of("someone") == "other:someone"
    assert feed.source_of("") == "unknown"


def test_live_not_running_and_boot_only_results_with_old_and_new_values(tmp_path: Path) -> None:
    tuning = store(tmp_path)
    plan = _prepare(
        tuning,
        request_id="r1",
        revision=0,
        operator_id="iii-gc-v2-browser",
        requested=[("/control/gain", 2.0, "none"), ("/control/mode", "manual", "none"), ("/frame", "odom", "runtime")],
    )
    assert isinstance(plan, TransactionPlan)
    tuning.commit(
        plan,
        observed_values={"/control/gain": 2.0, "/control/mode": "manual"},
        persistence_reference="snapshots/runtime.yaml",
        not_running=["/control/mode"],
    )
    documents = feed.update_documents(entries(tuning), profile="real", parameter_set="snapshots/runtime.yaml")
    assert len(documents) == 1  # the prepared record is left out
    document = documents[0]
    assert document["schema"] == feed.UPDATE_SCHEMA
    assert document["kind"] == "committed"
    assert document["source"] == "gui"
    assert document["t"]
    assert document["wal_sequence"] == 2
    changes = {change["name"]: change for change in document["changes"]}
    assert changes["/control/gain"]["old"] == 1.0
    assert changes["/control/gain"]["new"] == 2.0
    assert changes["/control/gain"]["result"] == feed.RESULT_LIVE
    assert changes["/control/mode"]["result"] == feed.RESULT_NOT_RUNNING
    assert changes["/frame"]["result"] == feed.RESULT_BOOT_ONLY
    assert changes["/frame"]["old"] == "map"
    assert changes["/frame"]["new"] == "odom"


def test_rejections_aborts_and_boot_confirmation(tmp_path: Path) -> None:
    tuning = store(tmp_path)
    # A stale revision is rejected before planning.
    _prepare(tuning, request_id="stale", revision=5, operator_id="remote-cli",
             requested=[("/control/gain", 3.0, "none")])
    plan = _prepare(tuning, request_id="r2", revision=0, operator_id="iii-mcp",
                    requested=[("/control/gain", 4.0, "none")])
    tuning.abort(plan, reason="node rejected", observed_values={"/control/gain": 1.0},
                 compensation_succeeded=True)
    plan = _prepare(tuning, request_id="r3", revision=0, operator_id="iii-config-sync",
                    requested=[("/frame", "odom", "runtime")])
    tuning.commit(plan, observed_values={}, persistence_reference="tracked/default.yaml")
    tuning.confirm_pending_boot(observed_values={"/frame": "odom"})
    documents = feed.update_documents(entries(tuning), profile="real", parameter_set="tracked/default.yaml")
    kinds = [(document["kind"], document["source"]) for document in documents]
    assert kinds == [("rejected", "cli"), ("aborted", "mcp"), ("committed", "sync"), ("boot-confirmed", "system")]
    assert documents[0]["changes"][0]["result"] == feed.RESULT_REJECTED
    assert documents[1]["changes"][0]["result"] == feed.RESULT_ABORTED
    assert documents[1]["reason"] == "node rejected"
    assert documents[3]["changes"] == [{
        "name": "/frame", "new": "odom", "result": feed.RESULT_BOOT_CONFIRMED,
        "message": "boot-only value in force after the cold restart, read back",
    }]


def test_active_set_document_is_complete(tmp_path: Path) -> None:
    source = tmp_path / "default.yaml"
    source.write_text("x: 1\n")
    document = feed.active_set_document(
        profile="real",
        published_at="2026-12-09T12:00:00Z",
        server_started_at="2026-12-09T11:00:00Z",
        parameter_set="tracked/default.yaml",
        default_parameter_set="tracked/default.yaml",
        source_file=source,
        values={"/b": 2, "/a": 1},
        pending_boot_values={"/a": 5},
        status={"revision": 3, "session_id": "s", "wal_sequence": 7},
    )
    assert document["schema"] == feed.ACTIVE_SET_SCHEMA
    assert list(document["values"]) == ["/a", "/b"]
    assert document["parameter_count"] == 2
    assert document["pending_boot_values"] == {"/a": 5}
    assert document["revision"] == 3
    assert document["wal_sequence"] == 7
    assert len(document["source_file_sha256"]) == 64
