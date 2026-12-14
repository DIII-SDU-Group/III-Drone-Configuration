from __future__ import annotations

import hashlib
import json
from pathlib import Path
import shutil
import stat

import pytest
import yaml

from iii_drone_configuration import (
    ReconciliationError,
    execute_reconciliation,
    materialize_receiver_stage,
    plan_simulation_reconciliation,
    plan_reconciliation,
    resolve_installed_contract_root,
    reconcile_simulation_startup,
    seal_configuration_checkpoint,
    verify_configuration_checkpoint,
    validate_reintroduction_decisions,
    write_reintroduction_decisions,
    write_reintroduction_review,
)


def _canonical(value: object) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":")).encode()


def _rewrite_manifest(root: Path) -> None:
    path = root / "package-manifest.json"
    value = json.loads(path.read_text(encoding="utf-8"))
    for row in value["artifacts"]:
        row["sha256"] = hashlib.sha256((root / row["path"]).read_bytes()).hexdigest()
    for row in value["tracked_sets"]:
        row["sha256"] = hashlib.sha256((root / row["path"]).read_bytes()).hexdigest()
    value["manifest_id"] = hashlib.sha256(
        _canonical({key: item for key, item in value.items() if key != "manifest_id"})
    ).hexdigest()
    path.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")


def _contract(
    tmp_path: Path,
    name: str,
    *,
    extra_default: float | None = None,
    maximum: float = 10.0,
) -> Path:
    root = tmp_path / name
    shutil.copytree(resolve_installed_contract_root(), root, symlinks=False)
    schema_path = root / "schema/parameter_manifest.yaml"
    schema = yaml.safe_load(schema_path.read_text(encoding="utf-8"))
    if extra_default is not None:
        schema["reconciliation_fixture"] = {
            "retired_gain": {
                "type": "float",
                "value": extra_default,
                "min": 0.0,
                "max": maximum,
            }
        }
    schema_path.write_text(yaml.safe_dump(schema, sort_keys=False), encoding="utf-8")
    for profile in ("real", "sim"):
        default_path = root / f"tracked_defaults/{profile}/default.yaml"
        value = yaml.safe_load(default_path.read_text(encoding="utf-8"))
        parameters = value["/**"]["ros__parameters"]
        if extra_default is None:
            parameters.pop("/reconciliation_fixture/retired_gain", None)
        else:
            parameters["/reconciliation_fixture/retired_gain"] = extra_default
        default_path.write_text(
            yaml.safe_dump(value, sort_keys=False), encoding="utf-8"
        )
    _rewrite_manifest(root)
    return root


def _manifest(root: Path) -> str:
    return json.loads((root / "package-manifest.json").read_text())["manifest_id"]


def _plan(
    *,
    old: Path,
    new: Path,
    state: Path,
    operations: Path,
    operation: str,
    old_release: str,
    new_release: str,
    mode: str = "simulation",
    purpose: str = "activation",
):
    return plan_reconciliation(
        old_immutable_root=old,
        new_immutable_root=new,
        writable_state_root=state,
        operations_root=operations,
        operation_id=operation,
        runtime_profile="sim" if mode == "simulation" else "real",
        target_id="sim" if mode == "simulation" else "aircraft-01",
        old_release_id=old_release,
        new_release_id=new_release,
        mode=mode,
        purpose=purpose,
    )


def _initial_state(contract: Path, root: Path, *, profile: str = "sim") -> None:
    virtual_profile = profile in {"sim", "hil"}
    plan = plan_reconciliation(
        old_immutable_root=contract,
        new_immutable_root=contract,
        writable_state_root=root,
        operations_root=root.parent / "operations",
        operation_id=f"initial-{profile}-0001",
        runtime_profile=profile,
        target_id=profile if virtual_profile else "aircraft-01",
        old_release_id="release-old",
        new_release_id="release-old",
        mode="simulation" if virtual_profile else "receiver-staged",
        purpose="startup" if virtual_profile else "activation",
    )
    if profile == "real":
        (root / ".iii-reconciliation-stage.json").parent.mkdir(
            parents=True, exist_ok=True
        )
        (root / ".iii-reconciliation-stage.json").write_text(
            json.dumps(
                {
                    "schema": "iii.configuration-reconciliation-stage/v1",
                    "operation_id": plan.operation_id,
                    "target_id": "aircraft-01",
                }
            )
        )
    assert execute_reconciliation(plan).status == "complete"


def _set_value(path: Path, name: str, value: object) -> None:
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    document["/**"]["ros__parameters"][name] = value
    path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")


def test_identical_startup_reconciliation_is_content_idempotent(tmp_path: Path):
    contract = _contract(tmp_path, "contract")
    state = tmp_path / "state"
    operations = tmp_path / "operations"
    _initial_state(contract, state)
    reconcile_simulation_startup(
        immutable_root=contract,
        writable_state_root=state,
        operations_root=operations,
        runtime_profile="sim",
        target_id="sim",
        release_id="release-old",
    )
    before = {
        path.relative_to(state).as_posix(): path.read_bytes()
        for path in state.rglob("*")
        if path.is_file()
    }

    result = reconcile_simulation_startup(
        immutable_root=contract,
        writable_state_root=state,
        operations_root=operations,
        runtime_profile="sim",
        target_id="sim",
        release_id="release-old",
    )
    after = {
        path.relative_to(state).as_posix(): path.read_bytes()
        for path in state.rglob("*")
        if path.is_file()
    }

    assert result.status == "complete"
    assert after == before


def test_startup_reconciliation_seeds_again_after_the_scope_was_removed(
    tmp_path: Path,
):
    contract = _contract(tmp_path, "contract")
    state = tmp_path / "state"
    operations = tmp_path / "operations"

    def seed():
        return reconcile_simulation_startup(
            immutable_root=contract,
            writable_state_root=state,
            operations_root=operations,
            runtime_profile="sim",
            target_id="sim",
            release_id="release-old",
        )

    seed()
    seeded = {
        path.relative_to(state).as_posix(): path.read_bytes()
        for path in state.rglob("*")
        if path.is_file()
    }
    assert "parameter_sets/sim/tracked/default.yaml" in seeded
    shutil.rmtree(state)

    assert seed().status == "complete"
    assert {
        path.relative_to(state).as_posix(): path.read_bytes()
        for path in state.rglob("*")
        if path.is_file()
    } == seeded


def test_hil_startup_migrates_legacy_sim_target_identity(tmp_path: Path):
    contract = _contract(tmp_path, "contract")
    state = tmp_path / "state"
    operations = tmp_path / "operations"
    _initial_state(contract, state, profile="hil")

    binding_path = state / "state/hil/contract.json"
    binding = json.loads(binding_path.read_text(encoding="utf-8"))
    binding["target_id"] = "sim"
    binding["state_id"] = hashlib.sha256(
        (
            json.dumps(
                {key: value for key, value in binding.items() if key != "state_id"},
                sort_keys=True,
                separators=(",", ":"),
            )
            + "\n"
        ).encode("utf-8")
    ).hexdigest()
    binding_path.write_text(json.dumps(binding, sort_keys=True), encoding="utf-8")

    result = reconcile_simulation_startup(
        immutable_root=contract,
        writable_state_root=state,
        operations_root=operations,
        runtime_profile="hil",
        target_id="hil",
        release_id="release-old",
    )

    assert result.status == "complete"
    assert json.loads(binding_path.read_text(encoding="utf-8"))["target_id"] == "hil"


def _select(root: Path, reference: str) -> None:
    path = root / "profiles/sim.yaml"
    path.write_text(
        yaml.safe_dump(
            {"version": 1, "active_parameter_set": reference}, sort_keys=False
        ),
        encoding="utf-8",
    )


def test_preserves_adds_retires_all_sets_and_requires_bound_review(tmp_path: Path):
    old = _contract(tmp_path, "old", extra_default=2.0)
    removed = _contract(tmp_path, "removed")
    reintroduced = _contract(tmp_path, "reintroduced", extra_default=3.0)
    state = tmp_path / "state"
    operations = tmp_path / "ops"
    _initial_state(old, state)

    tracked = state / "parameter_sets/sim/tracked/default.yaml"
    snapshot = state / "parameter_sets/sim/snapshots/alternate.yaml"
    snapshot.parent.mkdir(parents=True)
    shutil.copyfile(tracked, snapshot)
    _set_value(tracked, "/reconciliation_fixture/retired_gain", 8.0)
    _set_value(snapshot, "/reconciliation_fixture/retired_gain", 7.0)
    _set_value(snapshot, "/control/dt", 0.3)
    _select(state, "snapshots/alternate.yaml")

    retire = _plan(
        old=old,
        new=removed,
        state=state,
        operations=operations,
        operation="retire-parameter-0001",
        old_release="release-old",
        new_release="release-removed",
    )
    assert len(retire.sets) == 2
    assert all(
        "/reconciliation_fixture/retired_gain" in item.removed for item in retire.sets
    )
    assert execute_reconciliation(retire).status == "complete"
    assert (
        "/reconciliation_fixture/retired_gain"
        not in yaml.safe_load(snapshot.read_text())["/**"]["ros__parameters"]
    )
    shadows = [
        json.loads(path.read_text()) for path in state.glob("shadows/sim/**/*.json")
    ]
    selected_shadow = next(
        item for item in shadows if item["set_reference"] == "snapshots/alternate.yaml"
    )
    inactive_shadow = next(
        item for item in shadows if item["set_reference"] == "tracked/default.yaml"
    )
    key = "/reconciliation_fixture/retired_gain"
    assert selected_shadow["entries"][key]["value"] == 7.0
    assert selected_shadow["entries"][key]["restorable"] is True
    assert inactive_shadow["entries"][key]["value"] == 8.0
    assert inactive_shadow["entries"][key]["restorable"] is False

    review_plan = plan_simulation_reconciliation(
        immutable_root=reintroduced,
        writable_state_root=state,
        operations_root=operations,
        runtime_profile="sim",
        target_id="sim",
        release_id="release-reintroduced",
    )
    assert review_plan.review_required is True
    direct_decisions = {
        "snapshots/alternate.yaml:/reconciliation_fixture/retired_gain": "use_old",
        "tracked/default.yaml:/reconciliation_fixture/retired_gain": "use_new_default",
    }
    assert validate_reintroduction_decisions(review_plan, direct_decisions) == dict(
        sorted(direct_decisions.items())
    )
    assert not (
        operations / f"{review_plan.operation_id}-{review_plan.plan_id[:16]}"
    ).exists()
    blocked = execute_reconciliation(review_plan)
    assert blocked.status == "review-required"
    assert (
        yaml.safe_load(snapshot.read_text())["/**"]["ros__parameters"].get(key) is None
    )
    review = write_reintroduction_review(review_plan)
    decisions = write_reintroduction_decisions(
        review,
        direct_decisions,
    )
    completed = reconcile_simulation_startup(
        immutable_root=reintroduced,
        writable_state_root=state,
        operations_root=operations,
        runtime_profile="sim",
        target_id="sim",
        release_id="release-reintroduced",
    )
    assert completed.status == "complete"
    assert yaml.safe_load(snapshot.read_text())["/**"]["ros__parameters"][key] == 7.0
    assert yaml.safe_load(tracked.read_text())["/**"]["ros__parameters"][key] == 3.0
    assert (
        execute_reconciliation(review_plan, decisions_path=decisions).state_id
        == completed.state_id
    )


def test_invalid_legacy_value_is_visible_but_not_selectable(tmp_path: Path):
    old = _contract(tmp_path, "old", extra_default=20.0, maximum=200.0)
    removed = _contract(tmp_path, "removed")
    narrow = _contract(tmp_path, "narrow", extra_default=2.0, maximum=10.0)
    state = tmp_path / "state"
    operations = tmp_path / "ops"
    _initial_state(old, state)
    plan = _plan(
        old=old,
        new=removed,
        state=state,
        operations=operations,
        operation="retire-invalid-0001",
        old_release="release-old",
        new_release="release-removed",
    )
    execute_reconciliation(plan)
    review_plan = _plan(
        old=removed,
        new=narrow,
        state=state,
        operations=operations,
        operation="review-invalid-0001",
        old_release="release-removed",
        new_release="release-narrow",
    )
    item = review_plan.review_items[0]
    assert item["old_canonical_value"] == 20.0
    assert item["old_value_valid"] is False
    assert item["old_value_selectable"] is False
    review = write_reintroduction_review(review_plan)
    with pytest.raises(ReconciliationError, match="cannot be selected"):
        write_reintroduction_decisions(
            review,
            {"tracked/default.yaml:/reconciliation_fixture/retired_gain": "use_old"},
        )


def test_compatible_rollback_rehydrates_only_canonical_active_value(tmp_path: Path):
    old = _contract(tmp_path, "old", extra_default=2.0)
    removed = _contract(tmp_path, "removed")
    state = tmp_path / "state"
    operations = tmp_path / "ops"
    _initial_state(old, state)
    tracked = state / "parameter_sets/sim/tracked/default.yaml"
    key = "/reconciliation_fixture/retired_gain"
    _set_value(tracked, key, 7.0)
    execute_reconciliation(
        _plan(
            old=old,
            new=removed,
            state=state,
            operations=operations,
            operation="retire-for-rollback-0001",
            old_release="release-old",
            new_release="release-removed",
        )
    )
    rollback = _plan(
        old=removed,
        new=old,
        state=state,
        operations=operations,
        operation="rollback-rehydrate-0001",
        old_release="release-removed",
        new_release="release-old",
        purpose="rollback",
    )
    assert rollback.review_required is False
    assert execute_reconciliation(rollback).status == "complete"
    assert yaml.safe_load(tracked.read_text())["/**"]["ros__parameters"][key] == 7.0


def test_shadow_corruption_blocks_planning_without_active_state_mutation(
    tmp_path: Path,
):
    old = _contract(tmp_path, "old", extra_default=2.0)
    removed = _contract(tmp_path, "removed")
    reintroduced = _contract(tmp_path, "reintroduced", extra_default=3.0)
    state = tmp_path / "state"
    operations = tmp_path / "ops"
    _initial_state(old, state)
    execute_reconciliation(
        _plan(
            old=old,
            new=removed,
            state=state,
            operations=operations,
            operation="retire-before-corrupt-0001",
            old_release="release-old",
            new_release="release-removed",
        )
    )
    tracked = state / "parameter_sets/sim/tracked/default.yaml"
    before = tracked.read_bytes()
    shadow = next(state.glob("shadows/sim/**/*.json"))
    value = json.loads(shadow.read_text())
    value["entries"]["/reconciliation_fixture/retired_gain"]["value"] = 9.0
    shadow.write_text(json.dumps(value))
    with pytest.raises(ReconciliationError, match="shadow identity"):
        _plan(
            old=removed,
            new=reintroduced,
            state=state,
            operations=operations,
            operation="reject-corrupt-shadow-0001",
            old_release="release-removed",
            new_release="release-reintroduced",
        )
    assert tracked.read_bytes() == before


def test_shadow_path_provenance_mismatch_fails_closed(tmp_path: Path):
    old = _contract(tmp_path, "old", extra_default=2.0)
    removed = _contract(tmp_path, "removed")
    state = tmp_path / "state"
    operations = tmp_path / "ops"
    _initial_state(old, state)
    execute_reconciliation(
        _plan(
            old=old,
            new=removed,
            state=state,
            operations=operations,
            operation="retire-before-shadow-move-0001",
            old_release="release-old",
            new_release="release-removed",
        )
    )
    shadow = next(state.glob("shadows/sim/**/*.json"))
    wrong = shadow.parents[1] / ("f" * 64) / shadow.name
    wrong.parent.mkdir()
    shadow.rename(wrong)
    with pytest.raises(ReconciliationError, match="path and provenance disagree"):
        _plan(
            old=removed,
            new=removed,
            state=state,
            operations=operations,
            operation="reject-shadow-move-0001",
            old_release="release-removed",
            new_release="release-removed",
        )


def test_review_tamper_partial_cross_binding_and_state_drift_fail(tmp_path: Path):
    old = _contract(tmp_path, "old", extra_default=2.0)
    removed = _contract(tmp_path, "removed")
    reintroduced = _contract(tmp_path, "new", extra_default=3.0)
    state = tmp_path / "state"
    operations = tmp_path / "ops"
    _initial_state(old, state)
    execute_reconciliation(
        _plan(
            old=old,
            new=removed,
            state=state,
            operations=operations,
            operation="retire-review-0001",
            old_release="release-old",
            new_release="release-removed",
        )
    )
    plan = _plan(
        old=removed,
        new=reintroduced,
        state=state,
        operations=operations,
        operation="review-binding-0001",
        old_release="release-removed",
        new_release="release-new",
    )
    review = write_reintroduction_review(plan)
    with pytest.raises(ReconciliationError, match="incomplete"):
        write_reintroduction_decisions(review, {})
    decisions = write_reintroduction_decisions(
        review,
        {
            "tracked/default.yaml:/reconciliation_fixture/retired_gain": "use_new_default"
        },
    )
    value = json.loads(decisions.read_text())
    value["target_id"] = "other-target"
    decisions.write_text(json.dumps(value))
    with pytest.raises(ReconciliationError, match="stale, edited, or cross-bound"):
        execute_reconciliation(plan, decisions_path=decisions)


def test_interrupted_reconciliation_resumes_and_receiver_requires_private_stage(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    contract = _contract(tmp_path, "contract", extra_default=2.0)
    state = tmp_path / "state"
    operations = tmp_path / "ops"
    plan = _plan(
        old=contract,
        new=contract,
        state=state,
        operations=operations,
        operation="interrupted-plan-0001",
        old_release="release-old",
        new_release="release-old",
    )
    import iii_drone_configuration.reconciliation as module

    original = module._atomic_bytes
    calls = 0

    def interrupted(path, data, *, mode=0o640):
        nonlocal calls
        calls += 1
        if calls == 4:
            raise OSError("simulated power loss")
        return original(path, data, mode=mode)

    monkeypatch.setattr(module, "_atomic_bytes", interrupted)
    with pytest.raises(OSError, match="power loss"):
        execute_reconciliation(plan)
    monkeypatch.setattr(module, "_atomic_bytes", original)
    assert execute_reconciliation(plan).status == "complete"

    aircraft_state = tmp_path / "aircraft-state"
    receiver = _plan(
        old=contract,
        new=contract,
        state=aircraft_state,
        operations=tmp_path / "aircraft-ops",
        operation="receiver-stage-0001",
        old_release="release-old",
        new_release="release-old",
        mode="receiver-staged",
    )
    with pytest.raises(ReconciliationError, match="bound staged copy"):
        execute_reconciliation(receiver)


def test_parameter_set_scan_tolerates_atomic_file_renamed_during_walk(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    import iii_drone_configuration.reconciliation as module

    base = tmp_path / "parameter_sets" / "sim" / "tracked"
    base.mkdir(parents=True)
    selected = base / "default.yaml"
    selected.write_text("/**:\n  ros__parameters: {}\n", encoding="utf-8")
    temporary = base / ".default.yaml.atomic"
    temporary.write_text("pending", encoding="utf-8")
    original = Path.lstat

    def renamed(self: Path):
        if self == temporary:
            raise FileNotFoundError(self)
        return original(self)

    monkeypatch.setattr(Path, "lstat", renamed)
    assert module._set_paths(tmp_path, "sim") == {"tracked/default.yaml": selected}


def test_legacy_manifest_sentinel_release_binding_is_repaired(tmp_path: Path):
    contract = _contract(tmp_path, "contract")
    state = tmp_path / "state"
    operations = tmp_path / "ops"
    _initial_state(contract, state)
    binding_path = state / "state/sim/contract.json"
    binding = json.loads(binding_path.read_text(encoding="utf-8"))
    binding["release_id"] = _manifest(contract)
    binding["state_id"] = hashlib.sha256(
        _canonical(
            {key: value for key, value in binding.items() if key != "state_id"}
        ) + b"\n"
    ).hexdigest()
    binding_path.write_bytes(_canonical(binding) + b"\n")

    plan = _plan(
        old=contract,
        new=contract,
        state=state,
        operations=operations,
        operation="repair-legacy-release-binding-0001",
        old_release="release-old",
        new_release="release-new",
    )
    assert execute_reconciliation(plan).status == "complete"
    repaired = json.loads(binding_path.read_text(encoding="utf-8"))
    assert repaired["release_id"] == "release-new"
    assert repaired["manifest_id"] == _manifest(contract)

    repaired["release_id"] = "unrelated-release"
    repaired["state_id"] = hashlib.sha256(
        _canonical(
            {key: value for key, value in repaired.items() if key != "state_id"}
        ) + b"\n"
    ).hexdigest()
    binding_path.write_bytes(_canonical(repaired) + b"\n")
    with pytest.raises(ReconciliationError, match="bound to another"):
        _plan(
            old=contract,
            new=contract,
            state=state,
            operations=operations,
            operation="reject-unrelated-release-binding-0001",
            old_release="release-new",
            new_release="release-next",
        )


def test_checkpoint_round_trip_and_receiver_stage_never_edits_only_copy(tmp_path: Path):
    contract = _contract(tmp_path, "contract")
    state = tmp_path / "state"
    _initial_state(contract, state)
    checkpoint = seal_configuration_checkpoint(
        writable_state_root=state,
        checkpoint_root=tmp_path / "checkpoints",
        target_id="sim",
        runtime_profile="sim",
        schema_version=1,
        release_id="release-old",
        manifest_id=_manifest(contract),
    )
    verified = verify_configuration_checkpoint(Path(checkpoint["path"]))
    assert verified["checkpoint_id"] == checkpoint["checkpoint_id"]
    assert stat.S_IMODE(Path(checkpoint["path"]).stat().st_mode) == 0o555
    assert checkpoint["checkpoint_id"] == hashlib.sha256(
        _canonical(
            {
                key: item
                for key, item in verified.items()
                if key != "checkpoint_id"
            }
        )
    ).hexdigest()
    wrong_name = Path(checkpoint["path"]).parent / ("f" * 64)
    shutil.copytree(checkpoint["path"], wrong_name)
    with pytest.raises(ReconciliationError, match="checkpoint identity"):
        verify_configuration_checkpoint(wrong_name)
    original = (state / "parameter_sets/sim/tracked/default.yaml").read_bytes()
    stage = materialize_receiver_stage(
        source_checkpoint=Path(checkpoint["path"]),
        stage_root=tmp_path / "stages/receiver-stage-0001",
        operation_id="receiver-stage-0001",
        target_id="sim",
    )
    (stage / "parameter_sets/sim/tracked/default.yaml").write_text("changed\n")
    assert (state / "parameter_sets/sim/tracked/default.yaml").read_bytes() == original
    assert (
        verify_configuration_checkpoint(Path(checkpoint["path"]))["checkpoint_id"]
        == checkpoint["checkpoint_id"]
    )


def test_wrong_profile_and_incompatible_contract_fail_before_mutation(tmp_path: Path):
    contract = _contract(tmp_path, "contract")
    with pytest.raises(ReconciliationError, match="only sim"):
        plan_reconciliation(
            old_immutable_root=contract,
            new_immutable_root=contract,
            writable_state_root=tmp_path / "state",
            operations_root=tmp_path / "ops",
            operation_id="wrong-profile-0001",
            runtime_profile="real",
            target_id="sim",
            old_release_id="old",
            new_release_id="new",
            mode="simulation",
        )
    assert not (tmp_path / "state").exists()


def test_receiver_reconciliation_accepts_aircraft_hosted_hil_profile(tmp_path: Path):
    contract = _contract(tmp_path, "contract")
    plan = plan_reconciliation(
        old_immutable_root=contract,
        new_immutable_root=contract,
        writable_state_root=tmp_path / "hil-state",
        operations_root=tmp_path / "hil-ops",
        operation_id="hil-receiver-plan-0001",
        runtime_profile="hil",
        target_id="aircraft-01",
        old_release_id="old",
        new_release_id="new",
        mode="receiver-staged",
    )
    assert plan.runtime_profile == "hil"
    assert plan.parameter_profile == "sim"


def test_receiver_reconciliation_rejects_workstation_sim_profile(tmp_path: Path):
    contract = _contract(tmp_path, "contract")
    with pytest.raises(ReconciliationError, match="only aircraft state"):
        plan_reconciliation(
            old_immutable_root=contract,
            new_immutable_root=contract,
            writable_state_root=tmp_path / "sim-state",
            operations_root=tmp_path / "sim-ops",
            operation_id="sim-receiver-plan-0001",
            runtime_profile="sim",
            target_id="sim",
            old_release_id="old",
            new_release_id="new",
            mode="receiver-staged",
        )
    assert not (tmp_path / "sim-state").exists()


def test_startup_reconciliation_waits_for_a_concurrent_one(tmp_path: Path):
    # Concurrent launches must not plan against a binding another one is
    # about to move (HIL start after a configuration package change).
    import fcntl
    import threading

    contract = _contract(tmp_path, "contract")
    state = tmp_path / "state"
    _initial_state(contract, state)
    done = threading.Event()

    def reconcile() -> None:
        reconcile_simulation_startup(
            immutable_root=contract,
            writable_state_root=state,
            operations_root=tmp_path / "operations",
            runtime_profile="sim",
            target_id="sim",
            release_id="release-old",
        )
        done.set()

    with open(state / ".reconciliation.lock", "a+") as held:
        fcntl.flock(held.fileno(), fcntl.LOCK_EX)
        worker = threading.Thread(target=reconcile)
        worker.start()
        assert not done.wait(0.5)
    worker.join(10)
    assert done.is_set()


_RETIRED_NODE = {
    "flight_data_root": {
        "type": "string",
        "value": "/home/iii/ws/flight-data",
        "constant": True,
    },
    "retention_max_bytes": {
        "type": "int",
        "value": 10000000000,
        "min": 0,
        "constant": True,
    },
}


def _contract_with_mission_node(tmp_path: Path, name: str, *, present: bool) -> Path:
    """A contract with or without a whole mission node's parameters."""

    root = _contract(tmp_path, name)
    schema_path = root / "schema/parameter_manifest.yaml"
    schema = yaml.safe_load(schema_path.read_text(encoding="utf-8"))
    schema["mission"].pop("retired_node", None)
    if present:
        schema["mission"]["retired_node"] = dict(_RETIRED_NODE)
    schema_path.write_text(yaml.safe_dump(schema, sort_keys=False), encoding="utf-8")
    for profile in ("real", "sim"):
        default_path = root / f"tracked_defaults/{profile}/default.yaml"
        value = yaml.safe_load(default_path.read_text(encoding="utf-8"))
        parameters = value["/**"]["ros__parameters"]
        for key, entry in _RETIRED_NODE.items():
            parameters.pop(f"/mission/retired_node/{key}", None)
            if present:
                parameters[f"/mission/retired_node/{key}"] = entry["value"]
        default_path.write_text(
            yaml.safe_dump(value, sort_keys=False), encoding="utf-8"
        )
    _rewrite_manifest(root)
    return root


def test_developer_startup_retires_a_node_removed_from_the_package(tmp_path: Path):
    # A Pi keeps living parameters bound to the package it last ran. A new
    # package that drops a node's parameters (the deleted Mission rosbag
    # recorder) must retire them on the next startup reconciliation, keep
    # every other living value, and record the retired values in a shadow.
    old = _contract_with_mission_node(tmp_path, "old", present=True)
    new = _contract_with_mission_node(tmp_path, "new", present=False)
    state = tmp_path / "state"
    operations = tmp_path / "operations"

    def startup(contract: Path):
        return reconcile_simulation_startup(
            immutable_root=contract,
            writable_state_root=state,
            operations_root=operations,
            runtime_profile="opti_track",
            target_id="opti_track",
            release_id=_manifest(contract),
        )

    assert startup(old).status == "complete"
    living = state / "parameter_sets/opti_track/tracked/default.yaml"
    _set_value(living, "/mission/retired_node/flight_data_root", "/data/flights")
    _set_value(living, "/control/dt", 0.3)

    result = startup(new)

    assert result.status == "complete"
    parameters = yaml.safe_load(living.read_text())["/**"]["ros__parameters"]
    assert not [name for name in parameters if name.startswith("/mission/retired_node/")]
    assert parameters["/control/dt"] == 0.3
    binding = json.loads((state / "state/opti_track/contract.json").read_text())
    assert binding["manifest_id"] == _manifest(new)
    (shadow,) = [
        json.loads(path.read_text())
        for path in state.glob("shadows/opti_track/**/*.json")
    ]
    assert shadow["retired_by_manifest_id"] == _manifest(new)
    assert shadow["entries"]["/mission/retired_node/flight_data_root"]["value"] == (
        "/data/flights"
    )
    assert shadow["entries"]["/mission/retired_node/retention_max_bytes"]["value"] == (
        10000000000
    )

    before = {
        path.relative_to(state).as_posix(): path.read_bytes()
        for path in state.rglob("*")
        if path.is_file()
    }
    assert startup(new).status == "complete"
    assert {
        path.relative_to(state).as_posix(): path.read_bytes()
        for path in state.rglob("*")
        if path.is_file()
    } == before


# Cable landing always runs the line PID (2026-12-09): the controller choice
# and the parameters only the other controllers read left the package.
_RETIRED_CABLE_LANDING = {
    "cable_landing_controller_type": {"type": "string", "value": "line_pid"},
    "cable_landing_reference_truncate_radius": {
        "type": "float", "value": 0.25, "min": 0.01, "max": 1.0,
    },
    "cable_landing_target_upwards_velocity": {
        "type": "float", "value": 0.5, "min": 0.0, "max": 5.0,
    },
}


def _contract_with_cable_landing_choice(tmp_path: Path, name: str) -> Path:
    """The installed contract plus the retired cable-landing controller choice."""

    root = _contract(tmp_path, name)
    schema_path = root / "schema/parameter_manifest.yaml"
    schema = yaml.safe_load(schema_path.read_text(encoding="utf-8"))
    schema["control"]["maneuver_controller"].update(
        {key: dict(entry) for key, entry in _RETIRED_CABLE_LANDING.items()}
    )
    schema_path.write_text(yaml.safe_dump(schema, sort_keys=False), encoding="utf-8")
    for profile in ("real", "sim"):
        default_path = root / f"tracked_defaults/{profile}/default.yaml"
        value = yaml.safe_load(default_path.read_text(encoding="utf-8"))
        parameters = value["/**"]["ros__parameters"]
        for key, entry in _RETIRED_CABLE_LANDING.items():
            parameters[f"/control/maneuver_controller/{key}"] = entry["value"]
        default_path.write_text(
            yaml.safe_dump(value, sort_keys=False), encoding="utf-8"
        )
    _rewrite_manifest(root)
    return root


def test_installed_package_offers_no_cable_landing_controller_choice():
    root = resolve_installed_contract_root()
    schema = yaml.safe_load(
        (root / "schema/parameter_manifest.yaml").read_text(encoding="utf-8")
    )
    maneuver_controller = schema["control"]["maneuver_controller"]
    for key in _RETIRED_CABLE_LANDING:
        assert key not in maneuver_controller
    for profile in ("real", "sim"):
        parameters = yaml.safe_load(
            (root / f"tracked_defaults/{profile}/default.yaml").read_text(encoding="utf-8")
        )["/**"]["ros__parameters"]
        for key in _RETIRED_CABLE_LANDING:
            assert f"/control/maneuver_controller/{key}" not in parameters


@pytest.mark.parametrize("runtime_profile", ["opti_track", "sim", "hil"])
def test_startup_retires_the_cable_landing_controller_choice(
    tmp_path: Path, runtime_profile: str
):
    # A living set from before the change, even one that selected another
    # controller, starts cleanly: the choice is retired into a shadow record and
    # every other living value is kept.
    old = _contract_with_cable_landing_choice(tmp_path, "old")
    new = _contract(tmp_path, "new")
    state = tmp_path / "state"
    operations = tmp_path / "operations"

    def startup(contract: Path):
        return reconcile_simulation_startup(
            immutable_root=contract,
            writable_state_root=state,
            operations_root=operations,
            runtime_profile=runtime_profile,
            target_id=runtime_profile,
            release_id=_manifest(contract),
        )

    assert startup(old).status == "complete"
    (living,) = state.glob("parameter_sets/*/tracked/default.yaml")
    _set_value(
        living, "/control/maneuver_controller/cable_landing_controller_type",
        "trajectory_generator",
    )
    _set_value(living, "/control/dt", 0.3)

    assert startup(new).status == "complete"

    parameters = yaml.safe_load(living.read_text())["/**"]["ros__parameters"]
    for key in _RETIRED_CABLE_LANDING:
        assert f"/control/maneuver_controller/{key}" not in parameters
    assert parameters["/control/dt"] == 0.3
    assert parameters["/control/maneuver_controller/cable_landing_line_pid_ascent_velocity"]
    (shadow,) = [
        json.loads(path.read_text()) for path in state.glob("shadows/**/*.json")
    ]
    assert shadow["retired_by_manifest_id"] == _manifest(new)
    assert shadow["entries"][
        "/control/maneuver_controller/cable_landing_controller_type"
    ]["value"] == "trajectory_generator"


def test_numeric_bounds_support_min_and_max_and_refuse_other_calls():
    # The charger/gripper board thresholds: each its own range and LOW <= HIGH.
    from iii_drone_configuration.reconciliation import ReconciliationError, _bound_value, _validate_candidates

    entries = {
        "/b/high": {"type": "int", "value": 2120, "min": "max(1948, /b/low)", "max": 4095},
        "/b/low": {"type": "int", "value": 2000, "min": 0, "max": "min(2148, /b/high)"},
    }
    assert _validate_candidates({"/b/high": 2120, "/b/low": 2000}, entries)[0]
    assert _validate_candidates({"/b/high": 2148, "/b/low": 2148}, entries)[0]
    ok, reasons = _validate_candidates({"/b/high": 2120, "/b/low": 2130}, entries)
    assert not ok and any("/b/low" in reason for reason in reasons)
    assert not _validate_candidates({"/b/high": 4000, "/b/low": 2149}, entries)[0]
    assert not _validate_candidates({"/b/high": 1947, "/b/low": 100}, entries)[0]
    assert _bound_value("-(1 + 2) * 2", {}) == -6
    for unsafe in ("abs(-3)", "__import__('os')", "min(key=1)", "max()", "(lambda: 1)()"):
        with pytest.raises(ReconciliationError):
            _bound_value(unsafe, {})
