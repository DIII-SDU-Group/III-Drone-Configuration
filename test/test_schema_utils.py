import hashlib
import json
from pathlib import Path
import shutil

import pytest
import yaml

from iii_drone_configuration import schema_utils
from iii_drone_configuration.schema_utils import (
    persist_default_parameter_file_name,
    resolve_active_parameter_file,
    resolve_default_parameter_file_name,
    resolve_schema_file,
    runtime_profile_name_from_environment,
    seed_runtime_configuration,
)
from iii_drone_configuration.installed_contracts import (
    load_installed_contract,
    resolve_installed_contract_root,
)
from iii_drone_configuration.reconciliation import ReconciliationError

from conftest import write_bootstrap_parameter_file


# The pose relay's retired managed parameters (the previous contract): the
# relay now takes its settings from the host environment and its calibration
# from a file, and a living set's values go to a reconciliation shadow.
POSE_RELAY_DEFAULTS = {
    "/opti_track/pose_relay/rigid_body_id": -1,
    "/opti_track/pose_relay/lab_ros_domain_id": 0,
    "/opti_track/pose_relay/output_rate_hz": 50.0,
    "/opti_track/pose_relay/stale_timeout_s": 0.15,
    "/opti_track/pose_relay/position_variance_m2": 0.0001,
    "/opti_track/pose_relay/orientation_variance_rad2": 0.0004,
    "/opti_track/pose_relay/send_origin": True,
    "/opti_track/pose_relay/origin_latitude_deg": 55.3672,
    "/opti_track/pose_relay/origin_longitude_deg": 10.431,
    "/opti_track/pose_relay/body_alignment_roll_deg": 0.0,
    "/opti_track/pose_relay/body_alignment_pitch_deg": 0.0,
    "/opti_track/pose_relay/body_alignment_yaw_deg": 0.0,
}
# Their schema entries in the previous contract.
POSE_RELAY_SCHEMA = {
    "rigid_body_id": {"type": "int", "value": -1, "min": -1, "max": 999, "constant": True},
    "lab_ros_domain_id": {"type": "int", "value": 0, "min": 0, "max": 232, "constant": True},
    "output_rate_hz": {"type": "float", "value": 50.0, "min": 10.0, "max": 120.0, "constant": True},
    "stale_timeout_s": {"type": "float", "value": 0.15, "min": 0.05, "max": 1.0, "constant": True},
    "position_variance_m2": {"type": "float", "value": 0.0001, "min": 0.000001, "max": 1.0, "constant": True},
    "orientation_variance_rad2": {"type": "float", "value": 0.0004, "min": 0.000001, "max": 1.0,
                                  "constant": True},
    "send_origin": {"type": "bool", "value": True, "constant": True},
    "origin_latitude_deg": {"type": "float", "value": 55.3672, "min": -90.0, "max": 90.0, "constant": True},
    "origin_longitude_deg": {"type": "float", "value": 10.431, "min": -180.0, "max": 180.0, "constant": True},
    "body_alignment_roll_deg": {"type": "float", "value": 0.0, "min": -180.0, "max": 180.0, "constant": True},
    "body_alignment_pitch_deg": {"type": "float", "value": 0.0, "min": -90.0, "max": 90.0, "constant": True},
    "body_alignment_yaw_deg": {"type": "float", "value": 0.0, "min": -180.0, "max": 180.0, "constant": True},
}


@pytest.fixture(autouse=True)
def isolated_operations(monkeypatch, tmp_path):
    monkeypatch.setenv("III_OPERATIONS_ROOT", str(tmp_path / "operations"))


def _active_parameters(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))["/**"]["ros__parameters"]


def _reserved_opti_track_contract(tmp_path: Path) -> Path:
    """The previous contract: OptiTrack reserved and no pose relay keys."""
    root = tmp_path / "reserved-contract"
    shutil.copytree(resolve_installed_contract_root(), root, symlinks=False)
    profiles_path = root / "profiles.json"
    profiles = json.loads(profiles_path.read_text(encoding="utf-8"))
    for row in profiles["profiles"]:
        if row["runtime_profile"] == "opti_track":
            row["bootable"] = False
    profiles_path.write_text(json.dumps(profiles, indent=2) + "\n", encoding="utf-8")
    schema_path = root / "schema" / "parameter_manifest.yaml"
    schema = yaml.safe_load(schema_path.read_text(encoding="utf-8"))
    schema.pop("opti_track", None)
    schema_path.write_text(yaml.safe_dump(schema, sort_keys=False), encoding="utf-8")
    for profile in ("real", "sim"):
        default_path = root / "tracked_defaults" / profile / "default.yaml"
        document = yaml.safe_load(default_path.read_text(encoding="utf-8"))
        for name in POSE_RELAY_DEFAULTS:
            document["/**"]["ros__parameters"].pop(name, None)
        default_path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    return _rehash(root)


def _pose_relay_contract(tmp_path: Path) -> Path:
    """The previous contract: opti_track bootable and the pose relay's managed parameters."""
    root = tmp_path / "pose-relay-contract"
    shutil.copytree(resolve_installed_contract_root(), root, symlinks=False)
    schema_path = root / "schema" / "parameter_manifest.yaml"
    schema = yaml.safe_load(schema_path.read_text(encoding="utf-8"))
    schema["opti_track"] = {"pose_relay": POSE_RELAY_SCHEMA}
    schema_path.write_text(yaml.safe_dump(schema, sort_keys=False), encoding="utf-8")
    for profile in ("real", "sim"):
        default_path = root / "tracked_defaults" / profile / "default.yaml"
        document = yaml.safe_load(default_path.read_text(encoding="utf-8"))
        document["/**"]["ros__parameters"].update(POSE_RELAY_DEFAULTS)
        if profile == "real":
            document["/**"]["ros__parameters"]["/opti_track/pose_relay/rigid_body_id"] = 10
        default_path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    return _rehash(root)


def _rehash(root: Path) -> Path:
    manifest_path = root / "package-manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    for row in (*manifest["artifacts"], *manifest["tracked_sets"]):
        row["sha256"] = hashlib.sha256((root / row["path"]).read_bytes()).hexdigest()
    manifest["manifest_id"] = hashlib.sha256(
        json.dumps(
            {key: value for key, value in manifest.items() if key != "manifest_id"},
            sort_keys=True,
            separators=(",", ":"),
        ).encode()
    ).hexdigest()
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    return root


def test_resolve_schema_file_uses_only_installed_immutable_contract(
    monkeypatch, tmp_path
):
    monkeypatch.delenv("III_DRONE_SCHEMA_FILE", raising=False)
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("WORKSPACE_DIR", str(Path(__file__).resolve().parents[3]))
    monkeypatch.setenv("SIMULATION", "true")

    schema_path = resolve_schema_file()

    assert (
        schema_path
        == resolve_installed_contract_root() / "schema" / "parameter_manifest.yaml"
    )
    assert not schema_path.resolve().is_relative_to(Path(__file__).resolve().parents[1])


def test_runtime_profile_identity_is_independent_of_simulation_behavior(monkeypatch):
    monkeypatch.setenv("SIMULATION", "true")
    monkeypatch.setenv("III_SYSTEM_PROFILE", "hil")

    assert runtime_profile_name_from_environment() == "hil"

    monkeypatch.delenv("III_SYSTEM_PROFILE")
    assert runtime_profile_name_from_environment() == "sim"


def test_seed_runtime_configuration_populates_config_root_without_overwriting(
    monkeypatch, tmp_path
):
    monkeypatch.delenv("III_DRONE_SCHEMA_FILE", raising=False)
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("WORKSPACE_DIR", str(Path(__file__).resolve().parents[3]))
    monkeypatch.setenv("SIMULATION", "true")

    seeded = seed_runtime_configuration("sim")

    assert (tmp_path / "iii_drone" / "profiles" / "sim.yaml").exists()
    assert (
        tmp_path / "iii_drone" / "parameter_sets" / "sim" / "tracked" / "default.yaml"
    ).exists()
    assert not (tmp_path / "iii_drone" / "parameters").exists()
    assert resolve_active_parameter_file("sim") == (
        tmp_path / "iii_drone" / "parameter_sets" / "sim" / "tracked" / "default.yaml"
    )
    assert (
        resolve_schema_file()
        == resolve_installed_contract_root() / "schema" / "parameter_manifest.yaml"
    )
    assert "profiles/sim.yaml" in seeded

    selector = tmp_path / "iii_drone" / "profiles" / "sim.yaml"
    selector.write_text("custom: true\n", encoding="utf-8")
    with pytest.raises(ReconciliationError, match="selector is malformed"):
        seed_runtime_configuration("sim")


def test_seed_runtime_configuration_never_copies_schema_or_overwrites_parameter_sets(
    monkeypatch, tmp_path
):
    monkeypatch.delenv("III_DRONE_SCHEMA_FILE", raising=False)
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("WORKSPACE_DIR", str(Path(__file__).resolve().parents[3]))
    monkeypatch.setenv("SIMULATION", "true")

    seed_runtime_configuration("sim")
    tracked = (
        tmp_path / "iii_drone" / "parameter_sets" / "sim" / "tracked" / "default.yaml"
    )
    tracked.write_text("custom_parameter_set: true\n", encoding="utf-8")

    with pytest.raises(ReconciliationError, match=r"must contain the '/\*\*' ROS scope"):
        seed_runtime_configuration("sim")

    assert not (tmp_path / "iii_drone" / "parameters").exists()


def test_developer_profiles_seed_independent_parameter_families(monkeypatch, tmp_path):
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("WORKSPACE_DIR", str(Path(__file__).resolve().parents[3]))

    config = tmp_path / "iii_drone"
    for profile_name, parameter_profile in (
        ("hil", "sim"),
        ("real", "real"),
        ("opti_track", "real"),
    ):
        seeded = seed_runtime_configuration(profile_name)
        assert seeded
        assert (config / "profiles" / f"{profile_name}.yaml").is_file()
        assert (
            config / "parameter_sets" / profile_name / "tracked" / "default.yaml"
        ).is_file()
        state = json.loads(
            (config / "state" / profile_name / "contract.json").read_text()
        )
        assert state["runtime_profile"] == profile_name
        assert state["parameter_profile"] == parameter_profile


def test_hil_uses_reconciled_sim_parameters_without_rewriting_them(
    monkeypatch, tmp_path
):
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("WORKSPACE_DIR", str(Path(__file__).resolve().parents[3]))
    config = tmp_path / "iii_drone"
    seeded = seed_runtime_configuration("hil")
    assert seeded

    before = {
        path.relative_to(config): path.read_bytes()
        for path in config.rglob("*")
        if path.is_file()
    }
    # Reconciliation reports its verified document set on each startup, but a
    # stable HIL configuration must remain byte-for-byte unchanged.
    assert seed_runtime_configuration("hil")
    assert seed_runtime_configuration("hil")
    after = {
        path.relative_to(config): path.read_bytes()
        for path in config.rglob("*")
        if path.is_file()
    }

    assert after == before
    assert resolve_active_parameter_file("hil") == (
        config / "parameter_sets" / "hil" / "tracked" / "default.yaml"
    )
    assert (tmp_path / "operations").is_dir()


def test_opti_track_seeds_an_independent_developer_selector(monkeypatch, tmp_path):
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("WORKSPACE_DIR", str(Path(__file__).resolve().parents[3]))
    config = tmp_path / "iii_drone"
    seeded = seed_runtime_configuration("opti_track")

    parameter_file = (
        config / "parameter_sets" / "opti_track" / "tracked" / "default.yaml"
    )
    assert seeded
    assert resolve_active_parameter_file("opti_track") == parameter_file
    assert (config / "profiles" / "opti_track.yaml").is_file()
    assert (config / "state" / "opti_track" / "contract.json").is_file()
    # The real aircraft's living selector is untouched by lab work.
    assert not (config / "parameter_sets" / "real").exists()
    parameters = _active_parameters(parameter_file)
    # The pose relay is no managed node: its settings are host settings.
    assert not [name for name in parameters if name.startswith("/opti_track/pose_relay/")]


def test_reserved_profile_is_refused_before_any_state_is_written(monkeypatch, tmp_path):
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path / "config"))
    monkeypatch.setenv("WORKSPACE_DIR", str(Path(__file__).resolve().parents[3]))
    reserved = _reserved_opti_track_contract(tmp_path)
    monkeypatch.setattr(schema_utils, "resolve_installed_contract_root", lambda: reserved)

    with pytest.raises(ReconciliationError, match="reserved and non-bootable: opti_track"):
        seed_runtime_configuration("opti_track")
    assert not (tmp_path / "config" / "iii_drone" / "parameter_sets").exists()


def test_the_retired_pose_relay_parameters_leave_the_living_set_for_a_shadow(monkeypatch, tmp_path):
    """A living opti_track set calibrated under the previous contract keeps its
    alignment in a reconciliation shadow, where the Runtime API's one-time
    import (opti_track.calibration.import) finds it."""
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("WORKSPACE_DIR", str(Path(__file__).resolve().parents[3]))
    installed = resolve_installed_contract_root()
    previous = _pose_relay_contract(tmp_path)
    monkeypatch.setattr(schema_utils, "resolve_installed_contract_root", lambda: previous)
    assert seed_runtime_configuration("opti_track")
    tracked = tmp_path / "iii_drone" / "parameter_sets" / "opti_track" / "tracked" / "default.yaml"
    document = yaml.safe_load(tracked.read_text(encoding="utf-8"))
    calibrated = {
        "/opti_track/pose_relay/body_alignment_roll_deg": 1.1,
        "/opti_track/pose_relay/body_alignment_pitch_deg": -0.2,
        "/opti_track/pose_relay/body_alignment_yaw_deg": 88.47,
    }
    document["/**"]["ros__parameters"].update(calibrated)
    tracked.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    before = _active_parameters(tracked)
    assert before["/opti_track/pose_relay/rigid_body_id"] == 10

    # Startup on the new contract retires the keys without an operator review.
    monkeypatch.setattr(schema_utils, "resolve_installed_contract_root", lambda: installed)
    assert seed_runtime_configuration("opti_track")

    after = _active_parameters(tracked)
    assert not [name for name in after if name.startswith("/opti_track/pose_relay/")]
    assert {name: value for name, value in before.items() if name in after} == {
        name: value for name, value in after.items() if name in before
    }
    new_manifest_id = load_installed_contract(installed).contract.manifest_id
    shadow_path = (
        tmp_path / "iii_drone" / "shadows" / "opti_track" / new_manifest_id / "tracked" / "default.json"
    )
    shadow = json.loads(shadow_path.read_text(encoding="utf-8"))
    entries = shadow["entries"]
    assert set(entries) == set(POSE_RELAY_DEFAULTS)
    for name, value in {**calibrated, "/opti_track/pose_relay/rigid_body_id": 10}.items():
        assert entries[name]["value"] == value
        assert entries[name]["active_at_retirement"] is True


def test_active_parameter_file_prefers_default_snapshot(monkeypatch, tmp_path):
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("SIMULATION", "true")
    write_bootstrap_parameter_file(
        tmp_path, active_parameter_file="snapshots/custom.yaml"
    )
    snapshot_dir = tmp_path / "iii_drone" / "parameter_sets" / "sim" / "snapshots"
    snapshot_dir.mkdir(parents=True, exist_ok=True)
    snapshot_file = snapshot_dir / "custom.yaml"
    snapshot_file.write_text(
        "/**:\n  ros__parameters:\n    /control/mode: manual\n", encoding="utf-8"
    )

    assert resolve_default_parameter_file_name("sim") == "snapshots/custom.yaml"
    assert resolve_active_parameter_file("sim") == snapshot_file


def test_persist_default_parameter_file_name_updates_bootstrap_file(
    monkeypatch, tmp_path
):
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))
    monkeypatch.setenv("SIMULATION", "true")
    selector = write_bootstrap_parameter_file(tmp_path)

    persist_default_parameter_file_name("sim", "snapshots/next.yaml")

    assert resolve_default_parameter_file_name("sim") == "snapshots/next.yaml"
    assert "snapshots/next.yaml" in selector.read_text(encoding="utf-8")


def test_resolve_active_parameter_file_uses_profile_pointer(monkeypatch, tmp_path):
    monkeypatch.setenv("CONFIG_BASE_DIR", str(tmp_path))

    config_dir = tmp_path / "iii_drone"
    profile_dir = config_dir / "profiles"
    parameter_set_dir = config_dir / "parameter_sets" / "sim" / "tracked"
    profile_dir.mkdir(parents=True)
    parameter_set_dir.mkdir(parents=True)

    active_file = parameter_set_dir / "default.yaml"
    active_file.write_text("/**:\n  ros__parameters: {}\n")
    (profile_dir / "sim.yaml").write_text(
        "version: 1\nactive_parameter_set: tracked/default.yaml\n"
    )

    seed_runtime_configuration("sim")

    assert resolve_active_parameter_file("sim") == active_file
