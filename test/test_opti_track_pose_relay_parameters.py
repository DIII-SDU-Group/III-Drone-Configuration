"""The OptiTrack pose relay uses no III managed parameters.

The relay (iii_drone_core opti_track_pose_relay) is a boot-level entity of
the runtime: its settings come from the host's environment
(III_OPTI_TRACK_*, /etc/iii/opti_track.env on the aircraft) and its body
alignment from its calibration file. Neither the schema, its compatibility
copy nor either tracked default holds an /opti_track/pose_relay/ parameter.
Living sets that still hold the retired ones keep their values in a
reconciliation shadow (test_schema_utils), from which the Runtime API's
one-time import reads the calibration.
"""

from pathlib import Path

import pytest
import yaml

from iii_drone_configuration.reconciliation import (
    _flatten_schema,
    _parameter_values_from_document,
    _validate_candidates,
)

CONFIG = Path(__file__).resolve().parents[1] / "config"
PREFIX = "/opti_track/pose_relay/"


def _schema(name: str) -> dict:
    return yaml.safe_load((CONFIG / "parameters" / name).read_text(encoding="utf-8"))


def _tracked_default(profile: str) -> dict:
    document = yaml.safe_load(
        (CONFIG / "parameter_sets" / profile / "tracked" / "default.yaml").read_text(
            encoding="utf-8"
        )
    )
    return _parameter_values_from_document(document, label=f"{profile} default")


@pytest.mark.parametrize("name", ["parameter_manifest.yaml", "parameters.yaml"])
def test_the_schema_declares_no_pose_relay_parameter(name):
    schema = _schema(name)
    assert "opti_track" not in schema
    assert not [entry for entry in _flatten_schema(schema) if entry.startswith(PREFIX)]


@pytest.mark.parametrize("profile", ["real", "sim"])
def test_the_tracked_defaults_hold_no_pose_relay_parameter_and_validate(profile):
    values = _tracked_default(profile)
    assert not [name for name in values if name.startswith(PREFIX)]
    raw = (CONFIG / "parameter_sets" / profile / "tracked" / "default.yaml").read_text(encoding="utf-8")
    assert "pose_relay" not in raw and "rigid_body_id" not in raw
    assert _validate_candidates(values, _flatten_schema(_schema("parameter_manifest.yaml"))) == (True, ())
