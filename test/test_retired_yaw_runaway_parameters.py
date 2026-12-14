"""The 2026-12-09 yaw-runaway parameters are retired (user decision 2026-12-11).

Perception no longer validates the camera direction against the stored
overview (/perception/pl_dir_computer/corridor_axis_tolerance_rad), and
fly-to-object and hover-by-object follow the perceived cable axis without a
frozen heading (the three /control/maneuver_controller/object_yaw_* limits).
Neither the schema nor either tracked default holds them. Living sets that
still hold them keep their values in a reconciliation shadow.

Mission's own corridor check of the alignment yaw stays.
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
RETIRED = (
    "/perception/pl_dir_computer/corridor_axis_tolerance_rad",
    "/control/maneuver_controller/object_yaw_max_correction_rad",
    "/control/maneuver_controller/object_yaw_max_correction_rate_rad_s",
    "/control/maneuver_controller/object_yaw_consistency_tolerance_rad",
)
KEPT = "/behavior/gripper_alignment_corridor_tolerance_rad"


def _schema() -> dict:
    return yaml.safe_load((CONFIG / "parameters" / "parameter_manifest.yaml").read_text(encoding="utf-8"))


def _tracked_default(profile: str) -> dict:
    document = yaml.safe_load(
        (CONFIG / "parameter_sets" / profile / "tracked" / "default.yaml").read_text(encoding="utf-8")
    )
    return _parameter_values_from_document(document, label=f"{profile} default")


def test_the_schema_declares_no_retired_yaw_runaway_parameter():
    entries = _flatten_schema(_schema())
    assert not [name for name in RETIRED if name in entries]
    # Mission's alignment-yaw corridor check is kept.
    assert KEPT in entries


@pytest.mark.parametrize("profile", ["real", "sim"])
def test_the_tracked_defaults_hold_no_retired_parameter_and_validate(profile):
    values = _tracked_default(profile)
    assert not [name for name in RETIRED if name in values]
    assert _validate_candidates(values, _flatten_schema(_schema())) == (True, ())
