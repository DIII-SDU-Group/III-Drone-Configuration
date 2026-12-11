"""/control/maneuver_controller/object_min_standoff_m: the minimum stand-off of
a fly-to-object or hover-by-object target (Core refuses a closer one). It may
never exceed /behavior/target_cable_distance, the mission trees' stand-off, so
the trees' own object maneuvers always pass it."""

from pathlib import Path

import pytest
import yaml

from iii_drone_configuration.reconciliation import (
    _flatten_schema,
    _parameter_values_from_document,
    _validate_candidates,
)

CONFIG = Path(__file__).resolve().parents[1] / "config"
STANDOFF = "/control/maneuver_controller/object_min_standoff_m"
TREE_DISTANCE = "/behavior/target_cable_distance"


def _schema() -> dict:
    return _flatten_schema(
        yaml.safe_load((CONFIG / "parameters" / "parameter_manifest.yaml").read_text(encoding="utf-8")))


def _tracked(profile: str) -> dict:
    document = yaml.safe_load(
        (CONFIG / "parameter_sets" / profile / "tracked" / "default.yaml").read_text(encoding="utf-8"))
    return _parameter_values_from_document(document, label=f"{profile} default")


@pytest.mark.parametrize("profile", ["real", "sim"])
def test_the_tracked_defaults_hold_a_standoff_the_trees_pass(profile):
    values = _tracked(profile)
    assert values[STANDOFF] == 0.5
    assert values[STANDOFF] <= values[TREE_DISTANCE]
    assert _validate_candidates(values, _schema()) == (True, ())


def test_a_minimum_above_the_trees_standoff_is_refused():
    schema = _schema()
    values = dict(_tracked("sim"))
    values[STANDOFF] = values[TREE_DISTANCE] + 0.5
    ok, _ = _validate_candidates(values, schema)
    assert not ok
    # Lowering the trees' distance below the minimum is refused too.
    values = dict(_tracked("sim"))
    values[STANDOFF] = 1.0
    values[TREE_DISTANCE] = 0.7
    ok, _ = _validate_candidates(values, schema)
    assert not ok
