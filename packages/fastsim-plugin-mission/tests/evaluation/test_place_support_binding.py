"""Support selection follows authored targets or an explicit per-place binding."""

from copy import deepcopy

import pytest
from test_source_release_semantics import _custom_source
from test_source_release_gripper_binding import _compile

from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec


def specification(**fields):
    atom = dict(id="place", kind="place", object_entity_id="objects.item", robot_entity_id="robots.arm",
                goal_xyz_m=[0., 0., .2], **fields)
    return compile_spec({"evaluation": {"atomic_tasks": [atom]}}, sample_id="support", duration_s=5)


def test_world_goal_stays_unbound_without_guessing_nearest_object():
    atom, = specification()["atoms"]
    assert atom["placement_policy"] == "root_distance_and_surface_gap/3"
    assert atom["support_surface"] == dict(support_entity_id=None, support_link_id=None,
        binding_source="support_target_unavailable", threshold_m=.005)


def test_author_target_entity_and_link_are_preserved_as_auditable_candidates():
    atom, = specification(goal_reference_entity_id="articulations.cabinet", goal_reference_link="shelf")["atoms"]
    assert atom["support_surface"] == dict(support_entity_id="articulations.cabinet", support_link_id="shelf",
        binding_source="source_goal_reference", threshold_m=.005)


def test_explicit_support_does_not_change_the_source_object_goal():
    atom, = specification(goal_reference_entity_id="objects.reference-marker", support_surface=dict(
        support_entity_id="objects.tray", binding_source="explicit_evaluation_binding"))["atoms"]
    assert atom["goal_reference_entity_id"] == "objects.reference-marker"
    assert atom["goal_xyz_m"] == [0., 0., .2]
    assert atom["support_surface"]["support_entity_id"] == "objects.tray"
    assert atom["support_surface"]["threshold_m"] == .005


@pytest.mark.parametrize("rule", [
    dict(support_entity_id="objects.item"), dict(support_entity_id=""), dict(threshold_m=0),
    dict(threshold_m=float("nan")), dict(threshold_m=True), dict(unknown_field=True),
])
def test_invalid_binding_or_gap_cannot_silently_change_the_criteria(rule):
    with pytest.raises(ValueError):
        specification(support_surface=rule)


def test_generic_source_place_id_override_is_compiled_and_source_is_not_mutated():
    source = _custom_source()
    place_id = next(a["id"] for a in _compile(source)["atoms"] if a["kind"] == "place")
    source["evaluation"]["place_supports"] = {place_id: dict(support_entity_id="objects.tray")}
    before = deepcopy(source)
    result = _compile(source)
    place = next(a for a in result["atoms"] if a["kind"] == "place")
    assert place["support_surface"]["support_entity_id"] == "objects.tray"
    assert place["support_surface"]["threshold_m"] == .005
    assert source == before


def test_unknown_source_place_id_is_rejected_instead_of_applied_to_another_task():
    source = _custom_source()
    source["evaluation"]["place_supports"] = {"absent-placement": dict(support_entity_id="objects.tray")}
    with pytest.raises(ValueError, match="place_supports"):
        _compile(source)
