from __future__ import annotations

import pytest

from _fixtures import scene_values
from fastsim_plugin_interactive_debug.errors import InteractiveDebugError
from fastsim_plugin_interactive_debug.inspection import entity_inspection, scene_document


def test_scene_document_exposes_object_robot_and_generic_articulation_state() -> None:
    catalog, state = scene_values(position=0.25, tick=7)
    document = scene_document(catalog, state)
    robot = document["entities"]["robot"]
    assert robot["descriptor"]["kind"] == "robot"
    assert robot["articulation"]["state"]["positions"] == (0.25,)
    door = document["entities"]["door"]
    assert door["descriptor"]["kind"] == "articulation"
    assert door["articulation"]["state"]["positions"] == (0.25,)
    assert document["tick"] == 7


def test_typed_inspection_enforces_kind_and_articulation() -> None:
    catalog, state = scene_values()
    assert entity_inspection(catalog, state, "box", expected_kind="object").kind == "object"
    assert entity_inspection(catalog, state, "door", require_articulation=True).kind == "articulation"
    assert entity_inspection(catalog, state, "robot", require_articulation=True).articulation is not None
    with pytest.raises(InteractiveDebugError) as caught:
        entity_inspection(catalog, state, "box", expected_kind="robot")
    assert caught.value.code == "ENTITY_KIND_MISMATCH"
    with pytest.raises(InteractiveDebugError) as caught:
        entity_inspection(catalog, state, "missing")
    assert caught.value.code == "ENTITY_NOT_FOUND"
