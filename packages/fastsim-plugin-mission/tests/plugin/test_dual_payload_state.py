"""Robot-scoped payload selection survives profile changes and checkpoint replay."""

from copy import deepcopy
from types import SimpleNamespace

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.plugin import MissionPlugin, _payload_key
from fastsim_plugin_mission.task import Ok
from fastsim_plugin_mission.task.config import task_from_dict
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import CuroboAttachmentSelection
from tests.motions.test_models_and_codec import complete_document
from tests.plugin.test_logical_payload_pose import _fixture


@pytest.mark.parametrize("detach_left", [False, True])
def test_checkpoint_prefix_replays_both_anchors_and_independent_release(detach_left):
    document = complete_document()
    template = document["actions"][5]
    actions = []
    for hand, name, operation in (
        ("left", "phone", "attach"), ("right", "charger", "attach"),
        *(([("left", "phone", "detach")]) if detach_left else []),
    ):
        action = deepcopy(template)
        action["name"] = operation + "_" + name
        action["motions"]["change"].update(operation=operation, object=name, link=hand + "_gripper_center")
        actions.append(action)
    document["actions"] = actions
    decoded = task_from_dict(document)
    assert isinstance(decoded, Ok)
    count, selections = MissionPlugin._resume_prefix_state(
        SimpleNamespace(units=decoded.value.actions), len(actions) + 1,
        {"phone": "objects.phone", "charger": "objects.charger"},
    )
    expected = {_payload_key("default", "right_gripper_center"): CuroboAttachmentSelection(
        "objects.charger", "right_gripper_center",
    )}
    if not detach_left:
        expected[_payload_key("default", "left_gripper_center")] = CuroboAttachmentSelection(
            "objects.phone", "left_gripper_center",
        )
    assert selections == expected
    assert count == len(actions)


def test_logical_bindings_collect_other_solver_profile_on_same_robot():
    plugin, target, planning, _, _ = _fixture()
    plugin._curobo_profile_targets[("right_curobo", target.actor)] = target
    plugin._curobo_attachment_selections["right_curobo"] = CuroboAttachmentSelection("charger", "right_tool")
    planning.scene_catalog.links += (SimpleNamespace(
        entity_id="robot", link_id="robot/right", authored_name="right_tool",
    ),)
    bindings = plugin._logical_payload_bindings(planning, target)
    assert [(item.solver_profile, item.selection.object_entity_id, item.owner_link_id) for item in bindings] == [
        ("curobo", "cup", "robot/tool"), ("right_curobo", "charger", "robot/right"),
    ]


@pytest.mark.parametrize("detach_first", [False, True])
def test_compound_checkpoint_restores_each_object_on_one_anchor(detach_first):
    document = complete_document()
    template = document["actions"][5]
    changes = [("phone", "attach"), ("charger", "attach")]
    if detach_first:
        changes.append(("phone", "detach"))
    actions = []
    for name, operation in changes:
        action = deepcopy(template)
        action["name"] = operation + "_" + name
        action["motions"]["change"].update(
            operation=operation, object=name, link="right_gripper_center",
        )
        actions.append(action)
    document["actions"] = actions
    decoded = task_from_dict(document)
    assert isinstance(decoded, Ok)
    task = SimpleNamespace(units=decoded.value.actions)
    aliases = {name: "objects." + name for name in ("phone", "charger")}
    with pytest.raises(PluginContractError, match="more than one payload"):
        MissionPlugin._resume_prefix_state(task, len(actions) + 1, aliases)
    count, selections = MissionPlugin._resume_prefix_state(
        task, len(actions) + 1, aliases, compound_profiles=frozenset({"default"}),
    )
    expected_names = ["charger"] if detach_first else ["phone", "charger"]
    assert selections == {
        _payload_key("default", "right_gripper_center", aliases[name]):
        CuroboAttachmentSelection(aliases[name], "right_gripper_center")
        for name in expected_names
    }
    assert count == len(actions)
