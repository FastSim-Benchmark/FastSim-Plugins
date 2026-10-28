"""An object goal ends before its captured relation to the commanded EE."""

from copy import deepcopy
import math

import pytest

from fastsim_plugin_mission.task.pose.codec import decode_target

from test_source_targets import fixture, grip, joint, resolve


def _target(*, frame="world", boundary_ee="ee", name="world_to_calibrated_goal"):
    pose = dict(source="inline", frame=frame, data=[
        dict(name="candidate-a", position=[1, 2, 3], quaternion=[1, 0, 0, 0]),
        dict(name="candidate-b", position=[4, 5, 6], quaternion=[1, 0, 0, 0]),
    ])
    if frame != "world":
        pose["object"] = "plate"
    if frame == "object_link":
        pose["link"] = "rim"
    suffix = [dict(name="obj_to_" + boundary_ee, from_object="obj", to_link=boundary_ee),
              dict(name=boundary_ee + "_to_approach", position=[9, 8, 7], quaternion=[1, 0, 0, 0])]
    prefix = [] if name == "world_to_obj" else [
        dict(name="calibrated_goal_to_stage", position=[.5, 0, 0],
             quaternion=[math.sqrt(.5), 0, 0, math.sqrt(.5)]),
        dict(name="stage_to_obj", position=[.2, .1, .3], quaternion=[1, 0, 0, 0]),
    ]
    return dict(name=name, pose=pose, trans=prefix + suffix)


def _resolve(target):
    action = dict(type="custom", robot="left", motions=[dict(
        kind="pose", name="unrelated-motion", robot="left", ee="ee", solver_profile="ik", target=target,
    )])
    source, tape, _reader = fixture([joint(1), grip(True), action, grip(False)])

    def forbidden(*_args, **_kwargs):
        pytest.fail("An explicit object-goal prefix must not require robot FK or captured EE relations")

    return resolve(source, tape, forbidden, explicit_target=decode_target(target, "source-target"))


@pytest.mark.parametrize("frame", ["world", "object", "object_link"])
def test_explicit_static_prefix_stops_at_object_to_commanded_ee_and_keeps_all_candidates(frame):
    target = _target(frame=frame)
    before = deepcopy(target)
    result = _resolve(target)
    assert len(result["goal_candidates"]) == 2
    for pose, expected in zip(result["goal_candidates"], ([1.4, 2.2, 3.3], [4.4, 5.2, 6.3]), strict=True):
        assert pose["xyz_m"] == pytest.approx(expected)
    assert result["goal_quat_xyzw"] == pytest.approx([0, 0, math.sqrt(.5), math.sqrt(.5)])
    provenance = result["goal_provenance"]
    assert provenance["derived"] is False and provenance["method"] == "explicit_source_object_relation_target"
    assert [part["name"] for part in provenance["explicit_goal_to_object_prefix"]] == [
        "calibrated_goal_to_stage", "stage_to_obj",
    ]
    if frame != "world":
        assert result["goal_reference_entity_id"] == "objects.plate"
    if frame == "object_link":
        assert result["goal_reference_link"] == "rim"
    assert target == before


@pytest.mark.parametrize("wrong_ee", ["other_ee", "unrelated_owner_link"])
def test_object_to_wrong_ee_cannot_establish_an_explicit_object_goal_boundary(wrong_ee):
    with pytest.raises(ValueError, match="(?i)(object|EE|relation)"):
        _resolve(_target(boundary_ee=wrong_ee))


def test_a_different_object_to_ee_capture_cannot_define_this_objects_goal():
    target = _target()
    target["name"] = "world_to_plate"
    target["trans"] = [dict(name="plate_to_ee", from_object="plate", to_link="ee")]
    with pytest.raises(ValueError, match="(?i)(object|relation)"):
        _resolve(target)


def test_a_captured_relation_inside_the_prefix_cannot_be_scored_as_static_authoring():
    target = _target()
    target["name"] = "world_to_plate"
    target["trans"][0] = dict(name="plate_to_stage", from_object="plate", to_link="stage")
    with pytest.raises(ValueError, match="(?i)(explicit|rigid|prefix)"):
        _resolve(target)


@pytest.mark.parametrize("frame", ["world", "object", "object_link"])
def test_legacy_world_to_object_goal_keeps_root_candidates_and_ignores_ee_suffix(frame):
    target = _target(frame=frame, boundary_ee="unrelated_ee", name="world_to_obj")
    result = _resolve(target)
    assert [pose["xyz_m"] for pose in result["goal_candidates"]] == [[1, 2, 3], [4, 5, 6]]
    assert result["goal_quat_xyzw"] == [0, 0, 0, 1]
    assert result["goal_provenance"]["method"] == "explicit_source_object_target"
    assert result["goal_provenance"]["explicit_goal_to_object_prefix"] == []
