"""Finite authored target alternatives propagate without choosing an IK branch."""

import math

import pytest
from test_source_targets import fixture, grip, joint

from fastsim_plugin_mission.evaluation.source_targets import SourceTargetResolver
from fastsim_plugin_mission.task.unisolver.core.models import Transform


def candidate_move(samples=16):
    return dict(type="move", robot="left", solver_profile="ik", ee="ee", pose=dict(
        name="world_to_goal", pose=dict(source="inline", frame="world", data=[dict(
            name="source", position=[7, 8, 1], quaternion=[1, 0, 0, 0],
        )]), trans=[
            dict(name="goal_to_yaw", position=[0, 0, 0], rotation_axis="z", samples=samples),
            dict(name="yaw_to_ee", position=[.1, .2, .3], quaternion=[1, 0, 0, 0]),
        ],
    ))


def candidate_cycle(*, directions=((0, 0, -1),)):
    retreat = dict(type="retreat", robot="left", solver_profile="ik", ee="ee",
                   distance=dict(minimum=.034, maximum=.034, count=1), directions=list(directions))
    source, tape, reader = fixture([joint(1), grip(True), candidate_move(), retreat, grip(False)])
    result = SourceTargetResolver(source, tape, read_resource=reader).resolve_cycle(
        object_alias="obj", robot_alias="left", ee_frame="ee", close_ordinal=1,
        release_ordinal=4, place_motion_ordinal=3,
    )
    return result


def test_sixteen_yaw_candidates_survive_ee_relative_retreat_and_rigid_object_relation():
    result = candidate_cycle()
    values = result["goal_candidates"]
    provenance = result["goal_provenance"]
    assert len(values) == len(provenance["source_release_ee_candidates"]) == 16
    assert provenance["source_release_ee"] is None, "No candidate is claimed as the selected source EE"
    assert provenance["source_goal_candidate_policy"] == "preserve_all_authored_finite_candidates"
    assert provenance["derived"] is True
    close = Transform((10, 21.5, .080822), (math.sqrt(.5), 0, 0, math.sqrt(.5)))
    relation = close.inverse().compose(Transform((10.2, 21.6, .1)))
    for index, (value, ee) in enumerate(zip(values, provenance["source_release_ee_candidates"], strict=True)):
        yaw = Transform(quaternion=(math.cos(math.pi*index/16), 0, 0, math.sin(math.pi*index/16)))
        final_ee = Transform((7, 8, 1)).compose(yaw).compose(Transform((.1, .2, .3)))
        final_ee = final_ee.compose(Transform((0, 0, -.034)))
        goal = final_ee.compose(relation)
        assert ee["xyz_m"] == pytest.approx(final_ee.position)
        assert value["xyz_m"] == pytest.approx(goal.position)
        assert value["quat_xyzw"] == pytest.approx([*goal.quaternion[1:], goal.quaternion[0]])


def test_multiple_retreat_roots_preserve_cartesian_product_with_prior_yaws():
    result = candidate_cycle(directions=((0, 0, -1), (1, 0, 0)))
    assert len(result["goal_candidates"]) == 32
    assert len(result["goal_provenance"]["source_release_ee_candidates"]) == 32
    # The two authored tool-frame translations remain distinct for every yaw.
    for first, second in zip(result["goal_candidates"][::2], result["goal_candidates"][1::2], strict=True):
        assert math.dist(first["xyz_m"], second["xyz_m"]) == pytest.approx(.034*math.sqrt(2))


def test_ambiguous_cartesian_grasp_still_rejected_without_an_explicit_object_goal():
    source, tape, reader = fixture([candidate_move(), grip(True), joint(2), grip(False)])
    resolver = SourceTargetResolver(source, tape, read_resource=reader)
    with pytest.raises(ValueError, match="Source EE pose is ambiguous"):
        resolver.resolve_cycle(object_alias="obj", robot_alias="left", ee_frame="ee",
                               close_ordinal=1, release_ordinal=3, place_motion_ordinal=2)


def test_conditional_joint_adjustment_is_unknown_at_common_grasp_instead_of_selected():
    source, tape, reader = fixture([joint(1), grip(True), joint(2), grip(False)])
    tape[0].conditional_joints = ("arm_slide",)
    resolver = SourceTargetResolver(source, tape, read_resource=reader)
    with pytest.raises(ValueError, match="Source joint state is unknown: arm_slide"):
        resolver.resolve_cycle(object_alias="obj", robot_alias="left", ee_frame="ee",
                               close_ordinal=1, release_ordinal=3, place_motion_ordinal=2)


@pytest.mark.parametrize("common", [joint(1), candidate_move(samples=1)])
def test_common_joint_or_absolute_pose_overwrites_conditional_uncertainty(common):
    source, tape, reader = fixture([joint(1), common, grip(True), joint(2), grip(False)])
    tape[0].conditional_joints = ("arm_slide",)
    result = SourceTargetResolver(source, tape, read_resource=reader).resolve_cycle(
        object_alias="obj", robot_alias="left", ee_frame="ee", close_ordinal=2,
        release_ordinal=4, place_motion_ordinal=3,
    )
    assert len(result["goal_candidates"]) == 1 and result["goal_provenance"]["derived"]


def test_finite_joint_goalset_preserves_all_fk_object_goal_candidates():
    source,tape,reader=fixture([joint(1),grip(True),joint(0,candidates=[2.,3.]),grip(False)])
    result=SourceTargetResolver(source,tape,read_resource=reader).resolve_cycle(
        object_alias='obj',robot_alias='left',ee_frame='ee',close_ordinal=1,
        release_ordinal=3,place_motion_ordinal=2)
    assert len(result['goal_candidates'])==2
    assert result['goal_candidates'][0]['xyz_m']==pytest.approx([10.2,22.6,.1])
    assert result['goal_candidates'][1]['xyz_m']==pytest.approx([10.2,23.6,.1])
    assert result['goal_provenance']['source_release_ee'] is None
