"""Goal alternatives share one capture and preserve physical coordinate semantics."""

import math

import pytest

from fastsim_plugin_mission.task.actions.authoring import compile_action
from fastsim_plugin_mission.task.goals import (
    JointGoalSet,
    JointSample,
    PlanarGoalSet,
    PlanarPose,
    PlanarRegion,
    decode_joint_goalset,
    decode_planar_goalset,
    encode_joint_goalset,
    encode_planar_goalset,
)
from fastsim_plugin_mission.task.motions.codec import decode_motion, encode_motion
from fastsim_plugin_mission.task.motions.joint_policy import resolve_joint_motion
from fastsim_plugin_mission.task.planar import PlanarMapping


def test_world_candidates_transform_as_correlated_triples_from_one_capture():
    spawn = PlanarMapping((6.0, 5.0, -math.pi / 2))
    base = PlanarGoalSet(poses=(PlanarPose(7, 3, 0.2), PlanarPose(8, 4, -0.1)))
    goalset = JointGoalSet(base=base)
    motion = decode_motion({
        "name": "arrive", "kind": "joints", "robot": "robot", "solver_profile": "curobo",
        "joints": {"arm": 0.7}, "goalset": encode_joint_goalset(goalset), "free_joints": ["wrist"],
    }, "$")
    current = (0.3, 0.4, 2 * math.pi, 0.0, 0.5, 1.1)
    rows, policy = resolve_joint_motion(motion, ("x", "y", "yaw", "arm", "wrist", "waist"), current,
                                       base_mapping=spawn, base_joints=("x", "y", "yaw"))
    assert len(rows) == 2
    for row, pose in zip(rows, base.values(), strict=True):
        world = spawn.to_parent(row)
        assert world[:2] == pytest.approx((pose.x, pose.y))
        assert math.remainder(world[2] - pose.yaw, 2 * math.pi) == pytest.approx(0)
        assert abs(row[2] - current[2]) <= math.pi
        assert row[3:] == (0.7, 0.5, 1.1)
    assert dict(policy.held_positions) == {"waist": 1.1}
    assert policy.free_joints == ("wrist",)
    assert decode_motion(encode_motion(motion), "$") == motion


def test_explicit_joint_candidates_remain_correlated_and_sampling_is_bounded():
    goalset = JointGoalSet(candidates=({"a": 1, "b": 2}, {"a": 3, "b": 4}),
                           samples={"x": JointSample(-0.2, 0.2, 9)})
    rows = goalset.resolve({"a": 0, "b": 0, "x": 2})
    assert len(rows) == 18
    assert {(r["a"], r["b"]) for r in rows} == {(1, 2), (3, 4)}
    assert min(r["x"] for r in rows) == pytest.approx(1.8)
    assert max(r["x"] for r in rows) == pytest.approx(2.2)
    assert decode_joint_goalset(encode_joint_goalset(goalset)) == goalset
    with pytest.raises(ValueError, match="256"):
        JointGoalSet(samples={"x": JointSample(-1, 1, 17), "y": JointSample(-1, 1, 17)})


@pytest.mark.parametrize("raw", [
    {}, {"samples": {"x": {"minimum": -1, "maximum": 1, "count": True}}},
    {"candidates": [{"x": 1}, {"y": 2}]}, {"candidates": [{"x": float("nan")}]},
    {"candidates": [{" x": 1}]}, {"base": {"poses": []}},
    {"samples": {"x": {"minimum": 0, "maximum": 1, "count": 1}}},
])
def test_invalid_goalsets_fail_explicitly(raw):
    with pytest.raises((ValueError, TypeError)):
        decode_joint_goalset(raw)


def test_world_goals_require_mapping_and_cannot_override_joint_targets_or_freedom():
    goals = JointGoalSet(base=PlanarGoalSet(poses=(PlanarPose(1, 2, 0),)))
    with pytest.raises(ValueError, match="ordered planar"):
        goals.resolve({"x": 0, "y": 0, "yaw": 0})
    with pytest.raises(ValueError, match="mapping"):
        goals.resolve({"x": 0, "y": 0, "yaw": 0}, base_joints=("x", "y", "yaw"))
    for extra in ({"joints": {"x": 1}}, {"free_joints": ["x"]}):
        motion = decode_motion({"name": "move", "kind": "joints", "robot": "robot",
                                "solver_profile": "curobo", "goalset": encode_joint_goalset(goals), **extra}, "$")
        with pytest.raises(ValueError, match=r"disjoint|conflict"):
            resolve_joint_motion(motion, ("x", "y", "yaw"), (0, 0, 0),
                                 base_mapping=PlanarMapping((0, 0, 0)), base_joints=("x", "y", "yaw"))


def test_station_region_obeys_distance_and_heading_bounds_and_roundtrips():
    center = PlanarPose(0.65, 4.54, math.pi - 0.05)
    goals = PlanarGoalSet(region=PlanarRegion(center, 0.15, 5, 0.1, 3))
    assert len(goals.values()) == 39
    assert goals.values()[0] == center
    for pose in goals.values():
        assert math.hypot(pose.x - center.x, pose.y - center.y) <= 0.15 + 1e-12
        assert abs(math.remainder(pose.yaw - center.yaw, 2 * math.pi)) <= 0.1 + 1e-12
    assert decode_planar_goalset(encode_planar_goalset(goals)) == goals


def test_actions_lower_once_to_existing_motions_without_execution_or_evaluation():
    retreat = compile_action(
        {
            "type": "retreat",
            "robot": "g2",
            "ee": "right",
            "solver_profile": "curobo",
            "directions": [[0, 0, -2], [0, 1, -1]],
            "distance": {"minimum": 0.15, "maximum": 0.25, "count": 3},
        },
        name="clear",
        path="$",
    )
    assert len(retreat.motion_list) == 1
    motion = retreat.motion_list[0]
    assert motion.kind.value == "pose" and motion.target.pose.frame.value == "ee"
    assert len(motion.target.pose.data) == 6
    for pose in motion.target.pose.data:
        assert 0.15 - 1e-12 <= math.hypot(*pose.position) <= 0.25 + 1e-12
        assert pose.quaternion == (1, 0, 0, 0)
    nav = compile_action(
        {
            "type": "navigate",
            "robot": "g2",
            "solver_profile": "navigation",
            "position": [1, 2],
            "yaw": 0.5,
            "goalset": {"poses": [{"x": 1.1, "y": 2, "yaw": 0.6}]},
        },
        name="arrive",
        path="$",
    ).motion_list[0]
    assert nav.goals == (PlanarPose(1.1, 2, 0.6),)
    goal_only = compile_action(
        {
            "type": "navigate",
            "robot": "g2",
            "solver_profile": "navigation",
            "goalset": {"poses": [{"x": 1.1, "y": 2, "yaw": 0.6}]},
        },
        name="arrive",
        path="$",
    ).motion_list[0]
    assert goal_only.pose == nav.goals[0] and goal_only.goals == nav.goals
    assert decode_motion(encode_motion(goal_only), "$") == goal_only
    joints = compile_action(
        {
            "type": "move_to_joint_state",
            "robot": "g2",
            "solver_profile": "curobo",
            "goalset": {"candidates": [{"a": 1}, {"a": 2}]},
        },
        name="stow",
        path="$",
    ).motion_list[0]
    assert len(joints.goalset.candidates) == 2


@pytest.mark.parametrize("extra", [
    {"directions": [[0, 0, 0]]}, {"directions": []},
    {"distance": {"minimum": 0, "maximum": 1, "count": 3}},
    {"evaluate": {"clearance": 0.1}},
])
def test_retreat_rejects_invalid_bounds_and_evaluation_fields(extra):
    with pytest.raises(ValueError):
        compile_action(
            {
                "type": "retreat",
                "robot": "g2",
                "ee": "right",
                "solver_profile": "curobo",
                "directions": [[0, 0, -1]],
                "distance": {"minimum": 0.15, "maximum": 0.25, "count": 3},
                **extra,
            },
            name="clear",
            path="$",
        )


def test_posture_requires_explicit_migration():
    with pytest.raises(ValueError, match="migrate to kind joints"):
        decode_motion({"name": "legacy", "kind": "posture", "robot": "g2", "posture": {}}, "$")


def test_unsampled_joint_constraints_still_use_native_goalset_planning():
    raw = {"name": "move", "kind": "joints", "robot": "robot", "joints": {"a": 1}, "tolerance": 0.005}
    with pytest.raises(ValueError, match="solver profile"):
        decode_motion(raw, "$")
    motion = decode_motion({**raw, "solver_profile": "curobo"}, "$")
    assert motion.goalset is None and motion.requires_goalset_planning


def test_rotated_solver_masks_preserve_physical_axes_or_reject_unrepresentable_holds():
    from fastsim_plugin_mission.task.motions.joint_policy import resolve_joint_policy, solver_joint_masks
    policy = resolve_joint_policy({"x": 0, "y": 0, "yaw": 0}, free_joints=("x",))
    assert solver_joint_masks(policy, base_joints=("x", "y", "yaw"), base_yaw=math.pi / 2) == (
        ("y",), ("x", "yaw"),
    )
    with pytest.raises(ValueError, match="oblique physical-axis"):
        solver_joint_masks(policy, base_joints=("x", "y", "yaw"), base_yaw=0.4)
    both = resolve_joint_policy({"x": 0, "y": 0, "yaw": 0}, free_joints=("x", "y"))
    assert solver_joint_masks(both, base_joints=("x", "y", "yaw"), base_yaw=0.4) == (("x", "y"), ("yaw",))
