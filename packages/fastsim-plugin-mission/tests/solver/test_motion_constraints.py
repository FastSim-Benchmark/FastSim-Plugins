"""One resident backend supports immutable, independent Motion constraints."""

from dataclasses import replace

import pytest
from tests.solver.test_direct_robot_models import config, decode  # noqa: F401
from tests.solver.test_explicit_joint_profiles import assets, explicit  # noqa: F401

from fastsim_plugin_mission.task.actions.authoring import compile_action
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions.codec import decode_motion, encode_motion
from fastsim_plugin_mission.task.motions.constraints import MotionConstraints
from fastsim_plugin_mission.task.solver.constraints import resolve_solver_constraints


def joint(**extra):
    return {"name": "move", "kind": "joints", "robot": "robot", "solver_profile": "carry",
            "joints": {"elbow": .5}, **extra}


def test_constraints_preserve_observed_hold_tolerances(config):  # noqa: F811
    config['solvers']['carry']['motion']['held_position_tolerances'] = {'x': 0.00005}
    original = decode(config).solvers[0]
    changed = resolve_solver_constraints(original, MotionConstraints({'limits': {'velocity': {'elbow': .1}}}))
    assert changed.motion.held_position_tolerances == {'x': 0.00005}
    with pytest.raises(ConfigurationError, match='requires locked joints'):
        resolve_solver_constraints(original, MotionConstraints({'lock_joints': []}))


def test_action_and_motion_defaults_merge_and_round_trip_without_aliasing():
    raw = {"lock_joints": ["x"], "limits": {"velocity": {"elbow": .1}}}
    action = compile_action({"type": "custom", "robot": "robot", "solver_profile": "carry",
                            "constraints": raw, "motions": [joint(constraints={"lock_joints": [],
                                "limits": {"velocity": {"wrist_joint": .2}}}), joint(name="next")]},
                            name="carry", path="$")
    first, second = action.motion_list
    assert first.constraints.to_dict() == {"lock_joints": [],
        "limits": {"velocity": {"elbow": .1, "wrist_joint": .2}}}
    raw["lock_joints"].append("yaw")
    assert second.constraints.to_dict()["lock_joints"] == ["x"]
    with pytest.raises(TypeError):
        first.constraints.values["limits"]["velocity"]["elbow"] = .9
    assert decode_motion(encode_motion(first), "$") == first


@pytest.mark.parametrize("constraints", [None, {"ee": "tool"}, {"lock_joints": ["x", "x"]},
    {"lock_joints": {"except": None}}, {"limits": {"velocity": -1}},
    {"limits": {"acceleration": float("nan")}}, {"stationary_tolerance": -1}])
def test_invalid_constraints_are_rejected(constraints):
    with pytest.raises((ConfigurationError, ValueError, TypeError)):
        decode_motion(joint(constraints=constraints), "$")


def test_constraints_require_a_solver_and_reject_attachment():
    with pytest.raises(ConfigurationError, match="solver_profile"):
        decode_motion(joint(solver_profile=None, constraints={}), "$")
    with pytest.raises(ConfigurationError, match="solver-driven"):
        decode_motion({"name": "attach", "kind": "physical_attachment", "robot": "robot",
                       "operation": "attach", "object": "cup", "link": "tool", "constraints": {}}, "$")


def test_constraints_switch_locks_and_merge_limits_without_rebuilding(config):  # noqa: F811
    original = decode(config).solvers[0]
    override = MotionConstraints({"lock_joints": {"except": ["elbow"]},
                                  "limits": {"velocity": {"wrist_joint": .2}}})
    changed = resolve_solver_constraints(original, override)
    assert changed.config is original.config and changed.robot_model is original.robot_model
    assert changed.key == original.key and changed.robot_key == original.robot_key
    assert changed.motion.lock_joints == ("x", "y", "yaw", "wrist_joint")
    assert changed.motion.limits["velocity"]["elbow"] == .3
    assert changed.motion.limits["velocity"]["wrist_joint"] == .2
    assert original.motion.lock_joints == ("x", "y", "yaw")
    assert resolve_solver_constraints(original, None) is original
    cleared = resolve_solver_constraints(changed, MotionConstraints({"lock_joints": [],
                                        "limits": {"velocity": .1}}))
    assert cleared.motion.lock_joints == ()
    assert set(cleared.motion.limits["velocity"].values()) == {.1}


@pytest.mark.parametrize("override", [{"lock_joints": ["missing"]},
    {"limits": {"velocity": {"missing": .1}}}, {"limits": {"velocity": 100}},
    {"stationary_tolerance": .1}])
def test_constraints_enforce_robot_and_backend_contracts(config, override):  # noqa: F811
    with pytest.raises(ConfigurationError):
        resolve_solver_constraints(decode(config).solvers[0], MotionConstraints(override))


def test_qp_numeric_override_preserves_ee_inventory_and_rejects_acceleration(config):  # noqa: F811
    config["solvers"]["carry"]["solver"] = {"schema": "fastsim-solver/1", "backend": "wholebody_qp"}
    original = decode(config).solvers[0]
    changed = resolve_solver_constraints(original, MotionConstraints({"limits": {"velocity": .1}}))
    assert changed.config is original.config and changed.config.tool_frames == ("tool", "wrist")
    with pytest.raises(ConfigurationError, match="QP"):
        resolve_solver_constraints(original, MotionConstraints({"limits": {"acceleration": .1}}))
    with pytest.raises(ConfigurationError, match="collision_exclusion_objects"):
        resolve_solver_constraints(original, MotionConstraints({"collision_exclusion_objects": ["cup"]}))


def test_navigation_override_is_carried_in_independent_trajectory_limits(config):  # noqa: F811
    original = decode(config).solvers[0]
    original = replace(original, backend="fastsim_navigation", motion=replace(
        original.motion, lock_joints=("elbow", "wrist_joint"), stationary_tolerance=.01))
    changed = resolve_solver_constraints(original, MotionConstraints({"limits": {"velocity": {"x": .2}},
                                                                      "stationary_tolerance": .005}))
    assert changed.trajectory_limits["joints"]["x"]["max_velocity"] == .2
    assert changed.trajectory_limits["joints"]["x"]["stationary_velocity_tolerance"] == .005
    assert original.motion.stationary_tolerance == .01
    with pytest.raises(ConfigurationError):
        resolve_solver_constraints(original, MotionConstraints({"lock_joints": []}))


@pytest.mark.parametrize("value", [[], ["cup"]])
def test_removed_exclusions_are_rejected_at_both_authoring_levels(config, value):  # noqa: F811
    with pytest.raises(ConfigurationError, match="collision_exclusion_objects"):
        decode_motion(joint(constraints={"collision_exclusion_objects": value}), "$")
    config["solvers"]["carry"]["motion"]["collision_exclusion_objects"] = value
    with pytest.raises(ConfigurationError, match="collision_exclusion_objects"):
        decode(config)
