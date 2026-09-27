"""Authored robot/model contracts and numeric profile switching."""
from copy import deepcopy
from dataclasses import replace

import pytest
from tests.solver.test_explicit_joint_profiles import assets, explicit  # noqa: F401

from fastsim_plugin_mission.plugin import MissionPlugin, PluginContractError
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.solver.configuration import decode_solver_configuration
from fastsim_plugin_mission.task.unisolver import FrameId, JointTrajectory


@pytest.fixture
def config(explicit):  # noqa: F811
    robot = explicit["robot"]
    robot["reference_link"] = "base"
    return {"robots": {"robot": {"model": robot, "tool_frames": ["tool", "wrist"],
                                 "limits": {"acceleration": 2., "jerk": 8.}}},
            "solvers": {"carry": {"robot": "robot", "solver": explicit["solver"],
                                   "motion": {"lock_joints": {"except": ["elbow", "wrist_joint"]},
                                              "limits": {"velocity": {"elbow": .3}}}}}}


def decode(config):
    return decode_solver_configuration(config["solvers"], robots=config["robots"])


def test_profiles_preserve_all_coordinates_frames_and_collision_branches(config):
    config["solvers"]["approach"] = deepcopy(config["solvers"]["carry"])
    config["solvers"]["approach"]["motion"] = {"lock_joints": ["wrist_joint"], "limits": {"velocity": .1}}
    original = deepcopy(config)
    carry, approach = decode(config).solvers
    assert config == original
    assert carry.config == approach.config
    assert carry.robot_key == approach.robot_key
    assert carry.robot_model.joint_names == ("x", "y", "yaw", "elbow", "wrist_joint")
    kin = carry.config.robot_config["robot_cfg"]["kinematics"]
    assert tuple(kin["cspace"]["joint_names"]) == carry.robot_model.joint_names
    assert kin["tool_frames"] == ["tool", "wrist"]
    assert set(carry.robot_model.joint_children.values()) <= set(kin["collision_link_names"])
    assert carry.motion.lock_joints == ("x", "y", "yaw")
    positions = {"x": .4, "y": -.2, "yaw": .7, "elbow": .5, "wrist_joint": .9}
    numeric = carry.motion.capture(positions)
    assert numeric.held_positions == {"x": .4, "y": -.2, "yaw": .7}
    assert numeric.velocity_limits["elbow"] == .3
    assert approach.motion.capture(positions).held_positions == {"wrist_joint": .9}


@pytest.mark.parametrize("mutation", ["unknown_robot", "unknown_ee", "unknown_lock", "target_in_profile",
                                     "unknown_limit", "excess_speed", "empty_model", "structural_profile"])
def test_invalid_authoring_is_rejected_before_backend_creation(config, mutation):
    spec = config["solvers"]["carry"]
    if mutation == "unknown_robot":
        spec["robot"] = "missing"
    elif mutation == "unknown_ee":
        config["robots"]["robot"]["tool_frames"] = ["missing"]
    elif mutation == "unknown_lock":
        spec["motion"]["lock_joints"] = ["missing"]
    elif mutation == "target_in_profile":
        spec["motion"]["ee"] = "tool"
    elif mutation == "unknown_limit":
        spec["motion"]["limits"] = {"velocity": {"missing": 0.1}}
    elif mutation == "excess_speed":
        spec["motion"]["limits"] = {"velocity": 20.0}
    elif mutation == "empty_model":
        config["robots"]["robot"]["model"]["joints"] = {}
    else:
        spec["profile"] = {}
    with pytest.raises(ConfigurationError):
        decode(config)


def test_backend_aliases_cannot_change_model_construction(config):
    config["solvers"]["other"] = deepcopy(config["solvers"]["carry"])
    config["solvers"]["other"]["solver"]["config"]["interpolation_dt"] = .2
    with pytest.raises(ConfigurationError, match="one construction config"):
        decode(config)


def test_captured_hold_tolerance_is_explicit_and_only_for_locked_joints(config):
    motion = config['solvers']['carry']['motion']
    motion['held_position_tolerances'] = {'x': 0.00005}
    solver = decode(config).solvers[0]
    measured = {'x': 1.0000093, 'y': 0.0, 'yaw': 0.0}
    capture = solver.motion.capture(measured)
    assert capture.held_positions['x'] == measured['x']
    assert capture.held_position_tolerances == {'x': 0.00005}
    motion['held_position_tolerances'] = {'elbow': 0.001}
    with pytest.raises(ConfigurationError, match='requires locked joints'):
        decode(config)


def test_qp_uses_full_model_and_accepts_only_supported_numeric_limits(config):
    spec = config["solvers"]["carry"]
    spec["solver"] = {"schema": "fastsim-solver/1", "backend": "wholebody_qp"}
    solver = decode(config).solvers[0]
    assert solver.config.tool_frames == ("tool", "wrist")
    assert solver.config.held_joints == ()
    assert solver.motion.lock_joints == ("x", "y", "yaw")
    spec["motion"]["limits"]["acceleration"] = 1.
    with pytest.raises(ConfigurationError, match="QP does not support"):
        decode(config)


def test_control_projection_keeps_order_and_refuses_ungranted_motion():
    from types import SimpleNamespace
    trajectory = JointTrajectory(FrameId.world(), ("base", "arm", "passive"), ((.4, .1, .2), (.4, .5, .2)), dt=.1)
    target = SimpleNamespace(joint_ids=("arm",))
    result = MissionPlugin._control_trajectory(trajectory, target, {"base": .4, "passive": .2})
    assert result.joint_names == ("arm",) and result.position == ((.1,), (.5,))
    with pytest.raises(PluginContractError, match="ungranted, unlocked"):
        MissionPlugin._control_trajectory(trajectory, target, {"base": .4})
    bad = replace(trajectory, position=((.4, .1, .2), (.4, .5, .21)))
    with pytest.raises(PluginContractError, match="locked joint"):
        MissionPlugin._control_trajectory(bad, target, {"base": .4, "passive": .2})


def test_real_factory_uses_complete_robot_declarations(config):
    from tests.plugin.test_fastsim_contract import _binding

    from fastsim_plugin_mission.factory import plugin_factory
    plugin = plugin_factory().create(_binding(config=config))
    assert plugin.solver_configuration.solvers[0].robot_model.alias == "robot"
    assert plugin.solver_configuration.solvers[0].motion.lock_joints == ("x", "y", "yaw")


def test_real_factory_rejects_legacy_solver_shape():
    from tests.plugin.test_fastsim_contract import _binding

    from fastsim_plugin_mission.factory import plugin_factory
    with pytest.raises(PluginContractError, match="unknown field"):
        plugin_factory().create(_binding(config={"solvers": {"old": {
            "backend": "curobo", "role": "arm", "config": {},
        }}}))


def test_model_aliases_reserve_shared_solver_and_captured_hold_coordinates(config):
    from types import SimpleNamespace

    from fastsim_plugin_mission.task.actions.authoring import compile_action
    config["solvers"]["other"] = deepcopy(config["solvers"]["carry"])
    plugin = MissionPlugin.__new__(MissionPlugin)
    plugin._solver_configuration = decode(config)
    plugin._arm_profile_targets = {}
    plugin._task = None
    plugin._blueprint_motion_target = lambda _action, _motion: SimpleNamespace(
        entity_id="robots.robot", group="arm", joint_ids=("elbow", "wrist_joint"))
    def resources(profile):
        action = compile_action({"type": "move_to_joint_state", "robot": "robot", "solver_profile": profile,
                                 "joints": {"elbow": .3}}, name=profile, path="action")
        return set(plugin._blueprint_resources((SimpleNamespace(unit=action),)))
    shared = resources("carry") & resources("other")
    assert "solver:robot:curobo" in shared
    assert {f"joint:robots.robot:{name}" for name in ("x", "y", "yaw", "elbow", "wrist_joint")} <= shared
