import copy

import pytest
from tests.solver.test_robot_configuration import assets  # noqa: F401

from fastsim_plugin_mission.robot_configuration import compile_solver_assets
from fastsim_plugin_mission.task.errors import ConfigurationError


@pytest.fixture
def explicit(assets):  # noqa: F811
    value = copy.deepcopy(assets)
    robot = value["robot"]
    robot["schema"] = "fastsim-robot/2"
    robot.pop("chains")
    robot.update(
        fixed_joints=[], mimic_joints={"finger_joint": {"joint": "wrist_joint", "multiplier": 1.0, "offset": 0.0}}
    )
    value["profile"] = {
        "schema": "fastsim-solve-profile/2",
        "joints": ["wrist_joint", "elbow"],
        "base_link": "base",
        "ee": "tool",
        "lock_joints": ["x", "y", "yaw"],
        "limits": {
            q: {"wrist_joint": v, "elbow": v} for q, v in [("velocity", 0.4), ("acceleration", 0.8), ("jerk", 3.2)]
        },
    }
    return value


def test_explicit_compile_lula_captures_locks_and_qp_holds_initial_state(explicit):
    explicit["solver"] = {"schema": "fastsim-solver/1", "backend": "lula"}
    result = compile_solver_assets(explicit)
    assert result.config["capture_lock_joints"] == ("x", "y", "yaw")
    explicit["robot"]["reference_link"] = "base"
    explicit["solver"]["backend"] = "wholebody_qp"
    explicit["profile"]["limits"] = {"velocity": explicit["profile"]["limits"]["velocity"]}
    result = compile_solver_assets(explicit)
    assert result.config["held_joint_targets"] == {}
    assert result.config["held_joints"] == ("x", "y", "yaw")


@pytest.mark.parametrize(
    "case", ["group", "missing_velocity", "missing_lock", "numeric_lock", "duplicate", "missing_mimic", "boolean_mimic"]
)
def test_explicit_rejects_omissions_and_group_shortcuts(explicit, case):
    profile = explicit["profile"]
    if case == "group":
        profile["limits"]["acceleration"] = {"arm": 0.8}
    elif case == "missing_velocity":
        del profile["limits"]["velocity"]["elbow"]
    elif case == "missing_lock":
        profile["lock_joints"].pop()
    elif case == "numeric_lock":
        profile["lock_joints"] = {"x": 0.0, "y": 0.0, "yaw": 0.0}
    elif case == "duplicate":
        profile["joints"].append("elbow")
    elif case == "boolean_mimic":
        explicit["robot"]["mimic_joints"]["finger_joint"]["multiplier"] = True
    else:
        explicit["robot"]["mimic_joints"] = {}
    with pytest.raises(ConfigurationError):
        compile_solver_assets(explicit)


def test_robot_effector_presets_reach_wholebody_config(explicit):
    from fastsim_plugin_mission_test_support.solvers import numeric_configuration as decode_solver_configuration

    explicit["robot"]["effectors"] = {"tip": {
        "frame": "tool", "point": [0.01, 0.02, 0.03], "contact_frames": ["finger"],
    }}
    explicit["robot"]["reference_link"] = "base"
    explicit["solver"] = {"schema": "fastsim-solver/1", "backend": "wholebody_qp"}
    explicit["profile"]["limits"] = {"velocity": explicit["profile"]["limits"]["velocity"]}
    config = decode_solver_configuration({"qp": explicit}).solvers[0].config
    assert config.effectors["tip"].point == (0.01, 0.02, 0.03)
    assert config.effectors["tip"].contact_frames == ("finger",)
    explicit["solver"]["config"] = {"effectors": {}}
    with pytest.raises(ConfigurationError, match="own layers"):
        compile_solver_assets(explicit)
