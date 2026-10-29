"""Source-static SDK columns retain the original strict named output projection."""
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.unisolver.arm import PlanStatus
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.core import FrameId, JointState


@pytest.mark.parametrize("corruption", [None, "unknown", "missing_public", "duplicate", "position",
                                     "velocity", "acceleration", "jerk", "nonfinite_hold"])
def test_static_sdk_columns_are_validated_before_complete_public_projection(corruption):
    config = CuroboConfig({"robot_cfg": {"kinematics": {
        "base_link": "world", "tool_frames": ["tool"], "lock_joints": {"base": .1},
        "cspace": {"joint_names": ["left", "right"], "default_joint_position": [0., 0.]},
    }}}, device="cpu")
    backend = CuroboBackend.from_model(config)
    state = JointState("dual", FrameId.world(), ("left", "right"), (0., 0.))
    active = SimpleNamespace(joint_names=["left", "right"], position=[[0., 0.], [.05, 0.]],
                             velocity=[[0., 0.], [0., 0.]], acceleration=None, jerk=None)
    full = SimpleNamespace(joint_names=["base", "left", "right"], position=[[.1, 0., 0.], [.1, .05, 0.]],
                           velocity=[[0., 0., 0.], [0., 0., 0.]], acceleration=None, jerk=None)
    if corruption == "unknown":
        full.joint_names[0] = "uncontrolled"
    elif corruption == "missing_public":
        full.joint_names.pop()
        full.position = [row[:-1] for row in full.position]
        full.velocity = [row[:-1] for row in full.velocity]
    elif corruption == "duplicate":
        full.joint_names[0] = "left"
    elif corruption == "position":
        full.position[-1][0] += .01
    elif corruption == "nonfinite_hold":
        full.position[-1][0] = float("nan")
    elif corruption in {"velocity", "acceleration", "jerk"}:
        setattr(full, corruption, [[0., 0., 0.], [.01, 0., 0.]])
    # Constructor-injected result mapping double; it never loads an SDK or GPU.
    backend._motion = SimpleNamespace(kinematics=SimpleNamespace(
        get_active_js=lambda _state: active, get_full_js=lambda _state: full,
    ))
    result = SimpleNamespace(success=True, status="SUCCESS", get_interpolated_plan=lambda: full,
                             interpolation_dt=.01)
    try:
        if corruption is not None:
            with pytest.raises((RuntimeError, ValueError)):
                backend._motion_result(state, result, .01)
        else:
            planned = backend._motion_result(state, result, .01)
            assert planned.status is PlanStatus.SUCCESS
            assert planned.trajectory.joint_names == state.joint_names
            assert planned.trajectory.position == ((0., 0.), (.05, 0.))
            assert full.joint_names == ["base", "left", "right"]
            assert all(row[0] == .1 for row in full.position)
    finally:
        backend.close()
