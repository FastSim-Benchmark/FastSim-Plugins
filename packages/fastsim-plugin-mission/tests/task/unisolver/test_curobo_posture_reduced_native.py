"""Bounded real-SDK coverage for complete-model posture masks and captured holds."""

import os
from dataclasses import replace

import numpy as np
import pytest
from tests.task.unisolver.test_fixed_model import dual  # noqa: F401

from fastsim_plugin_mission.task.unisolver.arm import (
    JointPlanRequest,
    MotionPlanOptions,
    PlanStatus,
)
from fastsim_plugin_mission.task.unisolver.arm.types import PosturePlan
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.core import FrameId, JointState, MotionConfiguration


@pytest.mark.skipif(not os.environ.get("FASTSIM_TEST_FIXED_MODEL_NATIVE"), reason="requires native cuRobo and CUDA")
@pytest.mark.parametrize("case", ["compiled_free_held", "all_native_free", "all_public_free", "all_held"])
def test_native_posture_mask_edges_preserve_complete_model_semantics(dual, case):  # noqa: F811
    torch = pytest.importorskip("torch")
    if not torch.cuda.is_available():
        pytest.skip("requires CUDA")
    names = ("base", "left", "right")
    tools = ("left_ee", "right_ee")
    robot = {"urdf_path": str(dual), "base_link": "world", "tool_frames": list(tools),
             "collision_link_names": list(tools),
             "collision_spheres": {link: [{"center": [0, 0, 0], "radius": .04}] for link in tools},
             "self_collision_ignore": {}, "self_collision_buffer": {},
             "cspace": {"joint_names": list(names), "retract_config": [0., 0., 0.],
                        "null_space_weight": [1., 1., 1.], "cspace_distance_weight": [1., 1., 1.],
                        "max_acceleration": [1., 1., 1.], "max_jerk": [4., 4., 4.]}}
    backend = CuroboBackend.from_model(CuroboConfig(
        {"robot_cfg": {"kinematics": robot}}, joint_velocity_limits=dict.fromkeys(names, .3),
        warmup=False, use_cuda_graph=False, motion_plan_max_attempts=1,
        collision_cache={"obb": 4, "mesh": 4},
    ))
    state = JointState("dual", FrameId.world(), names, (.1, 0., 0.))
    holds = dict(zip(names, state.position, strict=True)) if case == "all_held" else {"base": .1, "right": 0.}
    motion = MotionConfiguration(held_positions=holds, velocity_limits=dict.fromkeys(names, .03),
                                 acceleration_limits=dict.fromkeys(names, .3), jerk_limits=dict.fromkeys(names, 1.))
    try:
        backend.configure_motion(motion)
        backend.prepare()
        previous = backend._motion
        if case == "all_public_free":
            posture = PosturePlan((state,), free_joints=names, held_joints=(), tolerance=.001)
            with pytest.raises(ValueError, match="constrain at least one joint"):
                backend.plan_to_joints(JointPlanRequest(state, state, posture=posture))
            assert backend._motion is previous
            return
        if case == "compiled_free_held":
            goal = replace(state, position=(.1, .05, 0.))
            posture = PosturePlan((goal,), free_joints=("right",), held_joints=("base",), tolerance=.001)
            expected_native = ("left",)
        elif case == "all_native_free":
            goal = state
            posture = PosturePlan((goal,), free_joints=("left", "right"), held_joints=("base",), tolerance=.001)
            expected_native = names
        else:
            goal = state
            posture = PosturePlan((goal,), free_joints=(), held_joints=names, tolerance=.001)
            expected_native = names
        result = backend.plan_to_joints(JointPlanRequest(
            state, goal, MotionPlanOptions(max_attempts=1, timeout_s=20.), posture=posture,
        ))
        assert result.status is PlanStatus.SUCCESS, (case, result)
        assert len(backend._motion.joint_names) == len(set(backend._motion.joint_names))
        assert set(backend._motion.joint_names) == set(expected_native)
        assert backend.joint_names == names
        assert result.trajectory.joint_names == names
        assert backend._motion.kinematics.total_spheres == 2
        assert np.max(np.abs(result.trajectory.velocity)) <= .030001
        assert np.max(np.abs(result.trajectory.acceleration)) <= .300001
        jerk = getattr(result.trajectory, "jerk", None)
        if jerk is not None:
            assert np.max(np.abs(jerk)) <= 1.000001
        for name, value in holds.items():
            index = names.index(name)
            np.testing.assert_allclose(np.asarray(result.trajectory.position)[:, index], value, atol=1e-6, rtol=0)
            for quantity in ("velocity", "acceleration", "jerk"):
                derivative = getattr(result.trajectory, quantity, None)
                if derivative is not None:
                    np.testing.assert_allclose(np.asarray(derivative)[:, index], 0., atol=1e-6, rtol=0)
        if case == "all_native_free":
            assert backend._motion is not previous
            # Ordinary subsequent joint requests restore reduced coordinates.
            repeated = backend.plan_to_joints(JointPlanRequest(state, replace(state, position=(.1, .02, 0.)),
                                                               MotionPlanOptions(max_attempts=1, timeout_s=20.)))
            assert repeated.status is PlanStatus.SUCCESS, repeated
            assert tuple(backend._motion.joint_names) == ("left",)
            assert repeated.trajectory.joint_names == names
    finally:
        backend.close()
