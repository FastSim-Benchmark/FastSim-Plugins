"""Real SDK static-lock cspace reindex and public joint-result compatibility."""
import os
from dataclasses import replace

import numpy as np
import pytest
from tests.task.unisolver.test_fixed_model import dual  # noqa: F401

from fastsim_plugin_mission.task.unisolver.arm import FkRequest, JointPlanRequest, MotionPlanOptions, PlanStatus
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.core import FrameId, JointState, MotionConfiguration


@pytest.mark.skipif(not os.environ.get("FASTSIM_TEST_FIXED_MODEL_NATIVE"), reason="requires native cuRobo and CUDA")
@pytest.mark.parametrize("case", ["static_in_raw_cspace", "static_prepruned_cspace", "no_static_lock"])
def test_native_static_lock_reindex_preserves_public_joint_planning(dual, case):  # noqa: F811
    torch = pytest.importorskip("torch")
    if not torch.cuda.is_available():
        pytest.skip("requires CUDA")
    names = ("left", "right") if case == "static_prepruned_cspace" else ("base", "left", "right")
    tools = ("left_ee", "right_ee")
    locks = {} if case == "no_static_lock" else {"base": .1}
    robot = {"urdf_path": str(dual), "base_link": "world", "tool_frames": list(tools),
             "collision_link_names": list(tools), "lock_joints": locks,
             "collision_spheres": {link: [{"center": [0, 0, 0], "radius": .04}] for link in tools},
             "self_collision_ignore": {}, "self_collision_buffer": {},
             "cspace": {"joint_names": list(names), "retract_config": [0.] * len(names),
                        "null_space_weight": [1.] * len(names), "cspace_distance_weight": [1.] * len(names),
                        "max_acceleration": [1.] * len(names), "max_jerk": [4.] * len(names)}}
    backend = CuroboBackend.from_model(CuroboConfig(
        {"robot_cfg": {"kinematics": robot}}, warmup=False, use_cuda_graph=False,
        motion_plan_max_attempts=1, collision_cache={"obb": 4, "mesh": 4},
    ))
    values = {"base": .1, "left": 0., "right": 0.}
    state = JointState("dual", FrameId.world(), names, tuple(values[name] for name in names))
    goal = replace(state, position=tuple(.05 if name == "left" else values[name] for name in names))
    try:
        backend.configure_motion(MotionConfiguration())
        backend.prepare()
        planner = backend._motion
        limit_names = tuple(name for name in names if name not in locks)
        assert backend._fixed_limit_names == limit_names
        assert len(planner.joint_names) == len(set(planner.joint_names))
        assert set(planner.joint_names) == set(limit_names)
        assert backend.joint_names == names
        limits = planner.kinematics.get_joint_limits()
        defaults = {quantity: getattr(limits, quantity).clone()
                    for quantity in ("position", "velocity", "acceleration", "jerk")}
        backend.configure_motion(MotionConfiguration())
        assert backend._motion is planner
        for quantity, expected in defaults.items():
            torch.testing.assert_close(getattr(planner.kinematics.get_joint_limits(), quantity), expected)
        captured = tuple((name, values[name]) for name, _ in backend.locked_joint_positions)
        backend.apply_locked_joint_positions(captured)
        result = backend.plan_to_joints(JointPlanRequest(
            state, goal, MotionPlanOptions(max_attempts=1, timeout_s=20.),
        ))
        assert result.status is PlanStatus.SUCCESS, (case, result)
        assert result.trajectory.joint_names == names
        np.testing.assert_allclose(result.trajectory.position[-1], goal.position, atol=.001, rtol=0)
        reached = backend.solve_fk(FkRequest(replace(state, position=result.trajectory.position[-1]), tools))
        np.testing.assert_allclose(reached.link_poses["left_ee"].position, (.15, 1., 0.), atol=.002, rtol=0)
        np.testing.assert_allclose(reached.link_poses["right_ee"].position, (.1, -1., 0.), atol=.002, rtol=0)
        if locks:
            from curobo.types import JointState as NativeJointState

            active_values = dict(zip(names, result.trajectory.position[-1], strict=True))
            native = NativeJointState.from_position(
                planner.kinematics.device_cfg.to_device([[active_values[name] for name in planner.joint_names]]),
                joint_names=list(planner.joint_names),
            )
            complete = planner.kinematics.get_full_js(native)
            assert "base" in complete.joint_names
            assert float(complete.position.reshape(-1)[complete.joint_names.index("base")]) == pytest.approx(.1)
            if "base" in names:
                np.testing.assert_allclose(np.asarray(result.trajectory.position)[:, names.index("base")],
                                           .1, atol=1e-6, rtol=0)
                for quantity in ("velocity", "acceleration", "jerk"):
                    derivative = getattr(result.trajectory, quantity)
                    if derivative is not None:
                        np.testing.assert_allclose(np.asarray(derivative)[:, names.index("base")],
                                                   0., atol=1e-6, rtol=0)
            else:
                assert "base" not in result.trajectory.joint_names
            with pytest.raises(ValueError, match="outside the fixed model"):
                backend.configure_motion(MotionConfiguration(position_bounds={"base": (-.5, .5)}))
            assert backend._motion is planner
        assert planner.kinematics.total_spheres == 2
        assert {sphere.link_id for sphere in backend.compute_collision_spheres(FkRequest(state))} == set(tools)
    finally:
        backend.close()
