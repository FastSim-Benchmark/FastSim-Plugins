"""Unsupported solver paths must not silently ignore stationary contact policy."""

import pytest

from fastsim_plugin_mission.task.unisolver.arm import JointPlanRequest, PosePlanRequest
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.core import CollisionPolicy, FrameId, JointState, Pose
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError

from .test_curobo_backend import motion_bindings, robot_config


@pytest.mark.parametrize("kind", ["pose", "joints"])
def test_unsupported_policy_rejects_before_execution(kind):
    backend = CuroboBackend(CuroboConfig(robot_config=robot_config(), device="cpu"),
                            motion_bindings_loader=motion_bindings)
    frame = FrameId.planning("robot", 1, "runtime")
    state = JointState(robot_id="robot", frame_id=frame,
                       joint_names=("joint_a", "joint_b"), position=(0., .1))
    policy = CollisionPolicy(stationary_contact_links=("left_finger",))
    try:
        with pytest.raises(ConfigurationError, match="stationary_contact_links"):
            if kind == "pose":
                backend.plan_to_pose(PosePlanRequest(
                    state, (Pose(frame, (.4, .1, .5), (1., 0., 0., 0.)),),
                    collision_policy=policy))
            else:
                backend.plan_to_joints(JointPlanRequest(state, state, collision_policy=policy))
    finally:
        backend.close()
