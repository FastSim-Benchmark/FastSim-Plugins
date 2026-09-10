"""Compare the independent captured model against separately loaded native FK."""
import copy
import os
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from fastsim_plugin_mission.task.solver import decode_solver_configuration
from fastsim_plugin_mission.task.unisolver import (
    ArmPlanningContext,
    CollisionWorld,
    Err,
    Ok,
    RobotAttachmentState,
    RobotRootState,
    SolverRole,
    SolverSpec,
    UniSolverSession,
)
from fastsim_plugin_mission.task.unisolver.arm.types import FkRequest, PosePlanRequest
from fastsim_plugin_mission.task.unisolver.backends.lula.backend import LulaBackend
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.core.models import JointState


@pytest.mark.skipif(not os.environ.get("FASTSIM_G2_CONFIG_ROOT"), reason="requires G2 assets and native Lula")
def test_g2_captured_locks_reuse_model_and_match_native_fk():
    root = Path(os.environ["FASTSIM_G2_CONFIG_ROOT"])
    solver = decode_solver_configuration({"arm": {
        "robot": str(root / "robot.yaml"), "solver": str(root / "solvers/lula.yaml"),
        "profile": f"{root / 'profiles.yaml'}#right_arm",
    }}).solvers[0]
    backend = LulaBackend(solver.config)
    session = UniSolverSession(
        (SolverSpec(solver.key, "lula", SolverRole.ARM, solver.config),), {solver.key: backend},
    )
    assert session.prepare() == Ok(None)
    identity = id(backend._solver), id(backend._trajectory_generator)
    q = tuple(solver.config.robot_description["default_q"])
    state = JointState("g2", FrameId.world(), backend.joint_names, q)
    with pytest.raises(ValueError, match="bound before FK"):
        backend.solve_fk(FkRequest(state))
    context = ArmPlanningContext(
        revision=0, collision_world=CollisionWorld.empty(state.frame_id),
        robot_root=RobotRootState.identity("g2", state.frame_id),
        attachments=RobotAttachmentState.empty("g2"),
    )
    try:
        for body in (-.05, -.1, -.2):
            locks = dict(backend.locked_joint_positions)
            locks["idx01_body_joint1"] = body
            locks["joint_mobile_side"] = -3.2
            assert session.apply_arm_context(solver.key, context) == Ok(None)
            assert session.apply_arm_locked_joint_positions(solver.key, tuple(sorted(locks.items()))) == Ok(True)
            assert not backend.apply_locked_joint_positions(tuple(sorted(locks.items())))
            description = copy.deepcopy(solver.config.robot_description)
            for rule in description["cspace_to_urdf_rules"]:
                if rule["name"] in locks:
                    rule["value"] = locks[rule["name"]]
            reference = LulaBackend(replace(solver.config, capture_lock_joints=(), robot_description=description))
            try:
                actual = backend.solve_fk(FkRequest(state)).end_effector_pose
                expected = reference.solve_fk(FkRequest(state)).end_effector_pose
                np.testing.assert_allclose(actual.position, expected.position, atol=1.e-8)
                assert abs(np.dot(actual.quaternion, expected.quaternion)) == pytest.approx(1., abs=1.e-8)
                goal_q = (q[0] + .03, *q[1:])
                goal = reference.solve_fk(FkRequest(replace(state, position=goal_q))).end_effector_pose
                request = PosePlanRequest(state, (goal,))
                assert isinstance(session.plan_to_pose(solver.key, request), Err)
                assert session.apply_arm_context(solver.key, context) == Ok(None)
                outcome = session.plan_to_pose(solver.key, request)
                assert isinstance(outcome, Ok)
                result = outcome.value
                assert result.status.value == "success"
                assert result.position_error < 1.e-5
                assert (id(backend._solver), id(backend._trajectory_generator)) == identity
            finally:
                reference.close()
    finally:
        backend.close()
