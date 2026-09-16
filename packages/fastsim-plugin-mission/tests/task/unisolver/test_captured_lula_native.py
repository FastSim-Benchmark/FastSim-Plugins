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
from fastsim_plugin_mission.task.unisolver.backends.lula.config import LulaConfig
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
            reference = LulaBackend(replace(
                solver.config, capture_lock_joints=(), joint_weights=None, robot_description=description,
            ))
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


@pytest.mark.skipif(not os.environ.get("FASTSIM_G2_CONFIG_ROOT"), reason="requires G2 assets and native Lula")
def test_g2_layout_and_speed_switch_keep_one_lula_generator():
    root = Path(os.environ["FASTSIM_G2_CONFIG_ROOT"])
    declarations = decode_solver_configuration({name: {
        "robot": str(root / "robot.yaml"), "solver": str(root / "solvers/lula.yaml"),
        "profile": f"{root / 'profiles-fast.yaml'}#{name}",
    } for name in ("mobile_manipulation_right", "right_arm")}).solvers
    mobile, arm = (spec.config for spec in declarations)
    slow = replace(arm, cspace_velocity_limits=tuple(v * 0.5 for v in arm.cspace_velocity_limits))
    backend = LulaBackend.from_profiles((mobile, arm, slow))
    identities = backend._solver, backend._trajectory_generator
    try:
        moving = arm.robot_description["cspace"][0]
        for config in (arm, mobile, slow, arm):
            backend.activate_profile(config)
            backend.apply_locked_joint_positions(backend.locked_joint_positions)
            state = JointState("g2", FrameId.world(), backend.joint_names, tuple(config.robot_description["default_q"]))
            goal_q = list(state.position)
            goal_q[state.joint_names.index(moving)] += 0.01
            goal = backend.solve_fk(FkRequest(replace(state, position=tuple(goal_q)))).end_effector_pose
            result = backend.plan_to_pose(PosePlanRequest(state, (goal,)))
            assert result.status.value == "success", result
            assert result.trajectory.joint_names == backend.joint_names
            assert identities == (backend._solver, backend._trajectory_generator)
    finally:
        backend.close()


@pytest.mark.skipif(not os.environ.get("FASTSIM_G2_CONFIG_ROOT"), reason="requires native Lula")
def test_full_lula_layout_with_no_held_joints_can_switch_to_subset(tmp_path):
    urdf = tmp_path / "sliders.urdf"
    urdf.write_text('''<robot name="sliders"><link name="root"/><link name="x"/><link name="tool"/>
      <joint name="x" type="prismatic"><parent link="root"/><child link="x"/>
      <axis xyz="1 0 0"/><limit lower="-1" upper="1" velocity="1" effort="10"/></joint>
      <joint name="y" type="prismatic"><parent link="x"/><child link="tool"/>
      <axis xyz="0 1 0"/><limit lower="-1" upper="1" velocity="1" effort="10"/></joint></robot>''')
    description = {"api_version": 1.0, "cspace": ["x", "y"], "default_q": [0.0, 0.0],
                   "acceleration_limits": [1.0, 1.0], "jerk_limits": [4.0, 4.0],
                   "cspace_to_urdf_rules": [], "collision_spheres": []}
    full = LulaConfig(None, urdf, "tool", robot_description=description, joint_weights={"x": 2.0, "y": 1.0},
                      cspace_velocity_limits=(0.3, 0.3), cspace_acceleration_limits=(1.0, 1.0),
                      cspace_jerk_limits=(4.0, 4.0))
    subset = replace(full, robot_description={**description, "cspace": ["x"], "default_q": [0.0],
                     "acceleration_limits": [1.0], "jerk_limits": [4.0],
                     "cspace_to_urdf_rules": [{"name": "y", "rule": "fixed", "value": 0.0}]},
                     capture_lock_joints=("y",), joint_weights={"x": 2.0}, cspace_velocity_limits=(0.3,),
                     cspace_acceleration_limits=(1.0,), cspace_jerk_limits=(4.0,))
    backend = LulaBackend.from_profiles((full, subset))
    identities = backend._solver, backend._trajectory_generator
    try:
        for config in (subset, full, subset):
            backend.activate_profile(config)
            backend.apply_locked_joint_positions(backend.locked_joint_positions)
            state = JointState("sliders", FrameId.world(), backend.joint_names, (0.0,) * len(backend.joint_names))
            goal = replace(backend.solve_fk(FkRequest(state)).end_effector_pose, position=(0.03, 0.0, 0.0))
            result = backend.plan_to_pose(PosePlanRequest(state, (goal,)))
            assert result.status.value == "success"
            assert result.trajectory.joint_names == backend.joint_names
            assert identities == (backend._solver, backend._trajectory_generator)
    finally:
        backend.close()
