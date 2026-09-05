from dataclasses import replace
from pathlib import Path

import pytest
import torch
import yaml

from fastsim_plugin_mission.task.unisolver.arm import ArmMpcStartRequest, ArmMpcStepRequest, FkRequest, PosePlanRequest
from fastsim_plugin_mission.task.unisolver.arm.context import ArmPlanningContext
from fastsim_plugin_mission.task.unisolver.arm.pose_path import PosePathExecution
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.core import (
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionWorld,
    Cuboid,
    FrameId,
    JointState,
    Pose,
    RobotAttachmentState,
    RobotRootState,
)


@pytest.mark.skipif(not torch.cuda.is_available(), reason="cuRobo V2 MPC requires CUDA")
def test_real_v2_mpc_returns_bounded_window_and_retargets_in_one_session():
    import curobo

    config_path = Path(curobo.__file__).parent / "content/configs/robot/franka.yml"
    robot = yaml.safe_load(config_path.read_text())
    backend = CuroboBackend(CuroboConfig(robot_config=robot, use_cuda_graph=True, interpolation_dt=0.02))
    try:
        frame = FrameId.world()
        names = backend.plannable_joint_names
        space = robot["robot_cfg"]["kinematics"]["cspace"]
        defaults = dict(zip(space["joint_names"], space["default_joint_position"], strict=True))
        state = JointState("franka", frame, names, tuple(defaults[name] for name in names), (0.0,) * len(names))
        root = RobotRootState.identity("franka", frame)
        start = backend.solve_fk(FkRequest(state, robot_root=root)).end_effector_pose
        goals = tuple(Pose(frame, (start.position[0], start.position[1] + offset, start.position[2]), start.quaternion)
                      for offset in (0.02, 0.04))
        session = backend.start_arm_mpc(ArmMpcStartRequest(goals, state, robot_root=root))
        try:
            first = session.step(ArmMpcStepRequest(state, robot_root=root))
            assert first.feasible and first.command_dt == pytest.approx(0.02)
            assert len(first.command_sequence) == 4
            assert all(command.joint_names == names for command in first.command_sequence)
            session.advance(replace(state, revision=1), target_index=1, robot_root=root)
            second = session.step(ArmMpcStepRequest(replace(state, revision=1), robot_root=root))
            assert second.feasible and session.current_waypoint_index == 1
            assert len(second.command_sequence) == 4
            wall = CollisionObject(
                "wall", Pose(frame, (2, 0, 0.5), (1, 0, 0, 0)),
                (CollisionLink("root", (CollisionElement("wall", Cuboid((0.1, 0.1, 0.1))),)),),
            )
            world = CollisionWorld(frame, 1, (wall,))
            applied = backend.apply_arm_planning_context(ArmPlanningContext(
                1, world, root, RobotAttachmentState.empty("franka"),
            ))
            assert applied.value is None
            third = session.step(ArmMpcStepRequest(replace(state, revision=2), robot_root=root))
            assert third.feasible
            assert backend._mpc.scene_collision_checker.get_obstacle_names() == ["wall"]
        finally:
            session.close()
        path = PosePathExecution(
            position_tolerance_m=0.005, orientation_tolerance_rad=0.05,
            terminal_joint_velocity_tolerance=0.01, max_steps=200, command_dt=0.02,
        )
        try:
            for revision in range(3, 203):
                state = replace(state, revision=revision)
                result = path.step(backend, PosePlanRequest(state, goals, robot_root=root))
                if path.done:
                    break
                trajectory = result.trajectory
                assert trajectory is not None
                # Ideal command replay verifies orchestration, not simulator dynamics.
                velocity = tuple((last - previous) / trajectory.dt for previous, last in zip(
                    trajectory.position[-2], trajectory.position[-1], strict=True,
                ))
                state = replace(state, position=trajectory.position[-1], velocity=velocity)
            assert path.done and path.index == 1
            assert result.position_error <= 0.005
            assert result.rotation_error <= 0.05
        finally:
            path.close()
    finally:
        backend.close()
