"""Run a real cuRobo FK -> IK -> MotionGen smoke test as an external client."""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path
from typing import Any

from fastsim_plugin_mission.task.unisolver.arm import FkRequest, IkRequest, MotionPlanOptions, PosePlanRequest
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboConfig
from fastsim_plugin_mission.task.unisolver.core import (
    Capability,
    CollisionWorld,
    Err,
    FrameId,
    JointState,
    Ok,
    Pose,
    RobotRootState,
    registry,
)


DEFAULT_ROBOT_CONFIG = Path(
    "/home/ubuntu/code/my_data/data/curobo/franka_120s/franka_120s.yml"
)
PANDA_JOINT_NAMES = tuple(f"panda_joint{index}" for index in range(1, 8))
PANDA_RETRACT = (0.0, -0.569, 0.0, -2.809, 0.0, 3.04, 0.741)


def emit(phase: str, **values: Any) -> None:
    print(json.dumps({"phase": phase, **values}), flush=True)


def require_close(
    actual: tuple[float, ...], expected: tuple[float, ...], limit: float
) -> float:
    error = math.dist(actual, expected)
    if error > limit:
        raise RuntimeError(f"error {error:.6g} exceeds limit {limit:.6g}")
    return error


def run(
    robot_config: Path,
    *,
    target_dx: float,
    target_dz: float,
    root_x: float,
) -> None:
    if not robot_config.is_file():
        raise FileNotFoundError(f"robot config does not exist: {robot_config}")

    frame = FrameId.planning("franka_120s", 1, "real-user-smoke")
    state = JointState(
        robot_id="franka_120s",
        frame_id=frame,
        joint_names=PANDA_JOINT_NAMES,
        position=PANDA_RETRACT,
    )
    empty_world = CollisionWorld.empty(frame, revision=1)
    robot_root = RobotRootState(
        state.robot_id,
        Pose(frame, (root_x, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        revision=1,
    )
    started = time.perf_counter()

    solver_result = registry.create(
        "curobo",
        CuroboConfig(
            robot_config=robot_config,
            device="cuda",
            warmup=False,
            use_cuda_graph=False,
        ),
    )
    match solver_result:
        case Ok(solver):
            pass
        case Err(error):
            raise RuntimeError(f"could not create cuRobo backend: {error}") from error
    with solver:
        match solver.update_collision_world(empty_world):
            case Err(error):
                raise RuntimeError(error.message)
            case Ok():
                pass
        match solver.update_robot_root(robot_root):
            case Err(error):
                raise RuntimeError(error.message)
            case Ok():
                pass
        for capability in (
            Capability.ARM_FK,
            Capability.ARM_IK,
            Capability.ARM_MOTION_PLANNING,
            Capability.WORLD_COLLISION_CONTROL,
        ):
            solver.require(capability)
        emit(
            "initialized",
            backend=solver.descriptor.backend_id,
            joints=solver.plannable_joint_names,
            empty_world_revision=empty_world.revision,
            robot_root_position=robot_root.pose.position,
        )

        start_fk = solver.solve_fk(FkRequest(state))
        start_pose = start_fk.end_effector_pose
        emit(
            "fk",
            position=start_pose.position,
            quaternion=start_pose.quaternion,
        )

        ik = solver.solve_ik(
            IkRequest(
                goals=(start_pose,),
                current_state=state,
                retract_position=PANDA_RETRACT,
            )
        )
        if not ik.success or ik.solution is None:
            raise RuntimeError(f"IK failed: {ik.status}; {dict(ik.diagnostics)}")
        if len(ik.solution.joint_names) != len(ik.solution.position):
            raise RuntimeError("IK returned a mismatched joint layout")
        emit(
            "ik",
            status=ik.status,
            joints=ik.solution.joint_names,
            position=ik.solution.position,
            position_error=ik.solution.position_error,
            rotation_error=ik.solution.rotation_error,
        )

        goal = Pose(
            frame,
            (
                start_pose.position[0] + target_dx,
                start_pose.position[1],
                start_pose.position[2] + target_dz,
            ),
            start_pose.quaternion,
        )
        plan = solver.plan_to_pose(
            PosePlanRequest(
                start_state=state,
                goals=(goal,),
                options=MotionPlanOptions(
                    max_attempts=10,
                    timeout_s=15.0,
                    enable_graph=False,
                ),
            )
        )
        if not plan.success or plan.trajectory is None:
            raise RuntimeError(
                f"motion planning failed: {plan.status}; {dict(plan.diagnostics)}"
            )
        trajectory = plan.trajectory
        if trajectory.joint_names != PANDA_JOINT_NAMES:
            raise RuntimeError(f"unexpected trajectory layout: {trajectory.joint_names}")
        start_error = require_close(trajectory.position[0], PANDA_RETRACT, 1.0e-4)

        terminal_state = JointState(
            robot_id=state.robot_id,
            frame_id=frame,
            joint_names=trajectory.joint_names,
            position=trajectory.position[-1],
        )
        terminal_pose = solver.solve_fk(FkRequest(terminal_state)).end_effector_pose
        terminal_error = require_close(terminal_pose.position, goal.position, 1.0e-3)
        emit(
            "motion_plan",
            status=plan.status,
            waypoint_count=len(trajectory.position),
            start_joint_error=start_error,
            goal_position=goal.position,
            terminal_position=terminal_pose.position,
            terminal_cartesian_error_m=terminal_error,
            planning_time_s=plan.planning_time_s,
        )

    emit("closed", wall_time_s=time.perf_counter() - started, result="success")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-config", type=Path, default=DEFAULT_ROBOT_CONFIG)
    parser.add_argument("--target-dx", type=float, default=0.03)
    parser.add_argument("--target-dz", type=float, default=0.02)
    parser.add_argument("--root-x", type=float, default=0.0)
    args = parser.parse_args()
    run(
        args.robot_config.expanduser().resolve(),
        target_dx=args.target_dx,
        target_dz=args.target_dz,
        root_x=args.root_x,
    )


if __name__ == "__main__":
    main()
