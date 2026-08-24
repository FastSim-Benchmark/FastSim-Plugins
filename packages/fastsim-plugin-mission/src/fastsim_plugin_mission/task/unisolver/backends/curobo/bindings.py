from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from fastsim_plugin_mission.task.unisolver.core.errors import BackendNotAvailableError


@dataclass(frozen=True, slots=True)
class CuroboBindings:
    torch: Any
    world_config_cls: Any
    collision_checker_mesh: Any
    pose_cls: Any
    joint_state_cls: Any
    tensor_device_cls: Any | None = None
    robot_config_cls: Any | None = None
    robot_model_cls: Any | None = None
    motion_gen_cls: Any | None = None
    motion_gen_config_cls: Any | None = None
    motion_plan_config_cls: Any | None = None
    ik_solver_cls: Any | None = None
    ik_solver_config_cls: Any | None = None
    goal_cls: Any | None = None
    mpc_solver_cls: Any | None = None
    mpc_solver_config_cls: Any | None = None


def _base() -> dict[str, Any]:
    try:
        import torch
        from curobo.cuda_robot_model.cuda_robot_model import CudaRobotModel
        from curobo.geom.sdf.world import CollisionCheckerType
        from curobo.geom.types import WorldConfig
        from curobo.types.base import TensorDeviceType
        from curobo.types.math import Pose
        from curobo.types.robot import RobotConfig
        from curobo.types.state import JointState
    except ImportError as exc:
        raise BackendNotAvailableError(
            "cuRobo backend requires a compatible torch and curobo installation"
        ) from exc
    return {
        "torch": torch,
        "world_config_cls": WorldConfig,
        "collision_checker_mesh": CollisionCheckerType.MESH,
        "pose_cls": Pose,
        "joint_state_cls": JointState,
        "tensor_device_cls": TensorDeviceType,
        "robot_config_cls": RobotConfig,
        "robot_model_cls": CudaRobotModel,
    }


def load_model_bindings() -> CuroboBindings:
    """Load only the native cuRobo bindings required to attest a robot model."""

    return CuroboBindings(**_base())


def load_motion_bindings() -> CuroboBindings:
    values = _base()
    try:
        from curobo.wrap.reacher.motion_gen import (
            MotionGen,
            MotionGenConfig,
            MotionGenPlanConfig,
        )
    except ImportError as exc:
        raise BackendNotAvailableError("cuRobo MotionGen is unavailable") from exc
    return CuroboBindings(
        **values,
        motion_gen_cls=MotionGen,
        motion_gen_config_cls=MotionGenConfig,
        motion_plan_config_cls=MotionGenPlanConfig,
    )


def load_ik_bindings() -> CuroboBindings:
    values = _base()
    try:
        from curobo.wrap.reacher.ik_solver import IKSolver, IKSolverConfig
    except ImportError as exc:
        raise BackendNotAvailableError("cuRobo IK solver is unavailable") from exc
    return CuroboBindings(
        **values,
        ik_solver_cls=IKSolver,
        ik_solver_config_cls=IKSolverConfig,
    )


def load_mpc_bindings() -> CuroboBindings:
    values = _base()
    try:
        from curobo.rollout.rollout_base import Goal
        from curobo.wrap.reacher.mpc import MpcSolver, MpcSolverConfig
    except ImportError as exc:
        raise BackendNotAvailableError("cuRobo MPC solver is unavailable") from exc
    return CuroboBindings(
        **values,
        goal_cls=Goal,
        mpc_solver_cls=MpcSolver,
        mpc_solver_config_cls=MpcSolverConfig,
    )
