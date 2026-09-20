from __future__ import annotations

from dataclasses import dataclass
from inspect import signature
from typing import Any

from fastsim_plugin_mission.task.unisolver.core.errors import BackendNotAvailableError
from fastsim_plugin_mission.task.unisolver.solver_versions import require_solver_version


@dataclass(frozen=True, slots=True)
class CuroboBindings:
    torch: Any
    world_config_cls: Any
    collision_checker_mesh: Any
    pose_cls: Any
    joint_state_cls: Any
    warp: Any | None = None
    goal_tool_pose_cls: Any | None = None
    device_config_cls: Any | None = None
    kinematics_config_cls: Any | None = None
    kinematics_cls: Any | None = None
    trimesh: Any | None = None
    fit_spheres_to_mesh: Any | None = None
    sphere_fit_type_cls: Any | None = None
    numpy: Any | None = None
    scene_cls: Any | None = None
    motion_planner_cls: Any | None = None
    motion_planner_config_cls: Any | None = None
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
    axis_hold_cls: Any | None = None
    boundary_collision_supported: bool = False


def _base() -> dict[str, Any]:
    require_solver_version("nvidia-curobo")
    try:
        import torch
        from curobo.kinematics import Kinematics, KinematicsCfg
        from curobo.types import (
            DeviceCfg,
            GoalToolPose,
            JointState,
            Pose,
        )
    except ImportError as exc:
        raise BackendNotAvailableError("cuRobo backend requires torch and the cuRobo v2 public Python API") from exc
    return {
        "torch": torch,
        "world_config_cls": None,
        "collision_checker_mesh": None,
        "pose_cls": Pose,
        "joint_state_cls": JointState,
        "goal_tool_pose_cls": GoalToolPose,
        "device_config_cls": DeviceCfg,
        "kinematics_config_cls": KinematicsCfg,
        "kinematics_cls": Kinematics,
    }


def load_model_bindings() -> CuroboBindings:
    """Load only the native cuRobo bindings required to attest a robot model."""

    return CuroboBindings(**_base())


def load_motion_bindings() -> CuroboBindings:
    values = _base()
    try:
        import numpy as np
        import trimesh
        import warp as wp
        from curobo.motion_planner import (
            MotionPlanner,
            MotionPlannerCfg,
        )
        from curobo.scene import Scene
        from curobo.sphere_fit import SphereFitType, fit_spheres_to_mesh
        from curobo.types import AxisHold
    except ImportError as exc:
        raise BackendNotAvailableError("cuRobo v2 MotionPlanner public API is unavailable") from exc
    return CuroboBindings(
        **values,
        warp=wp,
        scene_cls=Scene,
        motion_planner_cls=MotionPlanner,
        motion_planner_config_cls=MotionPlannerCfg,
        axis_hold_cls=AxisHold,
        boundary_collision_supported=all(
            "allow_boundary_collision" in signature(method).parameters
            for method in (MotionPlanner.plan_pose, MotionPlanner.plan_cspace)
        ),
        trimesh=trimesh,
        fit_spheres_to_mesh=fit_spheres_to_mesh,
        sphere_fit_type_cls=SphereFitType,
        numpy=np,
    )


def load_ik_bindings() -> CuroboBindings:
    _base()
    raise BackendNotAvailableError(
        "cuRobo v2 inverse kinematics is not adapted by this backend; "
        "the removed curobo.wrap IKSolver API is not a supported fallback"
    )


def load_mpc_bindings() -> CuroboBindings:
    values = _base()
    try:
        from curobo.model_predictive_control import ModelPredictiveControl, ModelPredictiveControlCfg
        from curobo.scene import Scene
    except ImportError as exc:
        raise BackendNotAvailableError("cuRobo v2 ModelPredictiveControl public API is unavailable") from exc
    return CuroboBindings(
        **values,
        scene_cls=Scene,
        mpc_solver_cls=ModelPredictiveControl,
        mpc_solver_config_cls=ModelPredictiveControlCfg,
    )
