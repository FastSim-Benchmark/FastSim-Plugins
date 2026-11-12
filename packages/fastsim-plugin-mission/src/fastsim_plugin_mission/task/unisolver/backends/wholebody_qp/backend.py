"""Native numerical adapter. Physical state and control remain outside it."""

from __future__ import annotations

import math
from dataclasses import fields, replace
from pathlib import Path
from typing import Any

from fastsim_plugin_mission.task.unisolver.core.capabilities import Capability, SolverDescriptor
from fastsim_plugin_mission.task.unisolver.core.motion import MotionConfiguration
from fastsim_plugin_mission.task.unisolver.solver_versions import require_solver_version
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyExecution, WholeBodyProblem

from .config import WholeBodyQPConfig


class WholeBodyQPBackend:
    descriptor = SolverDescriptor(
        "wholebody_qp", "0.2.0", frozenset({Capability.WHOLE_BODY_VELOCITY_QP}), thread_safe=False
    )

    def __init__(self, config: WholeBodyQPConfig, *, _fixed_model: bool = False) -> None:
        require_solver_version("fastsim-wholebody-qp")
        from fastsim_wholebody_qp import RobotModel

        if not isinstance(config, WholeBodyQPConfig):
            raise TypeError("wholebody_qp requires WholeBodyQPConfig")
        if config.alignment_tolerance_rad >= math.pi / 2:
            raise ValueError("wholebody alignment_tolerance_rad must be below pi/2 for door-axis tracking")
        self.config = config
        self._fixed_model = _fixed_model
        self._profiles: tuple[WholeBodyQPConfig, ...] = (config,)
        robot = RobotModel(Path(config.urdf_path), config.tool_frame, tool_frames=config.tool_frames)
        self._joint_names = tuple(robot.independent)
        if set(config.held_joints) - set(self._joint_names):
            raise ValueError("held_joints contains unknown independent joints")
        for name, value in config.held_joint_targets.items():
            joint = robot.model.joints[robot.model.getJointId(name)]
            if (
                joint.nv != 1 or joint.nq not in (1, 2)
                or (joint.nq == 1 and not robot.model.lowerPositionLimit[joint.idx_q]
                    <= value <= robot.model.upperPositionLimit[joint.idx_q])
            ):
                raise ValueError(f"held joint target exceeds a scalar URDF limit: {name}")
        from fastsim_wholebody_qp import CollisionPolicy, JointMotion, SolverConfig, WholeBodyQP

        self._robot = robot
        self._solver_config = SolverConfig(
            dt=config.dt, safe_distance=config.safe_distance,
            activation_distance=config.activation_distance, max_iterations=config.max_iterations,
            joint_motion={key: JointMotion(**dict(value)) for key, value in config.joint_motion.items()},
            collision_policy=CollisionPolicy(config.excluded_frame_pairs),
            geometry_backend=config.geometry_backend,
            geometry_device=config.geometry_device,
            **({"velocity_smoothing_scale": config.velocity_smoothing_scale}
               if config.velocity_smoothing_scale != 1.0 else {}),
        )
        self._solver = WholeBodyQP(
            robot, 0, config=self._solver_config, obstacle_capacity=config.obstacle_capacity,
            fixed_workspace=True,
        )
        self._execution: _NumericalExecution | None = None
        self._closed = False
        self._model_velocity_limits = {
            name: float(self._solver.vmax[robot.model.joints[robot.model.getJointId(name)].idx_v])
            for name in self.joint_names
        }
        if _fixed_model:
            self.descriptor = replace(self.descriptor, capabilities=self.descriptor.capabilities | {
                Capability.MOTION_CONFIGURATION,
            })

    @classmethod
    def from_model(cls, config: WholeBodyQPConfig) -> WholeBodyQPBackend:
        if not config.tool_frames:
            raise ValueError("a fixed wholebody model must declare its tool_frames")
        if config.held_joints or config.held_joint_targets:
            raise ValueError("fixed-model holds belong to MotionConfiguration")
        return cls(config, _fixed_model=True)

    @property
    def tool_frames(self) -> tuple[str, ...]:
        return tuple(self._robot.tool_frames)

    def configure_motion(self, motion: MotionConfiguration) -> None:
        if self._closed or not self._fixed_model:
            raise RuntimeError("motion configuration requires an idle fixed wholebody model")
        if self._execution is not None and not self._execution.closed:
            raise ValueError("motion configuration requires an idle fixed wholebody model")
        motion.validate_joints(self.joint_names)
        if motion.position_bounds:
            raise ValueError("wholebody QP does not support runtime position bounds")
        if motion.held_position_tolerances:
            raise ValueError("wholebody QP does not support held position tolerances")
        if motion.acceleration_limits or motion.jerk_limits:
            raise ValueError("wholebody QP does not support hard acceleration or jerk limits")
        from fastsim_wholebody_qp import JointMotion

        preferences = {}
        for name in self.joint_names:
            default = self._model_velocity_limits[name]
            speed = motion.velocity_limits.get(name, default)
            if speed > default:
                raise ValueError(f"velocity limit exceeds construction limit: {name}")
            values = dict(self.config.joint_motion.get(name, {}))
            preferences[name] = JointMotion(**{**values, "speed_limit": speed})
        self._solver.set_held_positions(motion.held_positions)
        self._solver.configure_motion(joint_motion=preferences)

    @classmethod
    def from_profiles(cls, configs: tuple[WholeBodyQPConfig, ...]) -> WholeBodyQPBackend:
        if not configs:
            raise ValueError("wholebody requires at least one profile")
        mutable = {"tool_frame", "joint_motion", "held_joints", "held_joint_targets", "effectors",
                   "max_tracking_error_si", "allowed_static_contacts", "alignment_tolerance_m",
                   "alignment_tolerance_rad"}
        first = configs[0]
        for config in configs[1:]:
            for field in fields(first):
                if field.name not in mutable and getattr(config, field.name) != getattr(first, field.name):
                    raise ValueError(f"wholebody profile cannot change {field.name} on one instance")
        backend = cls(first)
        backend._profiles = configs
        try:
            for config in configs[1:]:
                backend.activate_profile(config)
            backend.activate_profile(first)
        except BaseException:
            backend.close()
            raise
        return backend

    def activate_profile(self, config: object) -> None:
        if self._fixed_model:
            raise RuntimeError("a fixed model selects motion constraints, not structural profiles")
        if not isinstance(config, WholeBodyQPConfig):
            raise TypeError("wholebody profile requires WholeBodyQPConfig")
        if self._closed or (self._execution is not None and not self._execution.closed):
            raise RuntimeError("cannot switch a closed or executing wholebody solver")
        if config not in self._profiles:
            raise ValueError("wholebody profile was not admitted at construction")
        if config.alignment_tolerance_rad >= math.pi / 2:
            raise ValueError("wholebody alignment_tolerance_rad must be below pi/2 for door-axis tracking")
        if set(config.held_joints) - set(self._joint_names):
            raise ValueError("held_joints contains unknown independent joints")
        for name, value in config.held_joint_targets.items():
            joint = self._robot.model.joints[self._robot.model.getJointId(name)]
            if (
                joint.nv != 1 or joint.nq not in (1, 2)
                or (joint.nq == 1 and not self._robot.model.lowerPositionLimit[joint.idx_q]
                    <= value <= self._robot.model.upperPositionLimit[joint.idx_q])
            ):
                raise ValueError(f"held joint target exceeds a scalar URDF limit: {name}")
        from fastsim_wholebody_qp import JointMotion

        self._solver.configure_motion(
            joint_motion={name: JointMotion(**dict(value)) for name, value in config.joint_motion.items()},
            tool_frame=config.tool_frame,
        )
        self.config = config

    @property
    def joint_names(self) -> tuple[str, ...]:
        return self._joint_names

    def supports(self, capability: Capability) -> bool:
        return capability in self.descriptor.capabilities

    def start(self) -> WholeBodyExecution:
        if self._closed:
            raise RuntimeError("wholebody backend is closed")
        if self._execution is not None and not self._execution.closed:
            raise RuntimeError("wholebody execution is already active")
        self._execution = _NumericalExecution(self._solver)
        return self._execution

    def close(self) -> None:
        if self._execution is not None:
            self._execution.close()
        self._solver.close()
        self._closed = True


class _NumericalExecution:
    """One numerical session, with no door, annotation or completion semantics."""
    def __init__(self, solver: Any) -> None:
        self.solver = solver
        self.closed = False

    def reset(self, *, posture: Any) -> None:
        if self.closed:
            raise RuntimeError("wholebody execution is closed")
        self.solver.reset(posture=posture)

    def checkpoint_command_history(self) -> Any:
        if self.closed:
            raise RuntimeError("wholebody execution is closed")
        return self.solver.previous.copy()

    def restore_command_history(self, previous: Any) -> None:
        """Discard a zero-applied proposal without resetting posture or geometry."""
        import numpy as np

        if self.closed or previous.shape != self.solver.previous.shape or not np.all(np.isfinite(previous)):
            raise RuntimeError("invalid wholebody command history checkpoint")
        self.solver.previous = previous.copy()
        self.solver.solver.warm_start(x=previous, y=np.zeros(self.solver.row_capacity))

    def step(self, problem: WholeBodyProblem) -> Any:
        if self.closed:
            raise RuntimeError("wholebody execution is closed")
        if not isinstance(problem, WholeBodyProblem):
            raise TypeError("wholebody solver requires a WholeBodyProblem")
        if problem.held_positions is not None:
            self.solver.set_held_positions(problem.held_positions)
        return self.solver.step(
            problem.q, problem.target, problem.obstacles,
            point_tasks=problem.point_tasks, joint_targets=problem.joint_targets,
            **({"frame_targets": problem.frame_targets} if problem.frame_targets is not None else {}),
        )

    def close(self) -> None:
        self.closed = True
