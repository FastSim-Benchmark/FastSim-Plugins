"""Native numerical adapter. Physical state and control remain outside it."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from fastsim_plugin_mission.task.unisolver.core.capabilities import Capability, SolverDescriptor
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyExecution, WholeBodyProblem

from .config import WholeBodyQPConfig


class WholeBodyQPBackend:
    descriptor = SolverDescriptor(
        "wholebody_qp", "0.2.0", frozenset({Capability.WHOLE_BODY_VELOCITY_QP}), thread_safe=False
    )

    def __init__(self, config: WholeBodyQPConfig) -> None:
        from fastsim_wholebody_qp import RobotModel

        if not isinstance(config, WholeBodyQPConfig):
            raise TypeError("wholebody_qp requires WholeBodyQPConfig")
        if config.alignment_tolerance_rad >= math.pi / 2:
            raise ValueError("wholebody alignment_tolerance_rad must be below pi/2 for door-axis tracking")
        self.config = config
        robot = RobotModel(Path(config.urdf_path), config.tool_frame)
        self._joint_names = tuple(robot.independent)
        if not robot.model.existFrame(config.reference_link):
            raise ValueError("reference_link is absent from the URDF")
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
        )
        self._solver = WholeBodyQP(
            robot, 0, config=self._solver_config, obstacle_capacity=config.obstacle_capacity,
        )
        self._execution: _NumericalExecution | None = None
        self._closed = False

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

    def step(self, problem: WholeBodyProblem) -> Any:
        if self.closed:
            raise RuntimeError("wholebody execution is closed")
        if not isinstance(problem, WholeBodyProblem):
            raise TypeError("wholebody solver requires a WholeBodyProblem")
        return self.solver.step(
            problem.q, problem.target, problem.obstacles,
            point_tasks=problem.point_tasks, joint_targets=problem.joint_targets,
        )

    def close(self) -> None:
        self.closed = True
