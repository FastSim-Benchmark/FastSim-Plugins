from __future__ import annotations

import math
import time
from collections.abc import Callable, Mapping
from contextlib import nullcontext
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import RLock
from typing import Any, cast

import yaml

from fastsim_plugin_mission.task.unisolver.arm.context import ArmPlanningContext
from fastsim_plugin_mission.task.unisolver.arm.joint_holds import JointHoldLayout
from fastsim_plugin_mission.task.unisolver.arm.types import (
    BatchIkRequest,
    BatchIkResult,
    EndEffectorGoal,
    FkRequest,
    FkResult,
    IkRequest,
    IkResult,
    IkSolution,
    JointPlanRequest,
    JointTrajectory,
    MotionPlanResult,
    PlanStatus,
    PosePlanRequest,
    resolve_pose_goals,
)
from fastsim_plugin_mission.task.unisolver.backends.lula.bindings import (
    LulaBindings,
    load_lula_bindings,
)
from fastsim_plugin_mission.task.unisolver.backends.lula.captured_start import (
    CapturedStartTrajectory,
    recovery_start,
    time_recovery,
)
from fastsim_plugin_mission.task.unisolver.backends.lula.config import LulaConfig
from fastsim_plugin_mission.task.unisolver.backends.lula.continuous_trajectory import (
    ContinuousLulaTrajectory,
    interpolated_targets,
    validate_cartesian_reference,
)
from fastsim_plugin_mission.task.unisolver.backends.lula.segmented_trajectory import (
    SegmentedLulaTrajectory,
)
from fastsim_plugin_mission.task.unisolver.core.attachments import (
    ArmContextError,
    ArmContextErrorCode,
)
from fastsim_plugin_mission.task.unisolver.core.capabilities import Capability, SolverDescriptor
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.core.models import JointState, Pose, RobotRootState, Transform
from fastsim_plugin_mission.task.unisolver.core.motion import MotionConfiguration
from fastsim_plugin_mission.task.unisolver.core.result import Err, Ok, Result
from fastsim_plugin_mission.task.unisolver.solver_versions import require_solver_version
from fastsim_plugin_mission.trajectory.model import TrajectoryError


def _vector(value: Any) -> tuple[float, ...]:
    if hasattr(value, "tolist"):
        value = value.tolist()
    while isinstance(value, (list, tuple)) and len(value) == 1 and isinstance(value[0], (list, tuple)):
        value = value[0]
    return tuple(float(item) for item in value)


def _vector3(value: Any) -> tuple[float, float, float]:
    vector = _vector(value)
    return vector[0], vector[1], vector[2]


def _vector4(value: Any) -> tuple[float, float, float, float]:
    vector = _vector(value)
    return vector[0], vector[1], vector[2], vector[3]


def _aligned_position(
    state: JointState,
    joint_names: tuple[str, ...],
) -> tuple[float, ...] | None:
    positions = dict(zip(state.joint_names, state.position, strict=False))
    if any(name not in positions for name in joint_names):
        return None
    return tuple(positions[name] for name in joint_names)


def _aligned_values(
    state: JointState,
    values: tuple[float, ...],
    joint_names: tuple[str, ...],
) -> tuple[float, ...] | None:
    positions = dict(zip(state.joint_names, values, strict=False))
    if any(name not in positions for name in joint_names):
        return None
    return tuple(positions[name] for name in joint_names)


class LulaBackend:
    """Isaac Sim Lula adapter for IK/FK and smooth task-space trajectories.

    The adapter owns no USD prim or Articulation. Robot topology comes only
    from the configured Lula robot-description YAML and URDF files.
    """

    descriptor = SolverDescriptor(
        backend_id="lula",
        backend_version="0.1",
        capabilities=frozenset(
            {
                Capability.ARM_IK,
                Capability.ARM_FK,
                Capability.ARM_MOTION_PLANNING,
            }
        ),
        thread_safe=False,
    )

    def __init__(
        self,
        config: LulaConfig,
        *,
        bindings_loader: Callable[[], LulaBindings] = load_lula_bindings,
        _trajectory_config: LulaConfig | None = None,
        _fixed_model: bool = False,
    ) -> None:
        self.config = config
        self._fixed_model = _fixed_model
        self._model_config = config
        self._tool_frames = config.tool_frames
        self._profiles: tuple[LulaConfig, ...] = (config,)
        self._trajectory_config = _trajectory_config or config
        self._captured = bool(config.capture_lock_joints) or config.joint_weights is not None
        self._continuous_timing_error: dict[str, str] | None = None
        self._bindings = bindings_loader()
        if self._captured:
            require_solver_version("fastsim-kinematics")
            from fastsim_kinematics import CapturedKinematics
        description = cast(dict[str, Any], dict(config.robot_description or {}))
        # Both native constructors consume the description synchronously. Keep
        # the generated file private to construction; no persistent cache or
        # machine-local path becomes part of the authored configuration.
        temporary = (
            TemporaryDirectory(prefix="mission-lula-") if config.robot_description is not None else nullcontext()
        )
        with temporary as directory:
            description_path = config.robot_description_path
            if directory is not None:
                description_path = Path(directory) / "robot.yaml"
                description_path.write_text(yaml.safe_dump(dict(config.robot_description or {})), encoding="utf-8")
            self._solver = (
                self._bindings.kinematics_solver_cls(
                    robot_description_path=str(description_path),
                    urdf_path=str(config.urdf_path),
                    meters_per_stage_unit=config.meters_per_stage_unit,
                )
                if not self._captured
                else CapturedKinematics(
                    config.urdf_path,
                    tuple(description["cspace"]),
                    {
                        rule["name"]: float(rule["value"])
                        for rule in description["cspace_to_urdf_rules"]
                        if rule["name"] in config.capture_lock_joints
                    },
                    self._bindings.numpy,
                    weights=None if config.joint_weights is None else dict(config.joint_weights),
                    fixed_coordinates=_fixed_model,
                )
            )
            if _fixed_model and config.robot_root_frame is not None:
                if config.robot_root_frame not in self._solver.paths:
                    raise ValueError("Lula robot_root_frame is absent from the URDF")
                if any(edge[2] != "fixed" for edge in self._solver.paths[config.robot_root_frame]):
                    raise ValueError("fixed model root must precede the robot's movable coordinates")
            if _trajectory_config is not None and directory is not None:
                (Path(directory) / "robot.yaml").write_text(
                    yaml.safe_dump(dict(_trajectory_config.robot_description or {})), encoding="utf-8",
                )
            self._trajectory_generator = self._bindings.task_space_trajectory_generator_cls(
                robot_description_path=str(description_path),
                urdf_path=str(config.urdf_path),
                meters_per_stage_unit=config.meters_per_stage_unit,
            )
        self._joint_names = tuple(str(name) for name in self._solver.get_joint_names())
        self._frame_names = tuple(str(name) for name in self._solver.get_all_frame_names())
        trajectory_joint_names = tuple(str(name) for name in self._trajectory_generator.get_active_joints())
        self._trajectory_joint_names = trajectory_joint_names
        if _trajectory_config is None and trajectory_joint_names != self._joint_names:
            raise ValueError("Lula kinematics and task-space trajectory generators disagree on active joints")
        if set(self._tool_frames) - set(self._frame_names):
            raise ValueError("Lula tool_frames contains a frame absent from the loaded URDF")
        self._reference_from_model = Transform()
        if config.robot_description is not None and config.robot_root_frame is not None:
            if config.robot_root_frame not in self._frame_names:
                raise ValueError("Lula robot_root_frame is absent from the URDF")
            np = self._bindings.numpy
            position, rotation = self._solver.compute_forward_kinematics(
                config.robot_root_frame,
                np.zeros(len(self._joint_names)),
            )
            model_from_reference = Transform(
                _vector3(np.asarray(position) * config.meters_per_stage_unit),
                _vector4(self._bindings.rot_matrices_to_quats(rotation)),
            )
            self._reference_from_model = model_from_reference.inverse()
        self._configure_trajectory_generator()
        self._arm_planning_context: ArmPlanningContext | None = None
        self._closed = False
        self._lock = RLock()
        self._captured_locks_ready = not config.capture_lock_joints
        if self._captured:
            self.descriptor = replace(self.descriptor, capabilities=self.descriptor.capabilities | {
                Capability.ARM_MULTI_EE_IK, Capability.ARM_MULTI_EE_MOTION_PLANNING,
            })
        if _fixed_model:
            self.descriptor = replace(self.descriptor, capabilities=self.descriptor.capabilities | {
                Capability.MOTION_CONFIGURATION,
            })

    @classmethod
    def from_model(cls, config: LulaConfig, **kwargs: Any) -> LulaBackend:
        """Construct one full coordinate model independently of runtime profiles."""
        if config.robot_description is None or config.joint_weights is None:
            raise ValueError("a fixed Lula model requires a generated description and shared joint weights")
        return cls(config, _fixed_model=True, **kwargs)

    @property
    def tool_frames(self) -> tuple[str, ...]:
        return self._tool_frames

    def configure_motion(self, motion: MotionConfiguration) -> None:
        with self._lock:
            if self._closed or not self._fixed_model:
                raise RuntimeError("motion configuration requires an open fixed Lula model")
            motion.validate_joints(self.joint_names)
            if motion.held_position_tolerances:
                raise ValueError("Lula does not support held position tolerances")
            values: dict[str, Any] = {}
            for quantity in ("velocity", "acceleration", "jerk"):
                defaults = getattr(self._model_config, f"cspace_{quantity}_limits")
                supplied = getattr(motion, f"{quantity}_limits")
                limits = tuple(supplied[name] for name in self.joint_names) if supplied else defaults
                if supplied and (defaults is None or any(a > b for a, b in zip(limits, defaults, strict=True))):
                    raise ValueError(f"{quantity} limits exceed construction limits")
                values[f"cspace_{quantity}_limits"] = limits
            candidate = replace(self.config, **values)
            self._solver.set_motion_constraints(
                held_positions=motion.held_positions, position_bounds=motion.position_bounds,
            )
            self.config = candidate
            try:
                self._configure_trajectory_generator()
            except BaseException:
                self._closed = True
                raise
            self._arm_planning_context = None

    @classmethod
    def from_profiles(cls, configs: tuple[LulaConfig, ...], **kwargs: Any) -> LulaBackend:
        from .profiles import trajectory_config

        native = trajectory_config(configs)
        backend = cls(configs[0], _trajectory_config=native, **kwargs)
        backend._profiles = configs
        backend._tool_frames = tuple(dict.fromkeys(frame for config in configs for frame in config.tool_frames))
        try:
            for config in configs[1:]:
                backend.activate_profile(config)
            backend.activate_profile(configs[0])
        except BaseException:
            backend.close()
            raise
        return backend

    def activate_profile(self, config: object) -> None:
        with self._lock:
            if self._closed:
                raise RuntimeError("Lula backend is closed")
            if self._fixed_model:
                raise RuntimeError("a fixed model selects motion constraints, not structural profiles")
            if not isinstance(config, LulaConfig) or config not in self._profiles:
                raise ValueError("Lula profile was not admitted at construction")
            if config.end_effector_frame not in self._frame_names:
                raise ValueError("Lula end effector is absent from the URDF")
            if self._captured:
                description = cast(dict[str, Any], dict(config.robot_description or {}))
                locks = {rule["name"]: float(rule["value"]) for rule in description["cspace_to_urdf_rules"]
                         if rule["name"] in config.capture_lock_joints}
                self._solver.configure(
                    active=tuple(description["cspace"]), locks=locks,
                    weights=None if config.joint_weights is None else dict(config.joint_weights),
                )
                self._joint_names = tuple(description["cspace"])
            self.config = config
            self._configure_trajectory_generator()
            self._arm_planning_context = None
            self._captured_locks_ready = not config.capture_lock_joints
            np = self._bindings.numpy
            self._solver.set_robot_base_pose(np.zeros(3), np.asarray([1.0, 0.0, 0.0, 0.0]))
            self._reference_from_model = Transform()
            if config.robot_root_frame is not None:
                p, r = self._solver.compute_forward_kinematics(
                    config.robot_root_frame, np.zeros(len(self._joint_names)),
                )
                self._reference_from_model = Transform(
                    _vector3(p), _vector4(self._bindings.rot_matrices_to_quats(r)),
                ).inverse()

    @property
    def locked_joint_positions(self) -> tuple[tuple[str, float], ...]:
        if not self._captured:
            return ()
        return tuple(sorted(self._solver.locks.items()))

    @property
    def joint_hold_layout(self) -> JointHoldLayout:
        names = tuple(name for name, _ in self.locked_joint_positions)
        return JointHoldLayout(tuple(self._joint_names), names, names)

    def apply_locked_joint_positions(self, positions: tuple[tuple[str, float], ...]) -> bool:
        with self._lock:
            if self._closed or not self._captured:
                raise ValueError("captured lock updates require an open captured-kinematics model")
            self.joint_hold_layout.project(positions)
            changed = bool(self._solver.apply_locks(dict(positions)))
            if not changed:
                self._captured_locks_ready = True
                return False
            np = self._bindings.numpy
            self._solver.set_robot_base_pose(np.zeros(3), np.asarray([1.0, 0.0, 0.0, 0.0]))
            if self.config.robot_root_frame is not None:
                p, r = self._solver.compute_forward_kinematics(
                    self.config.robot_root_frame, np.zeros(len(self._joint_names))
                )
                self._reference_from_model = Transform(
                    _vector3(p),
                    _vector4(self._bindings.rot_matrices_to_quats(r)),
                ).inverse()
            self._captured_locks_ready = True
            return changed

    @property
    def joint_names(self) -> tuple[str, ...]:
        return self._joint_names

    @property
    def frame_names(self) -> tuple[str, ...]:
        return self._frame_names

    @property
    def arm_planning_context(self) -> ArmPlanningContext | None:
        return self._arm_planning_context

    def supports(self, capability: Capability) -> bool:
        return Capability(capability) in self.descriptor.capabilities

    def close(self) -> None:
        with self._lock:
            self._closed = True
            self._arm_planning_context = None

    def apply_arm_planning_context(
        self,
        context: ArmPlanningContext,
    ) -> Result[None, ArmContextError]:
        """Retain root/revision facts without claiming collision-world support."""

        with self._lock:
            if self._closed:
                return Err(
                    ArmContextError(
                        ArmContextErrorCode.INVALID_CONTEXT,
                        "Lula backend is closed",
                    )
                )
            if not isinstance(context, ArmPlanningContext):
                return Err(
                    ArmContextError(
                        ArmContextErrorCode.INVALID_CONTEXT,
                        "Lula arm context must be an ArmPlanningContext",
                    )
                )
            current = self._arm_planning_context
            if current is not None and context.revision < current.revision:
                return Err(
                    ArmContextError(
                        ArmContextErrorCode.STALE_REVISION,
                        "Lula arm context revision regressed",
                    )
                )
            self._arm_planning_context = context
            if self.config.capture_lock_joints and (current is None or current.revision != context.revision):
                self._captured_locks_ready = False
            return Ok(None)

    def solve_ik(self, request: IkRequest) -> IkResult:
        with self._lock:
            if not self._captured_locks_ready:
                return _ik_error("captured locks must be bound before IK")
            if self._closed:
                return _ik_error("Lula backend is closed")
            warm_start = _aligned_position(request.current_state, self._joint_names)
            if warm_start is None:
                return _ik_error(_missing_joint_message(request.current_state))
            retract = (
                None
                if request.retract_position is None
                else _aligned_values(
                    request.current_state,
                    request.retract_position,
                    self._joint_names,
                )
            )
            if request.retract_position is not None and retract is None:
                return _ik_error(_missing_joint_message(request.current_state))
            root = request.robot_root or RobotRootState.identity(
                request.current_state.robot_id,
                request.current_state.frame_id,
                revision=request.current_state.revision,
            )
            self._set_robot_root(root)
            self._set_retract_seed(retract)
            resolved = resolve_pose_goals(request.goals, self.config.end_effector_frame, self.tool_frames)
            if not self._captured and len(resolved[0]) > 1:
                return _ik_error("native Lula does not support simultaneous EE IK; use a fixed captured model")
            started = time.perf_counter()
            for index, goal in enumerate(request.goals):
                solution, success = self._compute_ik(goal, warm_start)
                if success:
                    return IkResult(
                        status=PlanStatus.SUCCESS,
                        solution=IkSolution(
                            joint_names=self._joint_names,
                            position=solution,
                            goal_index=index,
                        ),
                        solve_time_s=time.perf_counter() - started,
                        diagnostics={"attempted_goals": index + 1},
                    )
            return IkResult(
                status=PlanStatus.INFEASIBLE,
                solve_time_s=time.perf_counter() - started,
                diagnostics={"attempted_goals": len(request.goals)},
            )

    def solve_batch_ik(self, request: BatchIkRequest) -> BatchIkResult:
        with self._lock:
            if not self._captured_locks_ready:
                return BatchIkResult(tuple(_ik_error("captured locks must be bound before IK") for _ in request.goals))
            if self._closed:
                return BatchIkResult(tuple(_ik_error("Lula backend is closed") for _ in request.goals))
            warm_start = _aligned_position(request.current_state, self._joint_names)
            if warm_start is None:
                error = _ik_error(_missing_joint_message(request.current_state))
                return BatchIkResult(tuple(error for _ in request.goals))
            retract = (
                None
                if request.retract_position is None
                else _aligned_values(
                    request.current_state,
                    request.retract_position,
                    self._joint_names,
                )
            )
            if request.retract_position is not None and retract is None:
                error = _ik_error(_missing_joint_message(request.current_state))
                return BatchIkResult(tuple(error for _ in request.goals))
            root = request.robot_root or RobotRootState.identity(
                request.current_state.robot_id,
                request.current_state.frame_id,
                revision=request.current_state.revision,
            )
            self._set_robot_root(root)
            self._set_retract_seed(retract)
            resolved = resolve_pose_goals(request.goals, self.config.end_effector_frame, self.tool_frames)
            if not self._captured and len(resolved[0]) > 1:
                return BatchIkResult(tuple(_ik_error("native Lula does not support simultaneous EE IK")
                                           for _ in request.goals))
            results = []
            for index, goal in enumerate(request.goals):
                started = time.perf_counter()
                solution, success = self._compute_ik(goal, warm_start)
                results.append(
                    IkResult(
                        status=(PlanStatus.SUCCESS if success else PlanStatus.INFEASIBLE),
                        solution=(
                            IkSolution(
                                joint_names=self._joint_names,
                                position=solution,
                                goal_index=index,
                            )
                            if success
                            else None
                        ),
                        solve_time_s=time.perf_counter() - started,
                    )
                )
            return BatchIkResult(tuple(results))

    def solve_fk(self, request: FkRequest) -> FkResult:
        with self._lock:
            if not self._captured_locks_ready:
                raise ValueError("captured locks must be bound before FK")
            root = request.robot_root or RobotRootState.identity(
                request.state.robot_id,
                request.state.frame_id,
                revision=request.state.revision,
            )
            self._set_robot_root(root)
            positions = dict(zip(request.state.joint_names, request.state.position, strict=False))
            ordered = tuple(positions[name] for name in self._joint_names)
            end_effector = self._compute_fk(
                self.config.end_effector_frame,
                ordered,
                request.state,
            )
            links = {name: self._compute_fk(name, ordered, request.state) for name in request.link_names}
            return FkResult(end_effector_pose=end_effector, link_poses=links)

    def plan_to_pose(self, request: PosePlanRequest) -> MotionPlanResult:
        """Generate a smooth, time-parameterized linear task-space trajectory."""

        if request.hold_axis is not None:
            return _motion_error("Lula does not support the per-motion hold_axis constraint")
        if request.allow_boundary_collision != "none":
            return _motion_error("Lula does not support per-motion boundary contact")
        with self._lock:
            self._continuous_timing_error = None
            if self._closed:
                return _motion_error("Lula backend is closed")
            if not self._captured_locks_ready:
                return _motion_error("captured locks must be bound before planning")
            if (request.collision_policy.disabled_collision_ids
                    or request.collision_policy.stationary_contact_links):
                return _motion_error("Lula task-space trajectories do not accept collision-policy exceptions")
            start = _aligned_position(request.start_state, self._joint_names)
            if start is None:
                return _motion_error(_missing_joint_message(request.start_state))
            root = request.robot_root or RobotRootState.identity(
                request.start_state.robot_id,
                request.start_state.frame_id,
                revision=request.start_state.revision,
            )
            self._set_robot_root(root)
            resolved = resolve_pose_goals(request.goals, self.config.end_effector_frame, self.tool_frames)
            if not self._captured and len(resolved[0]) > 1:
                return _motion_error("native Lula does not support simultaneous EE paths; use a fixed captured model")
            start_poses = {frame: self._compute_fk(frame, start, request.start_state) for frame in resolved[0]}
            model_root = root.pose.compose(self._reference_from_model)
            started = time.perf_counter()
            failures = 0
            for goal_index, poses in enumerate(resolved):
                if self._captured:
                    native = self._captured_cartesian_trajectory(start, start_poses, poses)
                else:
                    frame, goal = next(iter(poses.items()))
                    start_local = start_poses[frame].relative_to(model_root)
                    goal_local = goal.relative_to(model_root)
                    positions = self._bindings.numpy.asarray(
                        (start_local.position, goal_local.position), dtype=self._bindings.numpy.float64,
                    )
                    orientations = self._bindings.numpy.asarray(
                        (start_local.quaternion, goal_local.quaternion), dtype=self._bindings.numpy.float64,
                    )
                    path = self._bindings.build_composite_task_space_path(
                        self._bindings.numpy.asarray(start, dtype=self._bindings.numpy.float64),
                        positions, orientations,
                    )
                    native = self._trajectory_generator.compute_task_space_trajectory_from_path_spec(path, frame)
                if native is None:
                    failures += 1
                    continue
                trajectory = self._sample_trajectory(
                    native,
                    request.start_state.frame_id,
                    start,
                )
                if trajectory is None:
                    failures += 1
                    continue
                errors = [self._terminal_pose_error(trajectory, request.start_state, root, goal, frame)
                          for frame, goal in poses.items()]
                position_error = max(error[0] for error in errors)
                rotation_error = max(error[1] for error in errors)
                if not self._terminal_error_accepted(
                    position_error,
                    rotation_error,
                ):
                    failures += 1
                    continue
                continuous = isinstance(native, ContinuousLulaTrajectory) or (
                    isinstance(native, CapturedStartTrajectory)
                    and any(isinstance(segment, ContinuousLulaTrajectory) for segment in native.segments)
                )
                return MotionPlanResult(
                    status=PlanStatus.SUCCESS,
                    trajectory=trajectory,
                    selected_goal_index=goal_index,
                    planning_time_s=time.perf_counter() - started,
                    position_error=position_error,
                    rotation_error=rotation_error,
                    diagnostics={
                        "generator": ("CapturedKinematics+BoundedQuintic" if continuous
                                      else "CapturedKinematics+LulaCSpace" if self._captured
                                      else "LulaTaskSpaceTrajectoryGenerator"),
                        "task_space_interpolation": "linear",
                        "time_parameterization": "mission_bounded_quintic_c2" if continuous else "lula_time_optimal",
                        "cartesian_curve_revalidated": continuous,
                        "boundary_stop_count": len(native.segments) - 1
                        if isinstance(native, SegmentedLulaTrajectory) else 0,
                        "captured_start_recovery_intervals": 1 if isinstance(native, CapturedStartTrajectory) else 0,
                        "collision_checked": False,
                        "attempted_goals": goal_index + 1,
                        "duration_s": self._trajectory_duration(trajectory),
                        "end_effectors": tuple(poses),
                    },
                )
            return MotionPlanResult(
                status=PlanStatus.INFEASIBLE,
                planning_time_s=time.perf_counter() - started,
                diagnostics={
                    "generator": "LulaTaskSpaceTrajectoryGenerator",
                    "collision_checked": False,
                    "attempted_goals": len(request.goals),
                    "failed_goals": failures,
                    **({"continuous_timing_error": self._continuous_timing_error}
                       if self._continuous_timing_error is not None else {}),
                },
            )

    def _captured_cartesian_trajectory(
        self, start: tuple[float, ...], start_poses: Mapping[str, Pose], goals: Mapping[str, Pose],
    ) -> Any:
        np = self._bindings.numpy
        measured = np.asarray(start, dtype=float)
        recovered = recovery_start(self._solver, measured, start_poses, np)
        if recovered is None:
            return None
        connector = None
        if np.any(recovered != measured):
            if (self._trajectory_joint_names != self._joint_names
                    or any(v is None for v in (self.config.cspace_velocity_limits,
                                               self.config.cspace_acceleration_limits,
                                               self.config.cspace_jerk_limits))):
                return None
            connector = time_recovery(
                self._trajectory_generator, measured, recovered, self._trajectory_joint_names,
                self._solver.effective_bounds, self.config.interpolation_dt, self.config.min_time_span, np,
            )
            if connector is None:
                return None
            adjusted_poses = {}
            for frame, pose in start_poses.items():
                p, r = self._solver.compute_forward_kinematics(frame, recovered)
                adjusted_poses[frame] = Pose(
                    pose.frame_id, _vector3(p), _vector4(self._bindings.rot_matrices_to_quats(r)),
                )
            start_poses = adjusted_poses
        waypoints = self._solver.multi_frame_cartesian_path(
            start=recovered,
            start_poses={frame: (pose.position, pose.quaternion) for frame, pose in start_poses.items()},
            goal_poses={frame: (pose.position, pose.quaternion) for frame, pose in goals.items()},
            max_waypoints=self.config.max_trajectory_waypoints,
        )
        if waypoints is None:
            return None
        active_waypoints = waypoints
        if self._trajectory_joint_names != self._joint_names:
            np = self._bindings.numpy
            values = np.asarray(waypoints)
            active = {name: index for index, name in enumerate(self._joint_names)}
            waypoints = np.column_stack([
                values[:, active[name]] if name in active else np.full(len(values), self._solver.locks[name])
                for name in self._trajectory_joint_names
            ])
        # Do not manufacture stationary joins at bound-touching IK waypoints.
        # Native Lula remains the unchanged fast path. If its cubic cannot
        # respect a boundary plateau, use a bounded C2 reference and recertify
        # the complete Cartesian path before accepting it.
        native = self._trajectory_generator.compute_c_space_trajectory(waypoints)
        if native is None:
            native = self._continuous_captured_trajectory(active_waypoints, start_poses, goals)
        if native is None or connector is None:
            return native
        return CapturedStartTrajectory(connector, native, measured, self.config.interpolation_dt)

    def _trajectory_limit_values(self, name: str) -> tuple[float, ...] | None:
        values = cast(tuple[float, ...] | None, getattr(self.config, name))
        if values is None or self._trajectory_joint_names == self._joint_names:
            return values
        defaults = getattr(self._trajectory_config, name)
        if defaults is None:
            return None
        by_name = dict(zip(self._trajectory_joint_names, defaults, strict=True))
        by_name.update(zip(self._joint_names, values, strict=True))
        return tuple(by_name[joint] for joint in self._trajectory_joint_names)

    def _continuous_captured_trajectory(
        self, waypoints: Any, start: Mapping[str, Pose], goals: Mapping[str, Pose],
    ) -> ContinuousLulaTrajectory | None:
        np = self._bindings.numpy
        quantities = tuple(self._trajectory_limit_values(f"cspace_{name}_limits")
                           for name in ("velocity", "acceleration", "jerk"))
        if any(values is None for values in quantities):
            self._continuous_timing_error = {
                "code": "MISSING_LIMITS", "message": "continuous timing requires V/A/J limits",
            }
            return None
        values = np.asarray(waypoints, dtype=float)
        position_tolerance = min(1e-3 if self.config.position_tolerance is None
                                 else self.config.position_tolerance, 1e-4)
        rotation_tolerance = min(1e-2 if self.config.orientation_tolerance is None
                                 else self.config.orientation_tolerance, 1e-3)
        for refinement in range(4):
            layout = {name: i for i, name in enumerate(self._joint_names)}
            full = np.column_stack([
                values[:, layout[name]] if name in layout else np.full(len(values), self._solver.locks[name])
                for name in self._trajectory_joint_names
            ])
            try:
                velocity, acceleration, jerk = quantities
                assert velocity is not None and acceleration is not None and jerk is not None
                curve = ContinuousLulaTrajectory(
                    full, self._trajectory_joint_names, self._solver.effective_bounds,
                    velocity, acceleration, jerk, self.config.interpolation_dt, self.config.min_time_span,
                    self.config.max_trajectory_waypoints, np,
                )
            except TrajectoryError as error:
                self._continuous_timing_error = {"code": error.code, "message": str(error)}
                return None
            if validate_cartesian_reference(
                curve, self._solver, self._trajectory_joint_names, self._joint_names, start, goals,
                position_tolerance, rotation_tolerance, np,
            ):
                self._continuous_timing_error = None
                return curve
            if refinement == 3 or 2 * len(values) - 1 > self.config.max_trajectory_waypoints:
                break
            refined = []
            for index in range(len(values) - 1):
                refined.append(values[index])
                targets = interpolated_targets(start, goals, (index + .5) / (len(values) - 1), np)
                midpoint, success = self._solver.compute_multi_frame_inverse_kinematics(
                    targets=targets, warm_start=values[index], position_tolerance=1e-5, orientation_tolerance=1e-4,
                )
                if not success:
                    self._continuous_timing_error = {
                        "code": "REFINEMENT_IK", "message": "bounded Cartesian refinement failed",
                    }
                    return None
                refined.append(midpoint)
            values = np.asarray([*refined, values[-1]])
        self._continuous_timing_error = {
            "code": "CARTESIAN_PATH", "message": "continuous curve exceeds Cartesian corridor",
        }
        return None

    def plan_to_joints(self, request: JointPlanRequest) -> MotionPlanResult:
        del request
        return _motion_error("the Lula task-space trajectory profile supports PosePlanRequest only")

    def _configure_trajectory_generator(self) -> None:
        np = self._bindings.numpy
        if self._captured:
            bounds = self._solver.effective_bounds
            self._trajectory_generator.set_c_space_position_limits(
                [bounds[name][0] for name in self._trajectory_joint_names],
                [bounds[name][1] for name in self._trajectory_joint_names],
            )
        expected = len(self._joint_names)
        setters = (
            (
                self.config.cspace_velocity_limits,
                self._trajectory_generator.set_c_space_velocity_limits,
                "cspace_velocity_limits",
            ),
            (
                self.config.cspace_acceleration_limits,
                self._trajectory_generator.set_c_space_acceleration_limits,
                "cspace_acceleration_limits",
            ),
            (
                self.config.cspace_jerk_limits,
                self._trajectory_generator.set_c_space_jerk_limits,
                "cspace_jerk_limits",
            ),
        )
        for values, setter, name in setters:
            if values is None:
                continue
            if len(values) != expected:
                raise ValueError(f"{name} must contain one value for each of {expected} Lula active joints")
            if self._trajectory_joint_names != self._joint_names:
                native_values = getattr(self._trajectory_config, name)
                by_name = dict(zip(self._trajectory_joint_names, native_values, strict=True))
                by_name.update(zip(self._joint_names, values, strict=True))
                values = tuple(by_name[joint] for joint in self._trajectory_joint_names)
            setter(np.asarray(values, dtype=np.float64))
        self._trajectory_generator.set_c_space_trajectory_generator_solver_param(
            "min_time_span",
            self.config.min_time_span,
        )

    def _sample_trajectory(
        self,
        native: Any,
        frame_id: FrameId,
        expected_start: tuple[float, ...],
    ) -> JointTrajectory | None:
        start_time = float(native.start_time)
        end_time = float(native.end_time)
        duration = end_time - start_time
        if not math.isfinite(duration) or duration <= 0.0:
            return None
        if duration < self.config.interpolation_dt:
            return None
        # The public control path uses one uniform period.  Choose the largest
        # bounded interval count whose resulting period is no faster than the
        # configured command cadence; using ceil() would silently exceed a
        # 60 Hz target whenever the native duration is not an exact multiple.
        intervals = (native.sample_intervals if isinstance(native, (SegmentedLulaTrajectory, ContinuousLulaTrajectory))
                     else max(1, math.floor(duration / self.config.interpolation_dt)))
        if intervals + 1 > self.config.max_trajectory_waypoints:
            return None
        dt = (native.period if isinstance(native, (SegmentedLulaTrajectory, ContinuousLulaTrajectory))
              else duration / intervals)
        position: list[tuple[float, ...]] = []
        velocity: list[tuple[float, ...]] = []
        for index in range(intervals + 1):
            sample_time = end_time if index == intervals else start_time + index * dt
            sample = native.get_joint_targets(sample_time)
            if sample is None:
                return None
            positions, velocities = sample
            p, v = _vector(positions), _vector(velocities)
            if len(p) != len(self._trajectory_joint_names) or len(v) != len(self._trajectory_joint_names):
                return None
            for native_index, name in enumerate(self._trajectory_joint_names):
                if self._captured:
                    lower, upper = self._solver.effective_bounds[name]
                    exact_measured_start = (index == 0 and isinstance(native, CapturedStartTrajectory)
                                            and p == tuple(native.measured_start))
                    if not exact_measured_start and not lower <= p[native_index] <= upper:
                        return None
                if name not in self._joint_names and (
                    abs(p[native_index] - self._solver.locks[name]) > 1.0e-5 or abs(v[native_index]) > 1.0e-5
                ):
                    return None
                if self._fixed_model and name in self._solver.held_positions and (
                    abs(p[native_index] - self._solver.held_positions[name]) > 1.0e-8 or abs(v[native_index]) > 1.0e-8
                ):
                    return None
            indices = tuple(self._trajectory_joint_names.index(name) for name in self._joint_names)
            position.append(tuple(p[i] for i in indices))
            velocity.append(tuple(v[i] for i in indices))
        if any(len(row) != len(self._joint_names) for row in (*position, *velocity)):
            return None
        if any(abs(actual - expected) > 1.0e-5 for actual, expected in zip(position[0], expected_start, strict=True)):
            return None
        if any(abs(value) > 1.0e-5 for value in (*velocity[0], *velocity[-1])):
            return None
        limits = self.config.cspace_velocity_limits
        if limits is not None and any(
            abs(value) > limit * (1.0 + 1.0e-6) + 1.0e-9
            for row in velocity
            for value, limit in zip(row, limits, strict=True)
        ):
            return None
        return JointTrajectory(
            frame_id=frame_id,
            joint_names=self._joint_names,
            position=tuple(position),
            velocity=tuple(velocity),
            dt=dt,
        )

    @staticmethod
    def _trajectory_duration(trajectory: JointTrajectory) -> float:
        if trajectory.dt is None:
            raise ValueError("sampled Lula trajectory omitted dt")
        return trajectory.dt * (len(trajectory.position) - 1)

    def _terminal_pose_error(
        self,
        trajectory: JointTrajectory,
        start_state: JointState,
        root: RobotRootState,
        goal: Pose,
        frame: str | None = None,
    ) -> tuple[float, float]:
        terminal_state = JointState(
            robot_id=start_state.robot_id,
            frame_id=start_state.frame_id,
            joint_names=trajectory.joint_names,
            position=trajectory.position[-1],
            revision=start_state.revision,
        )
        self._set_robot_root(root)
        terminal = self._compute_fk(
            self.config.end_effector_frame if frame is None else frame,
            trajectory.position[-1],
            terminal_state,
        )
        position_error = math.sqrt(
            sum(
                (actual - expected) ** 2
                for actual, expected in zip(
                    terminal.position,
                    goal.position,
                    strict=True,
                )
            )
        )
        quaternion_dot = abs(
            sum(
                actual * expected
                for actual, expected in zip(
                    terminal.quaternion,
                    goal.quaternion,
                    strict=True,
                )
            )
        )
        rotation_error = 2.0 * math.acos(min(1.0, quaternion_dot))
        return position_error, rotation_error

    def _terminal_error_accepted(
        self,
        position_error: float,
        rotation_error: float,
    ) -> bool:
        position_tolerance = 1.0e-3 if self.config.position_tolerance is None else self.config.position_tolerance
        orientation_tolerance = (
            1.0e-2 if self.config.orientation_tolerance is None else self.config.orientation_tolerance
        )
        return position_error <= position_tolerance and rotation_error <= orientation_tolerance

    def _set_robot_root(self, root: RobotRootState) -> None:
        np = self._bindings.numpy
        scale = float(self.config.meters_per_stage_unit)
        pose = root.pose.compose(self._reference_from_model)
        self._solver.set_robot_base_pose(
            np.asarray(pose.position, dtype=np.float64) / scale,
            np.asarray(pose.quaternion, dtype=np.float64),
        )

    def _set_retract_seed(self, retract: tuple[float, ...] | None) -> None:
        np = self._bindings.numpy
        seeds = (
            np.empty((0, len(self._joint_names)), dtype=np.float64)
            if retract is None
            else np.asarray((retract,), dtype=np.float64)
        )
        self._solver.set_default_cspace_seeds(seeds)

    def _compute_ik(
        self,
        goal: Pose | EndEffectorGoal,
        warm_start: tuple[float, ...],
    ) -> tuple[tuple[float, ...], bool]:
        np = self._bindings.numpy
        scale = float(self.config.meters_per_stage_unit)
        position_tolerance = self.config.position_tolerance
        poses = resolve_pose_goals((goal,), self.config.end_effector_frame, self.tool_frames)[0]
        if self._captured:
            solution, success = self._solver.compute_multi_frame_inverse_kinematics(
                targets={frame: (np.asarray(pose.position) / scale, np.asarray(pose.quaternion))
                         for frame, pose in poses.items()},
                warm_start=np.asarray(warm_start),
                position_tolerance=None if position_tolerance is None else position_tolerance / scale,
                orientation_tolerance=self.config.orientation_tolerance,
            )
            return _vector(solution), bool(success)
        frame, pose = next(iter(poses.items()))
        solution, success = self._solver.compute_inverse_kinematics(
            frame_name=frame,
            target_position=np.asarray(pose.position, dtype=np.float64) / scale,
            target_orientation=np.asarray(pose.quaternion, dtype=np.float64),
            warm_start=np.asarray(warm_start, dtype=np.float64),
            position_tolerance=(None if position_tolerance is None else float(position_tolerance) / scale),
            orientation_tolerance=self.config.orientation_tolerance,
        )
        return _vector(solution), bool(success)

    def _compute_fk(
        self,
        frame_name: str,
        joint_positions: tuple[float, ...],
        state: JointState,
    ) -> Pose:
        np = self._bindings.numpy
        position, rotation = self._solver.compute_forward_kinematics(
            frame_name,
            np.asarray(joint_positions, dtype=np.float64),
        )
        quaternion = self._bindings.rot_matrices_to_quats(rotation)
        scale = float(self.config.meters_per_stage_unit)
        canonical_position = _vector3(position)
        return Pose(
            state.frame_id,
            (
                canonical_position[0] * scale,
                canonical_position[1] * scale,
                canonical_position[2] * scale,
            ),
            _vector4(quaternion),
        )


def _ik_error(message: str) -> IkResult:
    return IkResult(
        status=PlanStatus.ERROR,
        diagnostics={"backend_error": message},
    )


def _motion_error(message: str) -> MotionPlanResult:
    return MotionPlanResult(
        status=PlanStatus.ERROR,
        diagnostics={"backend_error": message, "collision_checked": False},
    )


def _missing_joint_message(state: JointState) -> str:
    return f"joint state is missing Lula active joints for robot {state.robot_id!r}"


__all__ = ["LulaBackend"]
