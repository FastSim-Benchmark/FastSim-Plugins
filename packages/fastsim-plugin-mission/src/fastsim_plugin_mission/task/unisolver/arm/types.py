from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import StrEnum
from types import MappingProxyType
from typing import Any

from fastsim_plugin_mission.task.unisolver.core.collision_world import CollisionPolicy
from fastsim_plugin_mission.task.unisolver.core.errors import FrameMismatchError
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.core.math import finite_tuple
from fastsim_plugin_mission.task.unisolver.core.models import JointCommand, JointState, Pose, RobotRootState


class PlanStatus(StrEnum):
    SUCCESS = "success"
    INFEASIBLE = "infeasible"
    TIMEOUT = "timeout"
    CANCELLED = "cancelled"
    ERROR = "error"


@dataclass(frozen=True, slots=True)
class MotionPlanOptions:
    max_attempts: int = 30
    timeout_s: float = 10.0
    enable_graph: bool = True
    graph_attempt: int = 3
    finetune_dt_scale: float = 0.85
    check_start_validity: bool = False

    def __post_init__(self) -> None:
        if int(self.max_attempts) < 1 or int(self.graph_attempt) < 1:
            raise ValueError("planning attempts must be positive")
        for name in ("timeout_s", "finetune_dt_scale"):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
            object.__setattr__(self, name, value)
        object.__setattr__(self, "max_attempts", int(self.max_attempts))
        object.__setattr__(self, "graph_attempt", int(self.graph_attempt))


@dataclass(frozen=True, slots=True)
class EndEffectorGoal:
    """Simultaneous named EE poses; each request goal is one alternative bundle.

    All poses use the request's reference frame. Omitted EEs have no Cartesian
    target. Holding a hand in world space requires an explicit pose here.
    """

    poses: Mapping[str, Pose]

    def __post_init__(self) -> None:
        poses = dict(self.poses)
        if not poses or any(not isinstance(name, str) or not name or name != name.strip() for name in poses):
            raise ValueError("end effector goals require nonempty exact frame names")
        if any(not isinstance(pose, Pose) for pose in poses.values()):
            raise TypeError("end effector goals must contain Pose values")
        object.__setattr__(self, "poses", MappingProxyType(poses))


def resolve_pose_goals(
    goals: tuple[Pose | EndEffectorGoal, ...], default_frame: str | None, tool_frames: tuple[str, ...],
) -> tuple[Mapping[str, Pose], ...]:
    """Resolve numeric goals against a fixed model's admitted EE inventory."""
    resolved: list[Mapping[str, Pose]] = []
    for goal in goals:
        if isinstance(goal, EndEffectorGoal):
            poses = goal.poses
        elif default_frame is not None:
            poses = {default_frame: goal}
        else:
            raise ValueError("an unnamed pose requires a default end effector")
        if set(poses) - set(tool_frames):
            raise ValueError("goal contains an end effector outside the fixed robot model")
        if resolved and set(poses) != set(resolved[0]):
            raise ValueError("alternative goals must target the same end effectors")
        resolved.append(poses)
    return tuple(resolved)


def _validate_context(
    state: JointState,
    goals: tuple[Pose | EndEffectorGoal, ...],
    robot_root: RobotRootState | None,
) -> None:
    if not goals:
        raise ValueError("at least one goal pose is required")
    expected = state.frame_id
    poses = [pose for goal in goals for pose in (goal.poses.values() if isinstance(goal, EndEffectorGoal) else (goal,))]
    if any(not isinstance(pose, Pose) for pose in poses):
        raise TypeError("goals must contain Pose or EndEffectorGoal values")
    if any(pose.frame_id != expected for pose in poses):
        raise FrameMismatchError("state and goals must use the same frame")
    _validate_robot_root(state, robot_root)


def _validate_robot_root(
    state: JointState,
    robot_root: RobotRootState | None,
) -> None:
    if robot_root is None:
        return
    if robot_root.robot_id != state.robot_id:
        raise ValueError("robot root and joint state must belong to the same robot")
    if robot_root.frame_id != state.frame_id:
        raise FrameMismatchError("robot root and joint state must use the same frame")


@dataclass(frozen=True, slots=True)
class IkRequest:
    goals: tuple[Pose | EndEffectorGoal, ...]
    current_state: JointState
    retract_position: tuple[float, ...] | None = None
    collision_policy: CollisionPolicy = field(default_factory=CollisionPolicy)
    robot_root: RobotRootState | None = None

    def __post_init__(self) -> None:
        goals = tuple(self.goals)
        _validate_context(self.current_state, goals, self.robot_root)
        object.__setattr__(self, "goals", goals)
        if self.retract_position is not None:
            object.__setattr__(
                self,
                "retract_position",
                finite_tuple(
                    self.retract_position,
                    length=len(self.current_state.joint_names),
                    name="retract_position",
                ),
            )


@dataclass(frozen=True, slots=True)
class BatchIkRequest:
    goals: tuple[Pose | EndEffectorGoal, ...]
    current_state: JointState
    retract_position: tuple[float, ...] | None = None
    collision_policy: CollisionPolicy = field(default_factory=CollisionPolicy)
    robot_root: RobotRootState | None = None

    def __post_init__(self) -> None:
        validated = IkRequest(
            goals=self.goals,
            current_state=self.current_state,
            retract_position=self.retract_position,
            collision_policy=self.collision_policy,
            robot_root=self.robot_root,
        )
        object.__setattr__(self, "goals", validated.goals)
        object.__setattr__(self, "retract_position", validated.retract_position)


@dataclass(frozen=True, slots=True)
class FkRequest:
    state: JointState
    link_names: tuple[str, ...] = ()
    robot_root: RobotRootState | None = None
    collision_policy: CollisionPolicy = field(default_factory=CollisionPolicy)

    def __post_init__(self) -> None:
        names = tuple(str(name) for name in self.link_names)
        if any(not name for name in names) or len(names) != len(set(names)):
            raise ValueError("FK link names must be non-empty and unique")
        _validate_robot_root(self.state, self.robot_root)
        object.__setattr__(self, "link_names", names)


@dataclass(frozen=True, slots=True)
class ToolAxisHold:
    """A direction expressed in the controlled EE, preserved from start state."""

    axis: tuple[float, float, float]
    tolerance_rad: float = 0.01
    ee: str | None = field(default=None, kw_only=True)

    def __post_init__(self) -> None:
        if self.ee is not None and (not self.ee or self.ee != self.ee.strip()):
            raise ValueError("hold_axis.ee must be an exact frame name")
        axis = finite_tuple(self.axis, length=3, name="hold_axis.axis")
        norm = math.hypot(*axis)
        if norm == 0.0 or not math.isfinite(norm):
            raise ValueError("hold_axis.axis must have finite non-zero length")
        if isinstance(self.tolerance_rad, bool) or not 0.0 < self.tolerance_rad < math.pi:
            raise ValueError("hold_axis.tolerance_rad must be between zero and pi")
        object.__setattr__(self, "axis", tuple(v / norm for v in axis))


@dataclass(frozen=True, slots=True)
class PosePlanRequest:
    start_state: JointState
    goals: tuple[Pose | EndEffectorGoal, ...]
    options: MotionPlanOptions = field(default_factory=MotionPlanOptions)
    collision_policy: CollisionPolicy = field(default_factory=CollisionPolicy)
    robot_root: RobotRootState | None = None
    hold_axis: ToolAxisHold | None = None
    allow_boundary_collision: str = "none"

    def __post_init__(self) -> None:
        _validate_boundary_collision(self.allow_boundary_collision)
        if self.hold_axis is not None and not isinstance(self.hold_axis, ToolAxisHold):
            raise TypeError("hold_axis must be a ToolAxisHold")
        goals = tuple(self.goals)
        _validate_context(self.start_state, goals, self.robot_root)
        object.__setattr__(self, "goals", goals)


@dataclass(frozen=True, slots=True)
class PosturePlan:
    goals: tuple[JointState, ...]
    free_joints: tuple[str, ...]
    held_joints: tuple[str, ...]
    tolerance: float
    max_initial_penetration: float = 0.002
    contact_scope: str = "robot"

    def __post_init__(self) -> None:
        if not self.goals or len(self.goals) > 256:
            raise ValueError("posture requires 1..256 goals")
        if (
            isinstance(self.tolerance, bool)
            or not isinstance(self.tolerance, (int, float))
            or not math.isfinite(self.tolerance)
            or self.tolerance <= 0
        ):
            raise ValueError("posture tolerance must be positive and finite")
        if (
            isinstance(self.max_initial_penetration, bool)
            or not isinstance(self.max_initial_penetration, (int, float))
            or not math.isfinite(self.max_initial_penetration)
            or self.max_initial_penetration <= 0
        ):
            raise ValueError("max_initial_penetration must be positive and finite")
        if self.contact_scope not in {"robot", "attached_object"}:
            raise ValueError("contact_scope must be robot or attached_object")
        if len(set(self.free_joints)) != len(self.free_joints) or len(set(self.held_joints)) != len(self.held_joints):
            raise ValueError("posture free/held joints must be unique")
        names = self.goals[0].joint_names
        if any(g.joint_names != names for g in self.goals):
            raise ValueError("posture goal joint layouts must match")
        if set(self.free_joints) & set(self.held_joints) or (set(self.free_joints) | set(self.held_joints)) - set(
            names
        ):
            raise ValueError("posture free/held joints overlap or are unknown")


@dataclass(frozen=True, slots=True)
class JointPlanRequest:
    start_state: JointState
    goal_state: JointState
    options: MotionPlanOptions = field(default_factory=MotionPlanOptions)
    collision_policy: CollisionPolicy = field(default_factory=CollisionPolicy)
    robot_root: RobotRootState | None = None
    hold_axis: ToolAxisHold | None = None
    allow_boundary_collision: str = "none"

    posture: PosturePlan | None = None

    def __post_init__(self) -> None:
        _validate_boundary_collision(self.allow_boundary_collision)
        if self.hold_axis is not None and not isinstance(self.hold_axis, ToolAxisHold):
            raise TypeError("hold_axis must be a ToolAxisHold")
        if self.start_state.robot_id != self.goal_state.robot_id:
            raise ValueError("joint planning states must belong to the same robot")
        if self.start_state.frame_id != self.goal_state.frame_id:
            raise FrameMismatchError("joint planning states must use the same frame")
        if self.start_state.joint_names != self.goal_state.joint_names:
            raise ValueError("joint planning layouts must match")
        _validate_robot_root(self.start_state, self.robot_root)
        if self.posture is not None:
            if not isinstance(self.posture, PosturePlan):
                raise TypeError("posture must be PosturePlan")
            for candidate in self.posture.goals:
                if (
                    candidate.robot_id != self.start_state.robot_id
                    or candidate.frame_id != self.start_state.frame_id
                    or candidate.joint_names != self.start_state.joint_names
                ):
                    raise ValueError("posture goals must share the start robot, frame and joint layout")


def _validate_boundary_collision(value: str) -> None:
    if type(value) is not str or value not in {"none", "start", "end", "both"}:
        raise ValueError("allow_boundary_collision must be none, start, end, or both")


@dataclass(frozen=True, slots=True)
class JointTrajectory:
    frame_id: FrameId
    joint_names: tuple[str, ...]
    position: tuple[tuple[float, ...], ...]
    velocity: tuple[tuple[float, ...], ...] | None = None
    acceleration: tuple[tuple[float, ...], ...] | None = None
    jerk: tuple[tuple[float, ...], ...] | None = None
    dt: float | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.frame_id, FrameId):
            raise TypeError("trajectory frame_id must be a FrameId")
        names = tuple(str(name) for name in self.joint_names)
        if not names or len(names) != len(set(names)):
            raise ValueError("trajectory joint names must be non-empty and unique")
        position = tuple(
            finite_tuple(row, length=len(names), name="trajectory position")
            for row in self.position
        )
        if not position:
            raise ValueError("trajectory must contain at least one waypoint")
        object.__setattr__(self, "joint_names", names)
        object.__setattr__(self, "position", position)
        for field_name in ("velocity", "acceleration", "jerk"):
            values = getattr(self, field_name)
            if values is None:
                continue
            rows = tuple(
                finite_tuple(row, length=len(names), name=f"trajectory {field_name}")
                for row in values
            )
            if len(rows) != len(position):
                raise ValueError(f"trajectory {field_name} must align with position")
            object.__setattr__(self, field_name, rows)
        if self.dt is not None:
            dt = float(self.dt)
            if not math.isfinite(dt) or dt <= 0.0:
                raise ValueError("trajectory dt must be finite and positive")
            object.__setattr__(self, "dt", dt)


@dataclass(frozen=True, slots=True)
class IkSolution:
    joint_names: tuple[str, ...]
    position: tuple[float, ...]
    position_error: float | None = None
    rotation_error: float | None = None
    goal_index: int | None = None

    def __post_init__(self) -> None:
        names = tuple(str(name) for name in self.joint_names)
        position = finite_tuple(self.position, length=len(names), name="IK position")
        if not names or len(names) != len(set(names)):
            raise ValueError("IK joint names must be non-empty and unique")
        object.__setattr__(self, "joint_names", names)
        object.__setattr__(self, "position", position)


@dataclass(frozen=True, slots=True)
class IkResult:
    status: PlanStatus
    solution: IkSolution | None = None
    solve_time_s: float | None = None
    diagnostics: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        status = PlanStatus(self.status)
        if status is PlanStatus.SUCCESS and self.solution is None:
            raise ValueError("successful IK result requires a solution")
        object.__setattr__(self, "status", status)
        object.__setattr__(self, "diagnostics", MappingProxyType(dict(self.diagnostics)))

    @property
    def success(self) -> bool:
        return self.status is PlanStatus.SUCCESS


@dataclass(frozen=True, slots=True)
class BatchIkResult:
    results: tuple[IkResult, ...]

    def __post_init__(self) -> None:
        object.__setattr__(self, "results", tuple(self.results))


@dataclass(frozen=True, slots=True)
class FkResult:
    end_effector_pose: Pose
    link_poses: Mapping[str, Pose] = field(default_factory=dict)

    def __post_init__(self) -> None:
        links = dict(self.link_poses)
        if any(pose.frame_id != self.end_effector_pose.frame_id for pose in links.values()):
            raise FrameMismatchError("FK link poses must use the result frame")
        object.__setattr__(self, "link_poses", MappingProxyType(links))


@dataclass(frozen=True, slots=True)
class MotionPlanResult:
    status: PlanStatus
    trajectory: JointTrajectory | None = None
    selected_goal_index: int | None = None
    planning_time_s: float | None = None
    position_error: float | None = None
    rotation_error: float | None = None
    diagnostics: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        status = PlanStatus(self.status)
        if status is PlanStatus.SUCCESS and self.trajectory is None:
            raise ValueError("successful motion result requires a trajectory")
        object.__setattr__(self, "status", status)
        object.__setattr__(self, "diagnostics", MappingProxyType(dict(self.diagnostics)))

    @property
    def success(self) -> bool:
        return self.status is PlanStatus.SUCCESS


@dataclass(frozen=True, slots=True)
class ArmMpcStartRequest:
    waypoints: tuple[Pose, ...]
    current_state: JointState
    collision_policy: CollisionPolicy = field(default_factory=CollisionPolicy)
    use_motion_gen_seed: bool = False
    robot_root: RobotRootState | None = None

    def __post_init__(self) -> None:
        waypoints = tuple(self.waypoints)
        _validate_context(self.current_state, waypoints, self.robot_root)
        object.__setattr__(self, "waypoints", waypoints)


@dataclass(frozen=True, slots=True)
class ArmMpcStepRequest:
    current_state: JointState
    robot_root: RobotRootState | None = None

    def __post_init__(self) -> None:
        _validate_robot_root(self.current_state, self.robot_root)


@dataclass(frozen=True, slots=True)
class ArmMpcStepResult:
    feasible: bool
    command: JointCommand | None
    pose_error: float | None = None
    diagnostics: Mapping[str, Any] = field(default_factory=dict)
    command_dt: float | None = None
    command_sequence: tuple[JointCommand, ...] = ()

    def __post_init__(self) -> None:
        if self.feasible and self.command is None:
            raise ValueError("a feasible MPC step requires a command")
        if type(self.command_sequence) is not tuple or any(
            not isinstance(command, JointCommand) for command in self.command_sequence
        ):
            raise TypeError("MPC command_sequence must be an immutable tuple of JointCommand")
        if self.command_sequence and (not self.feasible or self.command_sequence[0] != self.command):
            raise ValueError("MPC command_sequence must start with its feasible next command")
        if self.command_dt is not None and (
            isinstance(self.command_dt, bool)
            or not math.isfinite(self.command_dt)
            or self.command_dt <= 0
        ):
            raise ValueError("MPC command_dt must be finite and positive")
        object.__setattr__(self, "diagnostics", MappingProxyType(dict(self.diagnostics)))
