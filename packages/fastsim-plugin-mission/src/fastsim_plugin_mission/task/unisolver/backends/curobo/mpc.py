from __future__ import annotations

import math
from typing import TYPE_CHECKING, Any

from fastsim_plugin_mission.task.unisolver.arm.types import (
    ArmMpcStartRequest,
    ArmMpcStepRequest,
    ArmMpcStepResult,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.bindings import CuroboBindings
from fastsim_plugin_mission.task.unisolver.core.errors import FrameMismatchError, SessionClosedError, StaleRevisionError
from fastsim_plugin_mission.task.unisolver.core.models import JointCommand, JointState, Pose, RobotRootState

if TYPE_CHECKING:
    from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import CuroboBackend


class CuroboArmMpcSession:
    """A called, robot-I/O-free cuRobo MPC waypoint session.

    This is the session used by articulated interactions such as opening a
    door. The caller decides when a waypoint is reached, invokes `advance`, and
    executes the returned joint command.
    """

    def __init__(
        self,
        backend: CuroboBackend,
        bindings: CuroboBindings,
        solver: Any,
        request: ArmMpcStartRequest,
    ) -> None:
        self._backend = backend
        self._bindings = bindings
        self._solver = solver
        self._waypoints = request.waypoints
        self._index = 0
        self._frame_id = request.current_state.frame_id
        self._robot_id = request.current_state.robot_id
        self._joint_names = request.current_state.joint_names
        self._policy = request.collision_policy
        self._world = backend.collision_world
        self._robot_root = backend._request_root(
            request.current_state, request.robot_root
        )
        self._use_motion_gen_seed = bool(request.use_motion_gen_seed)
        self._world_revision = -1 if self._world is None else self._world.revision
        self._root_revision = self._robot_root.revision
        self._state_revision = request.current_state.revision
        self._seed_pending = None
        self._closed = False
        self._v2 = bindings.scene_cls is not None
        self._goal_buffer: Any = None
        current = backend._joint_state(
            request.current_state,
            bindings,
            realtime=True,
            expected_names=backend.plannable_joint_names,
        )
        if self._v2:
            if request.use_motion_gen_seed:
                raise ValueError("cuRobo V2 MPC does not accept the V1 MotionGen seed contract")
            solver.setup(current)
            self._refresh_goal()
            return
        if self._use_motion_gen_seed:
            self._seed_pending = self._motion_seed(
                request.current_state,
                request.waypoints[0],
                self._robot_root,
            )
        goal_cls: Any = bindings.goal_cls
        goal = goal_cls(
            current_state=current,
            goal_pose=backend._pose(
                (request.waypoints[0],),
                bindings,
                self._robot_root,
                goalset=False,
            ),
        )
        self._goal_buffer = solver.setup_solve_single(goal, num_seeds=1)
        solver.update_goal(self._goal_buffer)

    @property
    def waypoints(self) -> tuple[Pose, ...]:
        return self._waypoints

    @property
    def current_waypoint_index(self) -> int:
        return self._index

    def advance(
        self,
        current_state: JointState,
        target_index: int | None = None,
        robot_root: RobotRootState | None = None,
    ) -> None:
        with self._backend._lock:
            self._validate_state(current_state)
            next_root = self._backend._request_root(
                current_state,
                robot_root or self._backend.robot_root_state or self._robot_root,
            )
            self._validate_root(next_root)
            next_index = self._index + 1 if target_index is None else int(target_index)
            if next_index < 0 or next_index >= len(self._waypoints):
                raise IndexError(
                    f"MPC waypoint index {next_index} is outside "
                    f"[0, {len(self._waypoints) - 1}]"
                )
            self._index = next_index
            if self._use_motion_gen_seed:
                self._seed_pending = self._motion_seed(
                    current_state,
                    self._waypoints[self._index],
                    next_root,
                )
            self._robot_root = next_root
            self._root_revision = next_root.revision
            self._refresh_goal()
            self._state_revision = current_state.revision

    def step(self, request: ArmMpcStepRequest) -> ArmMpcStepResult:
        with self._backend._lock:
            self._assert_open()
            self._validate_state(request.current_state)
            robot_root = self._backend._request_root(
                request.current_state,
                request.robot_root
                or self._backend.robot_root_state
                or self._robot_root,
            )
            self._validate_root(robot_root)
            world = self._backend.collision_world
            world_revision = -1 if world is None else world.revision
            if world_revision < self._world_revision:
                raise StaleRevisionError(
                    f"MPC world revision regressed from {self._world_revision} "
                    f"to {world_revision}"
                )
            self._backend._sync_world(
                "mpc",
                self._bindings,
                self._solver,
                world,
                robot_root,
                self._policy,
                radius_filter_root=self._backend._world_filter_root(
                    world,
                    robot_root,
                ),
            )
            if robot_root != self._robot_root:
                self._robot_root = robot_root
                self._root_revision = robot_root.revision
                self._refresh_goal()
            self._world_revision = world_revision
            self._world = world
            current = self._backend._joint_state(
                request.current_state,
                self._bindings,
                realtime=True,
                expected_names=self._backend.plannable_joint_names,
            )
            if self._v2:
                # Always solve against the supplied measured state. optimize_next_action
                # may reuse buffered commands before consuming a changed goal/state.
                result = self._solver.optimize_action_sequence(current)
                feasible_value = getattr(result, "success", None)
                if feasible_value is None:
                    raise RuntimeError("cuRobo V2 MPC omitted its feasibility result")
                feasible = bool(feasible_value.item())
                self._state_revision = request.current_state.revision
                if not feasible:
                    return ArmMpcStepResult(feasible=False, command=None)
                sequence = result.action_sequence
                if sequence is None or sequence.position.ndim != 3 or sequence.position.shape[:2] != (1, 4):
                    raise RuntimeError("cuRobo V2 MPC returned an invalid command window")
                dt = float(result.action_dt)
                if not math.isfinite(dt) or dt <= 0:
                    raise RuntimeError("cuRobo V2 MPC omitted a valid command timestep")
                commands = tuple(
                    JointCommand(
                        robot_id=self._robot_id, frame_id=self._frame_id, joint_names=self._joint_names,
                        position=_action_values(
                            sequence.position[:, index, :], sequence.joint_names, self._joint_names,
                        ),
                        velocity=(None if sequence.velocity is None else _action_values(
                            sequence.velocity[:, index, :], sequence.joint_names, self._joint_names,
                        )),
                    )
                    for index in range(sequence.position.shape[1])
                )
                return ArmMpcStepResult(
                    feasible=True, command=commands[0], command_dt=dt, command_sequence=commands,
                    diagnostics={"backend": "curobo_v2", "executed_prefix_commands": len(commands)},
                )
            kwargs = {"max_attempts": self._backend.config.mpc_step_max_attempts}
            if self._seed_pending is not None:
                kwargs["seed_traj"] = self._seed_pending
                self._seed_pending = None
            result = self._solver.step(current, **kwargs)
            feasible = _metric_bool(result, "feasible", default=True)
            pose_error = _metric_float(result, "pose_error")
            self._state_revision = request.current_state.revision
            if not feasible:
                return ArmMpcStepResult(
                    feasible=False,
                    command=None,
                    pose_error=pose_error,
                )
            action = result.js_action
            position = _action_values(
                action.position,
                getattr(action, "joint_names", None),
                self._joint_names,
            )
            velocity_value = getattr(action, "velocity", None)
            velocity = (
                None
                if velocity_value is None
                else _action_values(
                    velocity_value,
                    getattr(action, "joint_names", None),
                    self._joint_names,
                )
            )
            return ArmMpcStepResult(
                feasible=True,
                command=JointCommand(
                    robot_id=self._robot_id,
                    frame_id=self._frame_id,
                    joint_names=self._joint_names,
                    position=position,
                    velocity=velocity,
                ),
                pose_error=pose_error,
            )

    def close(self) -> None:
        with self._backend._lock:
            if self._closed:
                return
            self._closed = True
            self._goal_buffer = None
            self._seed_pending = None
            reset = getattr(self._solver, "reset", None)
            if callable(reset):
                reset()
            self._backend._release_mpc_session(self)

    def _validate_state(self, state: JointState) -> None:
        self._assert_open()
        if state.robot_id != self._robot_id:
            raise ValueError("MPC state belongs to another robot")
        if state.frame_id != self._frame_id:
            raise FrameMismatchError("MPC state changed planning frame")
        if state.joint_names != self._joint_names:
            raise ValueError("MPC state changed joint layout")
        if state.revision < self._state_revision:
            raise StaleRevisionError(
                f"MPC state revision regressed from {self._state_revision} "
                f"to {state.revision}"
            )

    def _validate_root(self, root: RobotRootState) -> None:
        if root.robot_id != self._robot_id:
            raise ValueError("MPC robot root belongs to another robot")
        if root.frame_id != self._frame_id:
            raise FrameMismatchError("MPC robot root changed planning frame")
        if root.revision < self._root_revision:
            raise StaleRevisionError(
                f"MPC robot root revision regressed from {self._root_revision} "
                f"to {root.revision}"
            )
        if root.revision == self._root_revision and root != self._robot_root:
            raise StaleRevisionError(
                f"MPC robot root revision {root.revision} has conflicting contents"
            )

    def _refresh_goal(self) -> None:
        if self._v2:
            goal = self._backend._goal_tool_pose(
                (self._waypoints[self._index],), self._bindings,
                self._robot_root, tuple(self._solver.tool_frames),
            )
            if not self._solver.update_goal_tool_poses(goal, run_ik=False):
                raise RuntimeError("cuRobo V2 MPC rejected the waypoint goal")
            return
        pose = self._backend._pose(
            (self._waypoints[self._index],),
            self._bindings,
            self._robot_root,
            goalset=False,
        )
        buffered = self._goal_buffer.goal_pose
        buffered.position.copy_(pose.position.view_as(buffered.position))
        buffered.quaternion.copy_(pose.quaternion.view_as(buffered.quaternion))
        self._solver.update_goal(self._goal_buffer)

    def _assert_open(self) -> None:
        if self._closed:
            raise SessionClosedError("cuRobo MPC session is closed")

    def _motion_seed(
        self,
        state: JointState,
        waypoint: Pose,
        robot_root: RobotRootState,
    ) -> Any:
        result = self._backend.plan_to_pose(
            PosePlanRequest(
                start_state=state,
                goals=(waypoint,),
                collision_policy=self._policy,
                robot_root=robot_root,
            )
        )
        if not result.success or result.trajectory is None:
            raise RuntimeError(
                "MotionGen could not seed the MPC session: "
                f"{result.status.value} {dict(result.diagnostics)}"
            )
        trajectory = result.trajectory
        torch = self._bindings.torch
        position = torch.as_tensor(
            trajectory.position,
            device=self._backend.config.device,
            dtype=torch.float32,
        )
        velocity = (
            torch.zeros_like(position)
            if trajectory.velocity is None
            else torch.as_tensor(
                trajectory.velocity,
                device=self._backend.config.device,
                dtype=torch.float32,
            )
        )
        zeros = torch.zeros_like(position)
        return self._bindings.joint_state_cls(
            position=position,
            velocity=velocity,
            acceleration=zeros,
            jerk=zeros,
            joint_names=list(trajectory.joint_names),
        )


def _metric_bool(result: Any, name: str, *, default: bool) -> bool:
    metrics = getattr(result, "metrics", None)
    value = getattr(metrics, name, None)
    if value is None:
        return default
    if hasattr(value, "item"):
        value = value.item()
    return bool(value)


def _metric_float(result: Any, name: str) -> float | None:
    metrics = getattr(result, "metrics", None)
    value = getattr(metrics, name, None)
    if value is None:
        return None
    if hasattr(value, "item"):
        value = value.item()
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def _action_values(
    values: Any,
    action_joint_names: list[str] | tuple[str, ...] | None,
    requested_joint_names: tuple[str, ...],
) -> tuple[float, ...]:
    if hasattr(values, "detach"):
        values = values.detach()
    if hasattr(values, "cpu"):
        values = values.cpu()
    if hasattr(values, "tolist"):
        values = values.tolist()
    while isinstance(values, list) and len(values) == 1 and isinstance(values[0], list):
        values = values[0]
    raw = tuple(float(value) for value in values)
    if action_joint_names:
        names = tuple(str(name) for name in action_joint_names)
        missing = [name for name in requested_joint_names if name not in names]
        if missing:
            raise RuntimeError(
                f"cuRobo MPC action is missing requested joints: {missing}"
            )
        return tuple(raw[names.index(name)] for name in requested_joint_names)
    if len(raw) != len(requested_joint_names):
        raise RuntimeError(
            "cuRobo MPC action has no joint names and its dimension does not "
            "match the requested command layout"
        )
    return raw
