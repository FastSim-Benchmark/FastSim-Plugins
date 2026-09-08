from __future__ import annotations

import math
from dataclasses import FrozenInstanceError
from pathlib import Path

import numpy as np
import pytest
import yaml
from fastsim_plugin_mission_test_support.analytic_lula import analytic_lula_bindings

from fastsim_plugin_mission.task.unisolver.arm import (
    ArmKinematics,
    BatchIkRequest,
    FkRequest,
    IkRequest,
    JointPlanRequest,
    PlanStatus,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.backends.lula import LulaBackend, LulaConfig
from fastsim_plugin_mission.task.unisolver.backends.lula.bindings import LulaBindings
from fastsim_plugin_mission.task.unisolver.core import Capability, FrameId, JointState, Pose, RobotRootState

VIRTUAL_ASSET_ROOT = Path(__file__).parents[2] / "assets" / "lula" / "planar_2r"


def test_generated_lula_description_exists_for_both_constructors_and_is_removed():
    seen = []

    class ReadingSolver(FakeLulaSolver):
        def __init__(self, **kwargs):
            path = Path(kwargs["robot_description_path"])
            seen.append((path, yaml.safe_load(path.read_text())))
            super().__init__(**kwargs)

    class ReadingTrajectory(FakeTaskSpaceTrajectoryGenerator):
        def __init__(self, **kwargs):
            path = Path(kwargs["robot_description_path"])
            seen.append((path, yaml.safe_load(path.read_text())))
            super().__init__(**kwargs)

    from dataclasses import replace

    bindings = replace(fake_bindings(), kinematics_solver_cls=ReadingSolver,
                       task_space_trajectory_generator_cls=ReadingTrajectory)
    description = {"cspace": ["joint_a", "joint_b"], "api_version": 1.0}
    backend = LulaBackend(LulaConfig(None, "robot.urdf", "tool", robot_description=description),
                          bindings_loader=lambda: bindings)
    assert [item[1] for item in seen] == [description, description]
    assert all(not path.exists() for path, _ in seen)
    backend.close()


def test_generated_profile_reference_pose_is_converted_to_native_urdf_root():
    backend = LulaBackend(
        LulaConfig(None, "robot.urdf", "tool", robot_root_frame="base",
                   robot_description={"cspace": ["joint_a", "joint_b"]}),
        bindings_loader=fake_bindings,
    )
    # This fake reports model -> base = (2, 1, 5). The caller observes
    # world -> base = (4, 1, 5), so the native model belongs at (2, 0, 0).
    backend._set_robot_root(RobotRootState("robot", Pose(FrameId.world(), (4, 1, 5), (1, 0, 0, 0))))
    assert backend._solver.base_position == pytest.approx([2, 0, 0])
    backend.close()


class FakeLulaSolver:
    def __init__(
        self,
        *,
        robot_description_path: str,
        urdf_path: str,
        meters_per_stage_unit: float,
    ) -> None:
        self.robot_description_path = robot_description_path
        self.urdf_path = urdf_path
        self.meters_per_stage_unit = meters_per_stage_unit
        self.base_position = np.zeros(3)
        self.base_quaternion = np.asarray((1.0, 0.0, 0.0, 0.0))
        self.default_seeds = np.empty((0, 2))
        self.ik_calls: list[dict[str, object]] = []
        self.fk_calls: list[tuple[str, tuple[float, ...]]] = []

    def get_joint_names(self) -> list[str]:
        return ["joint_a", "joint_b"]

    def get_all_frame_names(self) -> list[str]:
        return ["base", "wrist", "tool"]

    def set_robot_base_pose(
        self,
        position: np.ndarray,
        quaternion: np.ndarray,
    ) -> None:
        self.base_position = position
        self.base_quaternion = quaternion

    def set_default_cspace_seeds(self, seeds: np.ndarray) -> None:
        self.default_seeds = seeds

    def compute_inverse_kinematics(self, **kwargs: object) -> tuple[np.ndarray, bool]:
        self.ik_calls.append(kwargs)
        target = kwargs["target_position"]
        assert isinstance(target, np.ndarray)
        return np.asarray((0.2, 0.3)), bool(target[0] >= 4.0)

    def compute_forward_kinematics(
        self,
        frame_name: str,
        joint_positions: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        self.fk_calls.append((frame_name, tuple(joint_positions)))
        x = 4.0 if frame_name == "tool" else 2.0
        return np.asarray((x, 1.0, 5.0)), np.eye(3)


class FakeTaskSpaceTrajectoryGenerator:
    def __init__(
        self,
        *,
        robot_description_path: str,
        urdf_path: str,
        meters_per_stage_unit: float,
    ) -> None:
        self.robot_description_path = robot_description_path
        self.urdf_path = urdf_path
        self.meters_per_stage_unit = meters_per_stage_unit
        self.velocity_limits: np.ndarray | None = None
        self.acceleration_limits: np.ndarray | None = None
        self.jerk_limits: np.ndarray | None = None
        self.solver_params: dict[str, float] = {}

    def get_active_joints(self) -> list[str]:
        return ["joint_a", "joint_b"]

    def set_c_space_velocity_limits(self, values: np.ndarray) -> None:
        self.velocity_limits = values

    def set_c_space_acceleration_limits(self, values: np.ndarray) -> None:
        self.acceleration_limits = values

    def set_c_space_jerk_limits(self, values: np.ndarray) -> None:
        self.jerk_limits = values

    def set_c_space_trajectory_generator_solver_param(
        self,
        name: str,
        value: float,
    ) -> None:
        self.solver_params[name] = value

    def compute_task_space_trajectory_from_path_spec(
        self,
        path: object,
        _frame_name: str,
    ) -> FakeNativeTrajectory:
        assert isinstance(path, tuple)
        return FakeNativeTrajectory(np.asarray(path[0], dtype=np.float64))


class FakeNativeTrajectory:
    start_time = 0.0
    end_time = 0.2

    def __init__(self, position: np.ndarray) -> None:
        self._position = position

    def get_joint_targets(self, _time: float) -> tuple[np.ndarray, np.ndarray]:
        return self._position.copy(), np.zeros_like(self._position)


def fake_bindings() -> LulaBindings:
    return LulaBindings(
        numpy=np,
        kinematics_solver_cls=FakeLulaSolver,
        task_space_trajectory_generator_cls=FakeTaskSpaceTrajectoryGenerator,
        build_composite_task_space_path=lambda start, positions, orientations: (
            start,
            positions,
            orientations,
        ),
        rot_matrices_to_quats=lambda _rotation: np.asarray((1.0, 0.0, 0.0, 0.0)),
    )


def make_backend() -> LulaBackend:
    return LulaBackend(
        LulaConfig(
            robot_description_path="robot_description.yaml",
            urdf_path="robot.urdf",
            end_effector_frame="tool",
            meters_per_stage_unit=0.1,
            position_tolerance=0.002,
            orientation_tolerance=0.03,
            cspace_velocity_limits=(0.5, 0.4),
            cspace_acceleration_limits=(1.0, 0.8),
            cspace_jerk_limits=(4.0, 3.0),
        ),
        bindings_loader=fake_bindings,
    )


def make_state(*, missing_joint: bool = False) -> JointState:
    names = ("extra", "joint_a") if missing_joint else ("extra", "joint_b", "joint_a")
    position = (9.0, 0.0) if missing_joint else (9.0, 0.1, 0.0)
    return JointState(
        robot_id="robot",
        frame_id=FrameId.world(),
        joint_names=names,
        position=position,
        revision=3,
    )


def make_analytic_backend() -> LulaBackend:
    return LulaBackend(
        LulaConfig(
            robot_description_path=VIRTUAL_ASSET_ROOT / "robot_description.yaml",
            urdf_path=VIRTUAL_ASSET_ROOT / "robot.urdf",
            end_effector_frame="tool",
            meters_per_stage_unit=0.01,
            position_tolerance=1.0e-6,
            orientation_tolerance=1.0e-6,
        ),
        bindings_loader=analytic_lula_bindings,
    )


def make_planar_state(q1: float, q2: float, *, revision: int = 11) -> JointState:
    return JointState(
        robot_id="planar-arm",
        frame_id=FrameId.planning("planar-arm", revision, "analytic-lula-test"),
        joint_names=("passive_joint", "joint_b", "joint_a"),
        position=(17.0, q2, q1),
        revision=revision,
    )


def make_planar_root(state: JointState) -> RobotRootState:
    half_yaw = math.pi / 4.0
    return RobotRootState(
        state.robot_id,
        Pose(
            state.frame_id,
            (1.25, -0.75, 0.2),
            (math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw)),
        ),
        revision=state.revision,
    )


def planar_truth(state: JointState, root: RobotRootState) -> Pose:
    positions = dict(zip(state.joint_names, state.position, strict=False))
    q1 = positions["joint_a"]
    q2 = positions["joint_b"]
    local_x = 0.4 * math.cos(q1) + 0.3 * math.cos(q1 + q2)
    local_y = 0.4 * math.sin(q1) + 0.3 * math.sin(q1 + q2)
    world_yaw = math.pi / 2.0 + q1 + q2
    return Pose(
        state.frame_id,
        (
            root.pose.position[0] - local_y,
            root.pose.position[1] + local_x,
            root.pose.position[2],
        ),
        (math.cos(world_yaw / 2.0), 0.0, 0.0, math.sin(world_yaw / 2.0)),
    )


def test_lula_config_is_frozen_and_backend_advertises_task_space_motion() -> None:
    backend = make_backend()

    assert isinstance(backend, ArmKinematics)
    assert backend.supports(Capability.ARM_IK)
    assert backend.supports(Capability.ARM_FK)
    assert backend.supports(Capability.ARM_MOTION_PLANNING)
    assert not backend.supports(Capability.WORLD_COLLISION_CONTROL)
    assert backend.joint_names == ("joint_a", "joint_b")
    assert backend.frame_names == ("base", "wrist", "tool")
    with pytest.raises(FrozenInstanceError):
        backend.config.end_effector_frame = "wrist"  # type: ignore[misc]


def test_lula_task_space_generator_is_configured_sampled_and_verified() -> None:
    backend = make_backend()
    state = make_state()
    goal = Pose(
        state.frame_id,
        (0.4, 0.1, 0.5),
        (1.0, 0.0, 0.0, 0.0),
    )

    result = backend.plan_to_pose(PosePlanRequest(start_state=state, goals=(goal,)))

    assert result.status is PlanStatus.SUCCESS
    assert result.selected_goal_index == 0
    assert result.trajectory is not None
    assert result.trajectory.joint_names == ("joint_a", "joint_b")
    assert result.trajectory.position[0] == pytest.approx((0.0, 0.1))
    assert result.trajectory.position[-1] == pytest.approx((0.0, 0.1))
    assert result.trajectory.velocity is not None
    assert result.trajectory.velocity[0] == pytest.approx((0.0, 0.0))
    assert result.trajectory.velocity[-1] == pytest.approx((0.0, 0.0))
    assert result.trajectory.dt == pytest.approx(1.0 / 60.0)
    assert len(result.trajectory.position) == 13
    assert result.position_error == pytest.approx(0.0)
    assert result.rotation_error == pytest.approx(0.0)
    assert result.diagnostics["generator"] == "LulaTaskSpaceTrajectoryGenerator"
    assert result.diagnostics["collision_checked"] is False
    native = backend._trajectory_generator
    assert native.velocity_limits.tolist() == pytest.approx([0.5, 0.4])
    assert native.acceleration_limits.tolist() == pytest.approx([1.0, 0.8])
    assert native.jerk_limits.tolist() == pytest.approx([4.0, 3.0])
    assert native.solver_params == {"min_time_span": pytest.approx(0.05)}


def test_lula_rejects_a_native_trajectory_faster_than_its_command_period(
    monkeypatch,
) -> None:
    backend = make_backend()
    state = make_state()
    monkeypatch.setattr(FakeNativeTrajectory, "end_time", 0.01)

    result = backend.plan_to_pose(
        PosePlanRequest(
            start_state=state,
            goals=(
                Pose(
                    state.frame_id,
                    (0.4, 0.1, 0.5),
                    (1.0, 0.0, 0.0, 0.0),
                ),
            ),
        )
    )

    assert result.status is PlanStatus.INFEASIBLE
    assert result.trajectory is None


def test_lula_rejects_joint_planning_without_falling_back_to_interpolation() -> None:
    backend = make_backend()
    state = make_state()

    result = backend.plan_to_joints(
        JointPlanRequest(start_state=state, goal_state=state)
    )

    assert result.status is PlanStatus.ERROR
    assert "PosePlanRequest only" in result.diagnostics["backend_error"]
    assert result.diagnostics["collision_checked"] is False


def test_lula_ik_aligns_joints_uses_world_root_and_converts_stage_units() -> None:
    backend = make_backend()
    state = make_state()
    root = RobotRootState(
        "robot",
        Pose(FrameId.world(), (1.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        revision=3,
    )
    goals = (
        Pose(FrameId.world(), (0.3, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0)),
        Pose(FrameId.world(), (0.4, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0)),
    )

    result = backend.solve_ik(
        IkRequest(
            goals=goals,
            current_state=state,
            retract_position=(8.0, 0.6, 0.5),
            robot_root=root,
        )
    )

    assert result.status is PlanStatus.SUCCESS
    assert result.solution is not None
    assert result.solution.joint_names == ("joint_a", "joint_b")
    assert result.solution.position == pytest.approx((0.2, 0.3))
    assert result.solution.goal_index == 1
    assert result.diagnostics["attempted_goals"] == 2
    native = backend._solver
    assert native.base_position == pytest.approx((10.0, 0.0, 0.0))
    assert native.default_seeds[0].tolist() == pytest.approx([0.5, 0.6])
    assert native.ik_calls[0]["warm_start"].tolist() == pytest.approx([0.0, 0.1])
    assert native.ik_calls[1]["target_position"].tolist() == pytest.approx(
        [4.0, 1.0, 5.0]
    )
    assert native.ik_calls[1]["position_tolerance"] == pytest.approx(0.02)
    assert native.ik_calls[1]["orientation_tolerance"] == pytest.approx(0.03)


def test_lula_batch_ik_and_infeasible_results_are_explicit() -> None:
    backend = make_backend()
    state = make_state()
    request = BatchIkRequest(
        goals=(
            Pose(FrameId.world(), (0.2, 0.0, 0.5), (1.0, 0.0, 0.0, 0.0)),
            Pose(FrameId.world(), (0.5, 0.0, 0.5), (1.0, 0.0, 0.0, 0.0)),
        ),
        current_state=state,
    )

    result = backend.solve_batch_ik(request)

    assert tuple(item.status for item in result.results) == (
        PlanStatus.INFEASIBLE,
        PlanStatus.SUCCESS,
    )
    assert result.results[0].solution is None
    assert result.results[1].solution is not None
    assert result.results[1].solution.goal_index == 1


def test_lula_ik_reports_missing_active_joints_and_closed_backend() -> None:
    backend = make_backend()
    state = make_state(missing_joint=True)
    goal = Pose(FrameId.world(), (0.4, 0.0, 0.5), (1.0, 0.0, 0.0, 0.0))

    missing = backend.solve_ik(IkRequest((goal,), state))
    assert missing.status is PlanStatus.ERROR
    assert "missing Lula active joints" in missing.diagnostics["backend_error"]

    backend.close()
    backend.close()
    closed = backend.solve_ik(IkRequest((goal,), state))
    assert closed.status is PlanStatus.ERROR
    assert closed.diagnostics["backend_error"] == "Lula backend is closed"


def test_lula_fk_returns_requested_frames_in_canonical_metres_and_wxyz() -> None:
    backend = make_backend()
    state = make_state()

    result = backend.solve_fk(FkRequest(state=state, link_names=("wrist",)))

    assert result.end_effector_pose.position == pytest.approx((0.4, 0.1, 0.5))
    assert result.end_effector_pose.quaternion == pytest.approx((1.0, 0.0, 0.0, 0.0))
    assert result.link_poses["wrist"].position == pytest.approx((0.2, 0.1, 0.5))
    assert backend._solver.fk_calls == [
        ("tool", (0.0, 0.1)),
        ("wrist", (0.0, 0.1)),
    ]


@pytest.mark.parametrize(
    ("q1", "q2"),
    (
        (0.0, 0.0),
        (math.pi / 2.0, 0.0),
        (-0.7, 1.1),
        (1.2, -1.4),
    ),
)
def test_virtual_asset_fk_matches_analytic_truth_with_root_and_units(
    q1: float,
    q2: float,
) -> None:
    backend = make_analytic_backend()
    state = make_planar_state(q1, q2)
    root = make_planar_root(state)

    result = backend.solve_fk(
        FkRequest(state=state, link_names=("link_2",), robot_root=root)
    )
    expected = planar_truth(state, root)

    assert result.end_effector_pose.position == pytest.approx(
        expected.position, abs=1.0e-12
    )
    assert result.end_effector_pose.quaternion == pytest.approx(
        expected.quaternion, abs=1.0e-12
    )
    assert result.end_effector_pose.frame_id == state.frame_id
    assert result.link_poses["link_2"].frame_id == state.frame_id


@pytest.mark.parametrize(
    ("q1", "q2"),
    ((0.2, 0.7), (-0.9, 1.2), (1.0, -1.4), (0.0, math.pi - 0.01)),
)
def test_virtual_asset_ik_reaches_independent_fk_truth(
    q1: float,
    q2: float,
) -> None:
    backend = make_analytic_backend()
    target_state = make_planar_state(q1, q2)
    root = make_planar_root(target_state)
    target = planar_truth(target_state, root)
    warm_state = make_planar_state(q1 + 0.03, q2 - 0.03)

    result = backend.solve_ik(
        IkRequest(goals=(target,), current_state=warm_state, robot_root=root)
    )

    assert result.status is PlanStatus.SUCCESS
    assert result.solution is not None
    solved_state = JointState(
        robot_id=target_state.robot_id,
        frame_id=target_state.frame_id,
        joint_names=result.solution.joint_names,
        position=result.solution.position,
        revision=target_state.revision,
    )
    achieved = backend.solve_fk(FkRequest(solved_state, robot_root=root))
    assert achieved.end_effector_pose.position == pytest.approx(
        target.position, abs=1.0e-10
    )


def test_virtual_asset_ik_skips_unreachable_goal_and_reports_selected_goal() -> None:
    backend = make_analytic_backend()
    state = make_planar_state(0.4, 0.8)
    root = make_planar_root(state)
    reachable = planar_truth(state, root)
    unreachable = Pose(
        state.frame_id,
        (root.pose.position[0], root.pose.position[1] + 0.71, root.pose.position[2]),
        reachable.quaternion,
    )

    result = backend.solve_ik(
        IkRequest(
            goals=(unreachable, reachable),
            current_state=state,
            robot_root=root,
        )
    )

    assert result.status is PlanStatus.SUCCESS
    assert result.solution is not None
    assert result.solution.goal_index == 1
    assert result.diagnostics["attempted_goals"] == 2


def test_virtual_asset_batch_ik_preserves_order_and_isolates_failures() -> None:
    backend = make_analytic_backend()
    state = make_planar_state(0.15, 0.6)
    root = make_planar_root(state)
    first = planar_truth(make_planar_state(0.3, 0.9), root)
    third = planar_truth(make_planar_state(-0.8, -0.5), root)
    unreachable = Pose(
        state.frame_id,
        (root.pose.position[0] + 0.8, root.pose.position[1], root.pose.position[2]),
        (1.0, 0.0, 0.0, 0.0),
    )

    result = backend.solve_batch_ik(
        BatchIkRequest(
            goals=(first, unreachable, third),
            current_state=state,
            robot_root=root,
        )
    )

    assert tuple(item.status for item in result.results) == (
        PlanStatus.SUCCESS,
        PlanStatus.INFEASIBLE,
        PlanStatus.SUCCESS,
    )
    assert result.results[1].solution is None
    for expected_index, target in ((0, first), (2, third)):
        solution = result.results[expected_index].solution
        assert solution is not None
        assert solution.goal_index == expected_index
        solved_state = JointState(
            robot_id=state.robot_id,
            frame_id=state.frame_id,
            joint_names=solution.joint_names,
            position=solution.position,
            revision=state.revision,
        )
        achieved = backend.solve_fk(FkRequest(solved_state, robot_root=root))
        assert achieved.end_effector_pose.position == pytest.approx(
            target.position, abs=1.0e-10
        )
