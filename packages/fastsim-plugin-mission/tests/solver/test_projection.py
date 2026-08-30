from __future__ import annotations

import math
from dataclasses import replace

import pytest

from fastsim_plugin_mission.task.ports.kinematics import (
    PhysicalJointKind,
    PhysicalJointLimits,
    PhysicalJointModel,
    PhysicalJointPeriodicity,
    PhysicalJointPositionReporting,
    PhysicalJointRange,
    PhysicalJointState,
    PhysicalLinkPose,
    PhysicalModelToken,
    PhysicalRobotModel,
    PhysicalRobotSnapshot,
    PhysicalRobotState,
)
from fastsim_plugin_mission.task.result import Err, Ok
from fastsim_plugin_mission.task.solver.projection import (
    CarrierMode,
    PeriodicJointLift,
    PeriodicTurnIntent,
    ProjectionCapabilities,
    ProjectionDefinition,
    ProjectionErrorCode,
    ProjectionKind,
    SolverJointTrajectory,
    compile_projection,
    project_robot_state,
    restore_trajectory,
)
from fastsim_plugin_mission.task.unisolver.core.frames import WORLD_FRAME
from fastsim_plugin_mission.task.unisolver.core.models import Pose, Transform

_BOUNDED = PhysicalJointPeriodicity(
    range=PhysicalJointRange.BOUNDED,
    period=None,
    reported_as=PhysicalJointPositionReporting.UNBOUNDED,
)
_IDENTITY_TRANSFORM = Transform()


def _limits(lower: float, upper: float) -> PhysicalJointLimits:
    return PhysicalJointLimits(
        lower_position=lower,
        upper_position=upper,
        max_velocity=10.0,
        max_acceleration=20.0,
        max_jerk=100.0,
    )


def _joint(
    joint_id: str,
    parent: str,
    child: str,
    kind: PhysicalJointKind,
    axis: tuple[float, float, float] | None,
    *,
    periodicity: PhysicalJointPeriodicity = _BOUNDED,
    limits: PhysicalJointLimits | None = None,
    parent_from_joint: Transform = _IDENTITY_TRANSFORM,
) -> PhysicalJointModel:
    return PhysicalJointModel(
        joint_id=joint_id,
        parent_link=parent,
        child_link=child,
        kind=kind,
        axis=axis,
        parent_from_joint=parent_from_joint,
        limits=limits,
        neutral_position=0.0,
        periodicity=periodicity,
    )


def _mobile_model(
    *,
    yaw_reporting: PhysicalJointPositionReporting = (
        PhysicalJointPositionReporting.UNBOUNDED
    ),
) -> PhysicalRobotModel:
    yaw_periodicity = PhysicalJointPeriodicity(
        range=PhysicalJointRange.CONTINUOUS,
        period=2.0 * math.pi,
        reported_as=yaw_reporting,
    )
    return PhysicalRobotModel(
        token=PhysicalModelToken("mobile", 3, "a" * 64),
        native_root_link="native_root",
        links=(
            "native_root",
            "x_link",
            "y_link",
            "yaw_link",
            "base_link",
            "tool_link",
        ),
        joints=(
            _joint(
                "carrier_x",
                "native_root",
                "x_link",
                PhysicalJointKind.PRISMATIC,
                (1.0, 0.0, 0.0),
                limits=_limits(-20.0, 20.0),
            ),
            _joint(
                "carrier_y",
                "x_link",
                "y_link",
                PhysicalJointKind.PRISMATIC,
                (0.0, 1.0, 0.0),
                limits=_limits(-20.0, 20.0),
            ),
            _joint(
                "carrier_yaw",
                "y_link",
                "yaw_link",
                PhysicalJointKind.REVOLUTE,
                (0.0, 0.0, 1.0),
                periodicity=yaw_periodicity,
                limits=PhysicalJointLimits(
                    lower_position=None,
                    upper_position=None,
                    max_velocity=10.0,
                    max_acceleration=20.0,
                    max_jerk=100.0,
                ),
            ),
            _joint(
                "yaw_to_base",
                "yaw_link",
                "base_link",
                PhysicalJointKind.FIXED,
                None,
                limits=None,
                parent_from_joint=Transform(position=(0.0, 0.0, 0.5)),
            ),
            _joint(
                "arm_joint",
                "base_link",
                "tool_link",
                PhysicalJointKind.REVOLUTE,
                (0.0, 0.0, 1.0),
                limits=_limits(-2.0, 2.0),
            ),
        ),
    )


def _yaw_quaternion(yaw: float) -> tuple[float, float, float, float]:
    return (math.cos(0.5 * yaw), 0.0, 0.0, math.sin(0.5 * yaw))


def _snapshot(
    model: PhysicalRobotModel,
    *,
    x: float = 1.0,
    y: float = 2.0,
    yaw: float = 3.13,
    revision: int | str = "world-7",
    state_revision: int | str | None = None,
) -> PhysicalRobotSnapshot:
    resolved_state_revision = revision if state_revision is None else state_revision
    state = PhysicalRobotState(
        robot_instance_id="robot-1",
        model_token=model.token,
        state_revision=resolved_state_revision,
        controller_epoch="controller-2",
        native_root_world_pose=Pose(
            WORLD_FRAME,
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0),
        ),
        joints=(
            PhysicalJointState("carrier_x", x, 0.0, 0.0),
            PhysicalJointState("carrier_y", y, 0.0, 0.0),
            PhysicalJointState("carrier_yaw", yaw, 0.0, 0.0),
            PhysicalJointState("arm_joint", 0.25, 0.0, 0.0),
        ),
        link_world_poses=(
            PhysicalLinkPose(
                "base_link",
                Pose(WORLD_FRAME, (x, y, 0.5), _yaw_quaternion(yaw)),
            ),
        ),
    )
    return PhysicalRobotSnapshot(
        observation_id="observation-11",
        generation=4,
        world_revision=revision,
        simulation_epoch="simulation-3",
        timestamp_s=12.5,
        robots=(state,),
    )


def _compile_frozen(
    model: PhysicalRobotModel,
    layout: tuple[str, ...] = ("arm_joint",),
):
    result = compile_projection(
        ProjectionDefinition("base_link", CarrierMode.FROZEN),
        model,
        layout,
    )
    assert isinstance(result, Ok)
    return result.value


def _compile_planned(model: PhysicalRobotModel):
    result = compile_projection(
        ProjectionDefinition("base_link", CarrierMode.PLANNED),
        model,
        ("carrier_x", "carrier_y", "carrier_yaw", "arm_joint"),
    )
    assert isinstance(result, Ok)
    return result.value


def test_compile_infers_identity_and_se2_without_joint_name_rules() -> None:
    model = _mobile_model()
    identity = compile_projection(
        ProjectionDefinition("native_root", CarrierMode.FROZEN),
        model,
        ("arm_joint",),
    )
    se2 = compile_projection(
        ProjectionDefinition("base_link", CarrierMode.FROZEN),
        model,
        ("arm_joint",),
    )

    assert isinstance(identity, Ok)
    assert identity.value.kind is ProjectionKind.IDENTITY
    assert identity.value.carrier_joint_ids == ()
    assert isinstance(se2, Ok)
    assert se2.value.kind is ProjectionKind.PLANAR_SE2
    assert se2.value.carrier_joint_ids == (
        "carrier_x",
        "carrier_y",
        "carrier_yaw",
    )


def test_compile_treats_fixed_only_reference_path_as_rigid_identity() -> None:
    model = _mobile_model()
    fixed_model = replace(
        model,
        links=(*model.links, "fixed_reference"),
        joints=(
            *model.joints,
            _joint(
                "root_to_fixed_reference",
                "native_root",
                "fixed_reference",
                PhysicalJointKind.FIXED,
                None,
                limits=None,
                parent_from_joint=Transform(position=(0.2, 0.0, 0.0)),
            ),
        ),
    )

    result = compile_projection(
        ProjectionDefinition("fixed_reference", CarrierMode.FROZEN),
        fixed_model,
        ("arm_joint",),
    )

    assert isinstance(result, Ok)
    assert result.value.kind is ProjectionKind.IDENTITY
    assert result.value.carrier_joint_ids == ()
    assert result.value.carrier_joint_path == ("root_to_fixed_reference",)


def test_compile_rejects_partial_carrier_layout_and_nonplanar_path() -> None:
    model = _mobile_model()
    partial = compile_projection(
        ProjectionDefinition("base_link", CarrierMode.FROZEN),
        model,
        ("carrier_x", "arm_joint"),
    )
    bad_yaw = replace(
        model,
        joints=tuple(
            replace(joint, axis=(1.0, 0.0, 0.0))
            if joint.joint_id == "carrier_yaw"
            else joint
            for joint in model.joints
        ),
    )
    nonplanar = compile_projection(
        ProjectionDefinition("base_link", CarrierMode.FROZEN),
        bad_yaw,
        ("arm_joint",),
    )

    assert isinstance(partial, Err)
    assert partial.error.code is ProjectionErrorCode.INVALID_SOLVER_LAYOUT
    assert isinstance(nonplanar, Err)
    assert nonplanar.error.code is ProjectionErrorCode.UNSUPPORTED_CARRIER_TOPOLOGY


def test_frozen_projection_rebases_root_and_restores_captured_carrier() -> None:
    model = _mobile_model()
    spec = _compile_frozen(model)
    projected = project_robot_state(
        "request-1",
        _snapshot(model),
        "robot-1",
        spec,
    )
    assert isinstance(projected, Ok)
    envelope = projected.value
    assert envelope.planning_state.joints.joint_names == ("arm_joint",)
    assert envelope.planning_state.joints.position == (0.25,)
    assert envelope.planning_state.root_world_pose.position == pytest.approx(
        (1.0, 2.0, 0.0)
    )

    restored = restore_trajectory(
        spec,
        SolverJointTrajectory(
            request_id="request-1",
            solver_input_digest=envelope.context.solver_input_digest,
            joint_names=("arm_joint",),
            position=((0.25,), (0.30,)),
            velocity=((0.0,), (0.5,)),
            acceleration=((0.0,), (0.0,)),
            jerk=((0.0,), (0.0,)),
            dt=0.1,
        ),
        envelope.context,
    )

    assert isinstance(restored, Ok)
    assert restored.value.joint_names == (
        "carrier_x",
        "carrier_y",
        "carrier_yaw",
        "arm_joint",
    )
    assert restored.value.position[0] == pytest.approx((1.0, 2.0, 3.13, 0.25))
    assert restored.value.position[1] == pytest.approx((1.0, 2.0, 3.13, 0.30))
    assert restored.value.velocity is not None
    assert restored.value.velocity[0] == pytest.approx((0.0, 0.0, 0.0, 0.0))
    assert restored.value.velocity[1] == pytest.approx((0.0, 0.0, 0.0, 0.5))
    assert restored.value.world_revision == "world-7"
    assert restored.value.simulation_epoch == "simulation-3"
    assert restored.value.timestamp_s == 12.5
    assert restored.value.spec_digest == spec.spec_digest
    assert restored.value.solver_input_digest == envelope.context.solver_input_digest
    assert (
        restored.value.restore_context_digest
        == envelope.context.restore_context_digest
    )
    assert restored.value.native_root_world_pose.position == (0.0, 0.0, 0.0)


def test_explicit_solver_reference_transform_allows_a_different_fixed_offset() -> None:
    model = _mobile_model()
    compiled = compile_projection(
        ProjectionDefinition("base_link", CarrierMode.FROZEN),
        model,
        ("arm_joint",),
        Transform(),
    )
    assert isinstance(compiled, Ok)

    projected = project_robot_state(
        "request-solver-root-at-reference",
        _snapshot(model),
        "robot-1",
        compiled.value,
    )

    assert isinstance(projected, Ok)
    assert projected.value.planning_state.root_world_pose.position == pytest.approx(
        (1.0, 2.0, 0.5)
    )
    assert (
        projected.value.context.virtual_solver_root_world_pose
        == projected.value.planning_state.root_world_pose
    )


def test_compile_rejects_an_invalid_explicit_solver_reference_transform() -> None:
    result = compile_projection(
        ProjectionDefinition("base_link", CarrierMode.FROZEN),
        _mobile_model(),
        ("arm_joint",),
        object(),
    )

    assert isinstance(result, Err)
    assert result.error.code is ProjectionErrorCode.INVALID_DEFINITION


def test_native_reference_can_rebase_from_a_different_solver_root() -> None:
    model = _mobile_model()
    compiled = compile_projection(
        ProjectionDefinition("native_root", CarrierMode.FROZEN),
        model,
        ("arm_joint",),
        Transform(position=(0.25, 0.0, 0.0)),
    )
    assert isinstance(compiled, Ok)

    projected = project_robot_state(
        "request-offset-solver-root",
        _snapshot(model),
        "robot-1",
        compiled.value,
    )

    assert isinstance(projected, Ok)
    assert projected.value.planning_state.root_world_pose.position == pytest.approx(
        (-0.25, 0.0, 0.0)
    )


def test_frozen_projection_rejects_any_solver_carrier_motion() -> None:
    model = _mobile_model()
    spec = _compile_frozen(
        model,
        ("carrier_x", "carrier_y", "carrier_yaw", "arm_joint"),
    )
    projected = project_robot_state(
        "request-2",
        _snapshot(model),
        "robot-1",
        spec,
    )
    assert isinstance(projected, Ok)
    context = projected.value.context
    restored = restore_trajectory(
        spec,
        SolverJointTrajectory(
            request_id=context.request_id,
            solver_input_digest=context.solver_input_digest,
            joint_names=spec.solver_joint_layout,
            position=((0.0, 0.0, 0.0, 0.25), (0.1, 0.0, 0.0, 0.3)),
            dt=0.1,
        ),
        context,
    )

    assert isinstance(restored, Err)
    assert restored.error.code is ProjectionErrorCode.FROZEN_CARRIER_MOVED


def test_frozen_virtual_carrier_zero_restores_limits_and_near_negative_pi() -> None:
    model = _mobile_model()
    spec = _compile_frozen(
        model,
        ("carrier_x", "carrier_y", "carrier_yaw", "arm_joint"),
    )
    projected = project_robot_state(
        "request-frozen-boundary",
        _snapshot(
            model,
            x=20.0,
            y=-20.0,
            yaw=-math.pi + 1e-6,
        ),
        "robot-1",
        spec,
    )
    assert isinstance(projected, Ok)
    assert projected.value.planning_state.joints.position == (
        0.0,
        0.0,
        0.0,
        0.25,
    )
    context = projected.value.context

    restored = restore_trajectory(
        spec,
        SolverJointTrajectory(
            request_id=context.request_id,
            solver_input_digest=context.solver_input_digest,
            joint_names=spec.solver_joint_layout,
            position=(
                (0.0, 0.0, 0.0, 0.25),
                (0.0, 0.0, 0.0, 0.30),
            ),
            velocity=(
                (0.0, 0.0, 0.0, 0.0),
                (0.0, 0.0, 0.0, 0.5),
            ),
            dt=0.1,
        ),
        context,
    )

    assert isinstance(restored, Ok)
    assert restored.value.position[0][:3] == pytest.approx(
        (20.0, -20.0, -math.pi + 1e-6)
    )
    assert restored.value.position[1][:3] == pytest.approx(
        (20.0, -20.0, -math.pi + 1e-6)
    )
    assert restored.value.velocity is not None
    assert restored.value.velocity[1][:3] == (0.0, 0.0, 0.0)


def test_projection_rejects_stale_revision_and_model_but_canonicalizes_order() -> None:
    model = _mobile_model()
    spec = _compile_frozen(model)
    stale = project_robot_state(
        "request-stale",
        _snapshot(model, revision="world-8", state_revision="world-7"),
        "robot-1",
        spec,
    )
    changed_model = replace(
        model,
        token=PhysicalModelToken("mobile", 4, "b" * 64),
    )
    model_mismatch = project_robot_state(
        "request-model",
        _snapshot(changed_model),
        "robot-1",
        spec,
    )
    reordered_snapshot = _snapshot(model)
    reordered_state = replace(
        reordered_snapshot.robots[0],
        joints=tuple(reversed(reordered_snapshot.robots[0].joints)),
    )
    reordered = project_robot_state(
        "request-layout",
        replace(reordered_snapshot, robots=(reordered_state,)),
        "robot-1",
        spec,
    )

    assert isinstance(stale, Err)
    assert stale.error.code is ProjectionErrorCode.REVISION_MISMATCH
    assert isinstance(model_mismatch, Err)
    assert model_mismatch.error.code is ProjectionErrorCode.MODEL_MISMATCH
    assert isinstance(reordered, Ok)
    assert reordered.value.context.physical_joint_layout == (
        "carrier_x",
        "carrier_y",
        "carrier_yaw",
        "arm_joint",
    )


def test_restore_rejects_forged_spec_request_and_input_digest() -> None:
    model = _mobile_model()
    spec = _compile_frozen(model)
    projected = project_robot_state(
        "request-authenticated",
        _snapshot(model),
        "robot-1",
        spec,
    )
    assert isinstance(projected, Ok)
    context = projected.value.context
    trajectory = SolverJointTrajectory(
        request_id=context.request_id,
        solver_input_digest=context.solver_input_digest,
        joint_names=("arm_joint",),
        position=((0.25,),),
    )

    forged_spec = restore_trajectory(
        replace(spec, spec_digest="0" * 64),
        trajectory,
        context,
    )
    wrong_request = restore_trajectory(
        spec,
        replace(trajectory, request_id="another-request"),
        context,
    )
    wrong_digest = restore_trajectory(
        spec,
        replace(trajectory, solver_input_digest="f" * 64),
        context,
    )
    wrong_context_digest = restore_trajectory(
        spec,
        trajectory,
        replace(context, restore_context_digest="e" * 64),
    )

    assert isinstance(forged_spec, Err)
    assert forged_spec.error.code is ProjectionErrorCode.SPEC_MISMATCH
    assert isinstance(wrong_request, Err)
    assert wrong_request.error.code is ProjectionErrorCode.REQUEST_MISMATCH
    assert isinstance(wrong_digest, Err)
    assert wrong_digest.error.code is ProjectionErrorCode.INPUT_DIGEST_MISMATCH
    assert isinstance(wrong_context_digest, Err)
    assert (
        wrong_context_digest.error.code
        is ProjectionErrorCode.CONTEXT_DIGEST_MISMATCH
    )


def test_projection_rejects_inconsistent_link_pose_and_inverse_anchor() -> None:
    model = _mobile_model()
    spec = _compile_frozen(model)
    snapshot = _snapshot(model)
    state = snapshot.robots[0]
    link_pose = state.link_world_poses[0]
    inconsistent_snapshot = replace(
        snapshot,
        robots=(
            replace(
                state,
                link_world_poses=(
                    replace(
                        link_pose,
                        world_pose=replace(
                            link_pose.world_pose,
                            position=(1.2, 2.0, 0.5),
                        ),
                    ),
                ),
            ),
        ),
    )
    inconsistent_link = project_robot_state(
        "request-link",
        inconsistent_snapshot,
        "robot-1",
        spec,
    )
    projected = project_robot_state(
        "request-anchor",
        snapshot,
        "robot-1",
        spec,
    )
    assert isinstance(projected, Ok)
    context = projected.value.context
    trajectory = SolverJointTrajectory(
        request_id=context.request_id,
        solver_input_digest=context.solver_input_digest,
        joint_names=spec.solver_joint_layout,
        position=((0.25,),),
    )
    forged_anchor = restore_trajectory(
        spec,
        trajectory,
        replace(
            context,
            captured_physical_position=(9.0, 2.0, 3.13, 0.25),
        ),
    )

    assert isinstance(inconsistent_link, Err)
    assert inconsistent_link.error.code is ProjectionErrorCode.SNAPSHOT_INVALID
    assert isinstance(forged_anchor, Err)
    assert forged_anchor.error.code is ProjectionErrorCode.REQUEST_MISMATCH


def test_restore_rejects_first_waypoint_discontinuity() -> None:
    model = _mobile_model()
    spec = _compile_frozen(model)
    projected = project_robot_state(
        "request-jump",
        _snapshot(model),
        "robot-1",
        spec,
    )
    assert isinstance(projected, Ok)
    context = projected.value.context

    restored = restore_trajectory(
        spec,
        SolverJointTrajectory(
            request_id=context.request_id,
            solver_input_digest=context.solver_input_digest,
            joint_names=spec.solver_joint_layout,
            position=((1.0,),),
        ),
        context,
    )

    assert isinstance(restored, Err)
    assert restored.error.code is ProjectionErrorCode.TRAJECTORY_DISCONTINUITY


def test_planned_projection_is_capability_gated_at_project_and_restore() -> None:
    model = _mobile_model()
    spec = _compile_planned(model)
    denied = project_robot_state(
        "request-planned",
        _snapshot(model),
        "robot-1",
        spec,
    )
    allowed = project_robot_state(
        "request-planned",
        _snapshot(model),
        "robot-1",
        spec,
        capabilities=ProjectionCapabilities(planned_carrier_execution=True),
    )

    assert isinstance(denied, Err)
    assert denied.error.code is ProjectionErrorCode.PLANNED_EXECUTION_UNSUPPORTED
    assert isinstance(allowed, Ok)
    trajectory = SolverJointTrajectory(
        request_id=allowed.value.context.request_id,
        solver_input_digest=allowed.value.context.solver_input_digest,
        joint_names=spec.solver_joint_layout,
        position=((0.0, 0.0, 0.0, 0.25),),
    )
    denied_restore = restore_trajectory(spec, trajectory, allowed.value.context)
    assert isinstance(denied_restore, Err)
    assert (
        denied_restore.error.code
        is ProjectionErrorCode.PLANNED_EXECUTION_UNSUPPORTED
    )


def test_projection_rejects_string_and_integer_capability_values() -> None:
    model = _mobile_model()
    spec = _compile_planned(model)
    malformed_project = project_robot_state(
        "request-malformed-capability",
        _snapshot(model),
        "robot-1",
        spec,
        capabilities=ProjectionCapabilities(
            planned_carrier_execution="true",  # type: ignore[arg-type]
        ),
    )
    valid_project = project_robot_state(
        "request-valid-capability",
        _snapshot(model),
        "robot-1",
        spec,
        capabilities=ProjectionCapabilities(planned_carrier_execution=True),
    )
    assert isinstance(valid_project, Ok)
    context = valid_project.value.context
    malformed_restore = restore_trajectory(
        spec,
        SolverJointTrajectory(
            request_id=context.request_id,
            solver_input_digest=context.solver_input_digest,
            joint_names=spec.solver_joint_layout,
            position=(valid_project.value.planning_state.joints.position,),
        ),
        context,
        capabilities=ProjectionCapabilities(
            frozen_carrier_hold=1,  # type: ignore[arg-type]
            planned_carrier_execution=True,
        ),
    )

    assert isinstance(malformed_project, Err)
    assert malformed_project.error.code is ProjectionErrorCode.INVALID_CAPABILITIES
    assert isinstance(malformed_restore, Err)
    assert malformed_restore.error.code is ProjectionErrorCode.INVALID_CAPABILITIES


def test_carrier_dynamics_are_rejected_when_frozen_and_rebased_when_planned() -> None:
    model = _mobile_model()
    snapshot = _snapshot(model, yaw=3.13)
    moving_state = replace(
        snapshot.robots[0],
        joints=tuple(
            replace(joint, velocity=1.0)
            if joint.joint_id == "carrier_x"
            else joint
            for joint in snapshot.robots[0].joints
        ),
    )
    moving_snapshot = replace(snapshot, robots=(moving_state,))
    frozen = project_robot_state(
        "request-moving-frozen",
        moving_snapshot,
        "robot-1",
        _compile_frozen(model),
    )
    planned_spec = _compile_planned(model)
    capabilities = ProjectionCapabilities(planned_carrier_execution=True)
    planned = project_robot_state(
        "request-moving-planned",
        moving_snapshot,
        "robot-1",
        planned_spec,
        capabilities=capabilities,
    )

    assert isinstance(frozen, Err)
    assert frozen.error.code is ProjectionErrorCode.CARRIER_NOT_SETTLED
    assert isinstance(planned, Ok)
    projected_velocity = planned.value.planning_state.joints.velocity
    assert projected_velocity is not None
    assert projected_velocity[:3] == pytest.approx(
        (math.cos(3.13), -math.sin(3.13), 0.0)
    )
    restored = restore_trajectory(
        planned_spec,
        SolverJointTrajectory(
            request_id=planned.value.context.request_id,
            solver_input_digest=planned.value.context.solver_input_digest,
            joint_names=planned_spec.solver_joint_layout,
            position=(planned.value.planning_state.joints.position,),
            velocity=(projected_velocity,),
            acceleration=((0.0, 0.0, 0.0, 0.0),),
        ),
        planned.value.context,
        capabilities=capabilities,
    )
    assert isinstance(restored, Ok)
    assert restored.value.velocity is not None
    assert restored.value.velocity[0][:3] == pytest.approx((1.0, 0.0, 0.0))


def test_planned_restore_uses_se2_group_math_and_keeps_yaw_continuous() -> None:
    model = _mobile_model()
    spec = _compile_planned(model)
    capabilities = ProjectionCapabilities(planned_carrier_execution=True)
    projected = project_robot_state(
        "request-se2",
        _snapshot(model, yaw=3.13),
        "robot-1",
        spec,
        capabilities=capabilities,
    )
    assert isinstance(projected, Ok)
    context = projected.value.context
    relative_yaw = 0.023185307179586445
    restored = restore_trajectory(
        spec,
        SolverJointTrajectory(
            request_id=context.request_id,
            solver_input_digest=context.solver_input_digest,
            joint_names=spec.solver_joint_layout,
            position=(
                (0.0, 0.0, 0.0, 0.25),
                (0.1, 0.0, relative_yaw, 0.30),
            ),
            velocity=((0.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.1, 0.5)),
            dt=0.1,
        ),
        context,
        capabilities=capabilities,
    )

    assert isinstance(restored, Ok)
    end = restored.value.position[-1]
    assert end[0] == pytest.approx(1.0 + math.cos(3.13) * 0.1)
    assert end[1] == pytest.approx(2.0 + math.sin(3.13) * 0.1)
    assert end[2] == pytest.approx(3.1531853071795863)
    assert end[2] > math.pi
    assert abs(end[2] - 3.13) < 0.03


def test_wrapped_planned_yaw_requires_exact_lift() -> None:
    model = _mobile_model(
        yaw_reporting=PhysicalJointPositionReporting.WRAPPED,
    )
    spec = _compile_planned(model)
    capabilities = ProjectionCapabilities(planned_carrier_execution=True)
    snapshot = _snapshot(model, yaw=-3.13)
    missing = project_robot_state(
        "request-wrapped",
        snapshot,
        "robot-1",
        spec,
        capabilities=capabilities,
    )
    lifted = project_robot_state(
        "request-wrapped",
        snapshot,
        "robot-1",
        spec,
        capabilities=capabilities,
        periodic_lifts=(
            PeriodicJointLift(
                joint_id="carrier_yaw",
                unwrapped_position=-3.13 + 2.0 * math.pi,
                state_revision="world-7",
                controller_epoch="controller-2",
            ),
        ),
    )
    incongruent = project_robot_state(
        "request-wrapped-incongruent",
        snapshot,
        "robot-1",
        spec,
        capabilities=capabilities,
        periodic_lifts=(
            PeriodicJointLift(
                joint_id="carrier_yaw",
                unwrapped_position=0.0,
                state_revision="world-7",
                controller_epoch="controller-2",
            ),
        ),
    )

    assert isinstance(missing, Err)
    assert missing.error.code is ProjectionErrorCode.PERIODIC_LIFT_REQUIRED
    assert isinstance(lifted, Ok)
    assert lifted.value.context.captured_carrier_position[2] == pytest.approx(
        -3.13 + 2.0 * math.pi
    )
    assert lifted.value.context.yaw_lift_branch == 1
    assert isinstance(incongruent, Err)
    assert incongruent.error.code is ProjectionErrorCode.PERIODIC_LIFT_MISMATCH

    context = lifted.value.context
    restored = restore_trajectory(
        spec,
        SolverJointTrajectory(
            request_id=context.request_id,
            solver_input_digest=context.solver_input_digest,
            joint_names=spec.solver_joint_layout,
            position=(
                (0.0, 0.0, 0.0, 0.25),
                (0.0, 0.0, -0.04, 0.25),
            ),
        ),
        context,
        capabilities=capabilities,
    )
    assert isinstance(restored, Ok)
    start_yaw, end_yaw = (row[2] for row in restored.value.position)
    assert start_yaw == pytest.approx(-3.13 + 2.0 * math.pi)
    assert end_yaw == pytest.approx(start_yaw - 0.04)
    assert start_yaw > math.pi > end_yaw


def test_planned_restore_rejects_unintended_complete_turn() -> None:
    model = _mobile_model()
    spec = _compile_planned(model)
    capabilities = ProjectionCapabilities(planned_carrier_execution=True)
    projected = project_robot_state(
        "request-turn",
        _snapshot(model, yaw=0.0),
        "robot-1",
        spec,
        capabilities=capabilities,
    )
    assert isinstance(projected, Ok)
    context = projected.value.context
    yaw_waypoints = (0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 2.0 * math.pi)
    trajectory = SolverJointTrajectory(
        request_id=context.request_id,
        solver_input_digest=context.solver_input_digest,
        joint_names=spec.solver_joint_layout,
        position=tuple((0.0, 0.0, yaw, 0.25) for yaw in yaw_waypoints),
    )
    implicit = restore_trajectory(
        spec,
        trajectory,
        context,
        capabilities=capabilities,
    )
    explicit = restore_trajectory(
        spec,
        trajectory,
        context,
        capabilities=capabilities,
        periodic_turns=(PeriodicTurnIntent("carrier_yaw", 1),),
    )
    loop_yaw = (*yaw_waypoints, 5.0, 4.0, 3.0, 2.0, 1.0, 0.0)
    loop = restore_trajectory(
        spec,
        replace(
            trajectory,
            position=tuple((0.0, 0.0, yaw, 0.25) for yaw in loop_yaw),
        ),
        context,
        capabilities=capabilities,
    )
    backtracking_yaw = (
        *yaw_waypoints,
        5.0,
        4.0,
        3.0,
        4.0,
        5.0,
        2.0 * math.pi,
    )
    backtracking = restore_trajectory(
        spec,
        replace(
            trajectory,
            position=tuple(
                (0.0, 0.0, yaw, 0.25) for yaw in backtracking_yaw
            ),
        ),
        context,
        capabilities=capabilities,
        periodic_turns=(PeriodicTurnIntent("carrier_yaw", 1),),
    )

    assert isinstance(implicit, Err)
    assert implicit.error.code is ProjectionErrorCode.IMPLICIT_FULL_TURN
    assert isinstance(explicit, Ok)
    assert explicit.value.position[-1][2] == pytest.approx(2.0 * math.pi)
    assert isinstance(loop, Err)
    assert loop.error.code is ProjectionErrorCode.IMPLICIT_FULL_TURN
    assert isinstance(backtracking, Err)
    assert backtracking.error.code is ProjectionErrorCode.IMPLICIT_FULL_TURN


def test_exact_half_period_uses_deterministic_positive_direction() -> None:
    model = _mobile_model()
    spec = _compile_planned(model)
    capabilities = ProjectionCapabilities(planned_carrier_execution=True)
    projected = project_robot_state(
        "request-pi",
        _snapshot(model, yaw=0.0),
        "robot-1",
        spec,
        capabilities=capabilities,
    )
    assert isinstance(projected, Ok)
    context = projected.value.context
    restored = restore_trajectory(
        spec,
        SolverJointTrajectory(
            request_id=context.request_id,
            solver_input_digest=context.solver_input_digest,
            joint_names=spec.solver_joint_layout,
            position=(
                (0.0, 0.0, 0.0, 0.25),
                (0.0, 0.0, -math.pi, 0.25),
            ),
        ),
        context,
        capabilities=capabilities,
    )

    assert isinstance(restored, Ok)
    assert restored.value.position[-1][2] == pytest.approx(math.pi)


def test_planned_restore_requires_explicit_two_turn_intent() -> None:
    model = _mobile_model()
    spec = _compile_planned(model)
    capabilities = ProjectionCapabilities(planned_carrier_execution=True)
    projected = project_robot_state(
        "request-two-turns",
        _snapshot(model, yaw=0.0),
        "robot-1",
        spec,
        capabilities=capabilities,
    )
    assert isinstance(projected, Ok)
    context = projected.value.context
    yaws = (*(float(index) for index in range(13)), 4.0 * math.pi)
    trajectory = SolverJointTrajectory(
        request_id=context.request_id,
        solver_input_digest=context.solver_input_digest,
        joint_names=spec.solver_joint_layout,
        position=tuple((0.0, 0.0, yaw, 0.25) for yaw in yaws),
    )

    implicit = restore_trajectory(
        spec,
        trajectory,
        context,
        capabilities=capabilities,
    )
    explicit = restore_trajectory(
        spec,
        trajectory,
        context,
        capabilities=capabilities,
        periodic_turns=(PeriodicTurnIntent("carrier_yaw", 2),),
    )

    assert isinstance(implicit, Err)
    assert implicit.error.code is ProjectionErrorCode.IMPLICIT_FULL_TURN
    assert isinstance(explicit, Ok)
    assert explicit.value.position[-1][2] == pytest.approx(4.0 * math.pi)


@pytest.mark.parametrize(
    ("snapshot", "end"),
    [
        (_snapshot(_mobile_model(), x=19.9, yaw=0.0), (0.2, 0.0, 0.0, 0.25)),
        (_snapshot(_mobile_model(), yaw=0.0), (0.0, 0.0, 0.0, 2.1)),
    ],
)
def test_planned_restore_rejects_restored_physical_joint_limit_violation(
    snapshot: PhysicalRobotSnapshot,
    end: tuple[float, float, float, float],
) -> None:
    model = _mobile_model()
    spec = _compile_planned(model)
    capabilities = ProjectionCapabilities(planned_carrier_execution=True)
    projected = project_robot_state(
        "request-limit",
        snapshot,
        "robot-1",
        spec,
        capabilities=capabilities,
    )
    assert isinstance(projected, Ok)
    context = projected.value.context

    restored = restore_trajectory(
        spec,
        SolverJointTrajectory(
            request_id=context.request_id,
            solver_input_digest=context.solver_input_digest,
            joint_names=spec.solver_joint_layout,
            position=((0.0, 0.0, 0.0, 0.25), end),
        ),
        context,
        capabilities=capabilities,
    )

    assert isinstance(restored, Err)
    assert restored.error.code is ProjectionErrorCode.TRAJECTORY_LIMIT_EXCEEDED
