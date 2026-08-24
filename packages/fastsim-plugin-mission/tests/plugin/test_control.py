from __future__ import annotations

from dataclasses import replace

from fastsim_plugin_mission.runtime import (
    AttachmentCommand,
    ControlEncodingErrorCode,
    ControlResult,
    ControlResultStatus,
    ControlTicket,
    EEPoseCommand,
    JointPositionCommand,
    JointTrajectoryCommand,
    NavigationPathCommand,
    ObservationBasis,
    ObservationSnapshot,
    PluginCapability,
    compile_plugin_plan,
    encode_control_chunk,
    validate_control_result,
    validate_observation_snapshot,
)
from fastsim_plugin_mission.task import Err, Ok
from fastsim_plugin_mission.task.motions import PoseMotion
from fastsim_plugin_mission.task.ports import (
    MotionExecutionCommand,
    PhysicalTrajectoryProvenance,
    RetryHint,
    SimulatorState,
    TimedTrajectory,
    TimedTrajectoryPoint,
)
from tests.plugin.test_compiler import (
    ATTACHMENT_TASK,
    DIRECT_JOINT_TASK,
    DIRECT_POSE_TASK,
    NAVIGATION_TASK,
    FakeCompileContext,
    config,
    locked_resource,
)

BASIS = ObservationBasis(
    observation_id=7,
    generation=2,
    world_revision=11,
    simulation_time_s=1.5,
)


def behaviour(plan):
    assert plan.behaviour is not None
    return plan.behaviour


def test_encode_direct_joint_motion_as_one_revisioned_chunk() -> None:
    compiled = compile_plugin_plan(
        config(),
        FakeCompileContext(locked_resource(DIRECT_JOINT_TASK)),
    )
    assert isinstance(compiled, Ok)
    plan = behaviour(compiled.value)
    action = plan.task.task.actions[0]
    motion = action.motion_list[0]

    encoded = encode_control_chunk(
        plan=plan,
        action=action,
        command=MotionExecutionCommand(motion, None, BASIS.world_revision),
        based_on=BASIS,
        sequence=1,
    )

    assert isinstance(encoded, Ok)
    assert encoded.value.target == "robot:robot"
    assert encoded.value.based_on == BASIS
    assert encoded.value.sequence == 1
    command = encoded.value.commands[0]
    assert isinstance(command, JointPositionCommand)
    assert command.joint_names == ("j1",)
    assert command.positions == (0.5,)


def test_encode_direct_pose_uses_resolved_world_target() -> None:
    compiled = compile_plugin_plan(
        config(bindings={"cube": "cube"}),
        FakeCompileContext(
            locked_resource(DIRECT_POSE_TASK),
            capabilities=frozenset(
                {PluginCapability.ABSOLUTE_EE_POSE_COMMAND}
            ),
        ),
    )
    assert isinstance(compiled, Ok)
    plan = behaviour(compiled.value)
    action = plan.task.task.actions[0]
    motion = action.motion_list[0]
    assert isinstance(motion, PoseMotion)
    target = plan.task.pose_sets[0].entries[0]

    encoded = encode_control_chunk(
        plan=plan,
        action=action,
        command=MotionExecutionCommand(
            motion,
            None,
            BASIS.world_revision,
            resolved_target=target,
        ),
        based_on=BASIS,
        sequence=3,
    )

    assert isinstance(encoded, Ok)
    command = encoded.value.commands[0]
    assert isinstance(command, EEPoseCommand)
    assert command.frame == "world"
    assert command.position == target.position


def test_encode_attachment_in_same_chunk_after_primary_command() -> None:
    compiled = compile_plugin_plan(
        config(bindings={"cube": "cube"}),
        FakeCompileContext(
            locked_resource(ATTACHMENT_TASK),
            capabilities=frozenset({PluginCapability.ATTACHMENT_COMMAND}),
        ),
    )
    assert isinstance(compiled, Ok)
    plan = behaviour(compiled.value)
    action = plan.task.task.actions[0]
    motion = action.motion_list[0]

    encoded = encode_control_chunk(
        plan=plan,
        action=action,
        command=MotionExecutionCommand(motion, None, BASIS.world_revision),
        based_on=BASIS,
        sequence=1,
    )

    assert isinstance(encoded, Ok)
    assert len(encoded.value.commands) == 2
    primary = encoded.value.commands[0]
    assert isinstance(primary, JointPositionCommand)
    assert primary.group == "gripper"
    attachment = encoded.value.commands[1]
    assert isinstance(attachment, AttachmentCommand)
    assert attachment.entity_id == "entity:cube"


def test_encode_planned_joint_trajectory_as_finite_chunk() -> None:
    task = DIRECT_JOINT_TASK.replace(
        "        joints:\n",
        "        solver_profile: default\n        joints:\n",
    )
    compiled = compile_plugin_plan(
        config(planner={"manipulation": "planner://arm"}),
        FakeCompileContext(locked_resource(task)),
    )
    assert isinstance(compiled, Ok)
    plan = behaviour(compiled.value)
    action = plan.task.task.actions[0]
    motion = action.motion_list[0]
    trajectory = TimedTrajectory(
        (
            TimedTrajectoryPoint(0.0, {"j1": 0.0}),
            TimedTrajectoryPoint(1.0, {"j1": 0.5}),
        )
    )

    encoded = encode_control_chunk(
        plan=plan,
        action=action,
        command=MotionExecutionCommand(motion, trajectory, BASIS.world_revision),
        based_on=BASIS,
        sequence=1,
    )

    assert isinstance(encoded, Ok)
    command = encoded.value.commands[0]
    assert isinstance(command, JointTrajectoryCommand)
    assert command.positions == ((0.0,), (0.5,))
    assert command.time_from_start_s == (0.0, 1.0)


def test_control_codec_rejects_projected_trajectory_without_authority_gate() -> None:
    task = DIRECT_JOINT_TASK.replace(
        "        joints:\n",
        "        solver_profile: default\n        joints:\n",
    )
    compiled = compile_plugin_plan(
        config(planner={"manipulation": "planner://arm"}),
        FakeCompileContext(locked_resource(task)),
    )
    assert isinstance(compiled, Ok)
    plan = behaviour(compiled.value)
    action = plan.task.task.actions[0]
    motion = action.motion_list[0]
    provenance = PhysicalTrajectoryProvenance(
        request_id="request-1",
        robot_instance_id="robot",
        observation_id=7,
        generation=2,
        world_revision=BASIS.world_revision,
        simulation_epoch=3,
        timestamp_s=1.5,
        controller_epoch=4,
        planning_sequence=5,
        planning_environment_digest="a" * 64,
        model_id="robot-model",
        model_revision=1,
        model_sha256="b" * 64,
        projection_digest="c" * 64,
        solver_model_id="solver-model",
        solver_model_sha256="d" * 64,
        solver_input_digest="e" * 64,
        restore_context_digest="f" * 64,
        reference_link="base_link",
        carrier_joint_ids=("base_x", "base_y", "base_yaw"),
        captured_carrier_position=(1.0, 2.0, 3.0),
        world_frame="world",
        native_root_position=(0.0, 0.0, 0.0),
        native_root_quaternion=(1.0, 0.0, 0.0, 0.0),
    )
    trajectory = TimedTrajectory(
        (
            TimedTrajectoryPoint(0.0, {"j1": 0.0}),
            TimedTrajectoryPoint(1.0, {"j1": 0.5}),
        ),
        provenance=provenance,
    )

    encoded = encode_control_chunk(
        plan=plan,
        action=action,
        command=MotionExecutionCommand(motion, trajectory, BASIS.world_revision),
        based_on=BASIS,
        sequence=1,
    )

    assert isinstance(encoded, Err)
    assert (
        encoded.error.code
        is ControlEncodingErrorCode.PHYSICAL_PROVENANCE_UNSUPPORTED
    )


def test_encode_navigation_path_requires_canonical_base_axes() -> None:
    task = NAVIGATION_TASK.replace(
        "kind: navigation\n        pose:",
        "kind: navigation\n        solver_profile: default\n        pose:",
    )
    compiled = compile_plugin_plan(
        config(planner={"navigation": "planner://nav"}),
        FakeCompileContext(
            locked_resource(task),
            capabilities=frozenset({PluginCapability.NAVIGATION_PATH_COMMAND}),
        ),
    )
    assert isinstance(compiled, Ok)
    plan = behaviour(compiled.value)
    action = plan.task.task.actions[0]
    motion = action.motion_list[0]
    valid = TimedTrajectory(
        (
            TimedTrajectoryPoint(
                0.0,
                {"base_x": 0.0, "base_y": 0.0, "base_yaw": 0.0},
            ),
            TimedTrajectoryPoint(
                1.0,
                {"base_x": 1.0, "base_y": 2.0, "base_yaw": 0.1},
            ),
        )
    )
    invalid = TimedTrajectory(
        (
            TimedTrajectoryPoint(0.0, {"base_x": 0.0}),
            TimedTrajectoryPoint(1.0, {"base_x": 1.0}),
        )
    )

    valid_result = encode_control_chunk(
        plan=plan,
        action=action,
        command=MotionExecutionCommand(motion, valid, BASIS.world_revision),
        based_on=BASIS,
        sequence=1,
    )
    invalid_result = encode_control_chunk(
        plan=plan,
        action=action,
        command=MotionExecutionCommand(motion, invalid, BASIS.world_revision),
        based_on=BASIS,
        sequence=2,
    )

    assert isinstance(valid_result, Ok)
    assert isinstance(valid_result.value.commands[0], NavigationPathCommand)
    assert isinstance(invalid_result, Err)
    assert (
        invalid_result.error.code
        is ControlEncodingErrorCode.NAVIGATION_PATH_INVALID
    )


def test_encode_control_chunk_rejects_invalid_sequence_and_revision() -> None:
    compiled = compile_plugin_plan(
        config(),
        FakeCompileContext(locked_resource(DIRECT_JOINT_TASK)),
    )
    assert isinstance(compiled, Ok)
    plan = behaviour(compiled.value)
    action = plan.task.task.actions[0]
    motion = action.motion_list[0]
    command = MotionExecutionCommand(motion, None, BASIS.world_revision)

    bad_sequence = encode_control_chunk(
        plan=plan,
        action=action,
        command=command,
        based_on=BASIS,
        sequence=0,
    )
    bad_revision = encode_control_chunk(
        plan=plan,
        action=action,
        command=command,
        based_on=replace(BASIS, world_revision=12),
        sequence=1,
    )

    assert isinstance(bad_sequence, Err)
    assert bad_sequence.error.code is ControlEncodingErrorCode.SEQUENCE_INVALID
    assert isinstance(bad_revision, Err)
    assert (
        bad_revision.error.code
        is ControlEncodingErrorCode.STATE_REVISION_MISMATCH
    )


def test_validate_observation_snapshot_rejects_invalid_basis_and_revision() -> None:
    state = SimulatorState(
        revision=11,
        arm_joint_names={("robot", "arm"): ("j1",)},
        joint_positions={("robot", "arm"): {"j1": 0.0}},
    )
    invalid_basis = ObservationSnapshot(
        replace(BASIS, generation=-1),
        state,
    )
    invalid_revision = ObservationSnapshot(
        replace(BASIS, world_revision=12),
        state,
    )
    invalid_revision_type = ObservationSnapshot(
        replace(BASIS, world_revision=False),
        state,
    )
    invalid_state = ObservationSnapshot(
        BASIS,
        object(),  # type: ignore[arg-type]
    )

    basis_result = validate_observation_snapshot(invalid_basis)
    revision_result = validate_observation_snapshot(invalid_revision)
    revision_type_result = validate_observation_snapshot(invalid_revision_type)
    state_result = validate_observation_snapshot(invalid_state)

    assert isinstance(basis_result, Err)
    assert basis_result.error.code == "OBSERVATION_BASIS_INVALID"
    assert isinstance(revision_result, Err)
    assert revision_result.error.code == "OBSERVATION_REVISION_MISMATCH"
    assert isinstance(revision_type_result, Err)
    assert revision_type_result.error.code == "OBSERVATION_BASIS_INVALID"
    assert isinstance(state_result, Err)
    assert state_result.error.code == "OBSERVATION_STATE_INVALID"


def test_validate_control_result_rejects_ticket_and_success_metadata() -> None:
    ticket = ControlTicket("ticket-1")
    mismatch = validate_control_result(
        ticket,
        ControlResult(
            "ticket-2",
            ControlResultStatus.FAILED,
            2,
            RetryHint.DO_NOT_RETRY,
            error_code="FAILED",
        ),
    )
    invalid_success = validate_control_result(
        ticket,
        ControlResult(
            ticket.id,
            ControlResultStatus.SUCCEEDED,
            2,
            RetryHint.RETRY,
        ),
    )

    assert isinstance(mismatch, Err)
    assert mismatch.error.code == "CONTROL_TICKET_MISMATCH"
    assert isinstance(invalid_success, Err)
    assert invalid_success.error.code == "CONTROL_SUCCESS_INVALID"
