from __future__ import annotations

import asyncio
from dataclasses import dataclass, field

from fastsim_plugin_mission.runtime import (
    ExecutionReceipt,
    JointPositionCommand,
    MotionExecutionOutcome,
    MotionExecutionStatus,
    PlanningGeometryRequest,
    RuntimeCaptureRequest,
    RuntimeServiceError,
    ScenarioCheckpoint,
    ScenarioMotionIntent,
    ServiceBackedRuntimeStore,
)
from fastsim_plugin_mission.task import Err, Ok
from fastsim_plugin_mission.task.ports import RetryHint
from tests.plugin.test_async_runtime import (
    FakeControls,
    FakeGeometry,
    FakeObservations,
    FakePoses,
    FakeRecovery,
    direct_plan,
    geometry_service_snapshot,
    observation,
    terminal,
)


def store(
    *,
    observations: FakeObservations,
    controls: object | None = None,
    geometry: FakeGeometry | None = None,
) -> ServiceBackedRuntimeStore:
    return ServiceBackedRuntimeStore(
        observations=observations,
        geometry=geometry,
        controls=controls or FakeControls([]),  # type: ignore[arg-type]
        recovery=FakeRecovery(),
        poses=FakePoses(),
    )


def intent(revision: int = 1) -> ScenarioMotionIntent:
    captured = observation(revision)
    return ScenarioMotionIntent(
        sequence=1,
        target="robot:robot",
        based_on=captured.basis,
        commands=(
            JointPositionCommand(
                group="arm",
                arm="arm",
                joint_names=("j1",),
                positions=(0.5,),
            ),
        ),
    )


def test_capture_without_geometry_never_reads_geometry_port() -> None:
    geometry = FakeGeometry([])
    runtime_store = store(
        observations=FakeObservations([observation(1)]),
        geometry=geometry,
    )

    result = asyncio.run(
        runtime_store.capture(RuntimeCaptureRequest(("robot.joint_position",)))
    )

    assert isinstance(result, Ok)
    assert result.value.geometry is None
    assert geometry.requests == []


def test_capture_materializes_geometry_inside_storage() -> None:
    plan = direct_plan()
    assert plan.behaviour is not None
    branch = plan.behaviour
    geometry = FakeGeometry([geometry_service_snapshot(plan)])
    runtime_store = store(
        observations=FakeObservations([observation(1)]),
        geometry=geometry,
    )

    result = asyncio.run(
        runtime_store.capture(
            RuntimeCaptureRequest(
                branch.required_observation_channels,
                PlanningGeometryRequest(
                    entity_ids=tuple(
                        sorted(binding.entity_id for binding in branch.bindings)
                    ),
                    robot_entity_id="robot:robot",
                ),
            )
        )
    )

    assert isinstance(result, Ok)
    assert result.value.geometry is not None
    assert result.value.geometry.source_revision == 1
    assert len(geometry.requests) == 1


def test_generation_change_terminates_runtime_storage() -> None:
    runtime_store = store(
        observations=FakeObservations(
            [
                observation(1, generation=0),
                observation(2, generation=1),
            ]
        )
    )
    request = RuntimeCaptureRequest(("robot.joint_position",))

    first = asyncio.run(runtime_store.capture(request))
    changed = asyncio.run(runtime_store.capture(request))
    after_change = asyncio.run(runtime_store.capture(request))

    assert isinstance(first, Ok)
    assert isinstance(changed, Err)
    assert changed.error.code == "GENERATION_CHANGED"
    assert changed.error.generation == 1
    assert isinstance(after_change, Err)
    assert after_change.error.code == "RUNTIME_STORE_STOPPING"


@dataclass
class BlockingSubmitControls:
    started: asyncio.Event
    released: asyncio.Event
    cancelled: list[str] = field(default_factory=list)

    async def submit(self, value: ScenarioMotionIntent):
        self.started.set()
        await self.released.wait()
        return Ok(ExecutionReceipt("receipt-1"))

    async def wait(self, receipt: ExecutionReceipt):
        return Err(
            RuntimeServiceError(
                "WAIT_NOT_USED",
                "wait is not used by this test",
                "control",
            )
        )

    async def cancel(self, receipt: ExecutionReceipt, behavior: str):
        self.cancelled.append(receipt.id)
        return Ok(None)


def test_stop_during_submit_never_reports_no_active_control() -> None:
    async def scenario():
        controls = BlockingSubmitControls(asyncio.Event(), asyncio.Event())
        runtime_store = store(
            observations=FakeObservations([observation(1)]),
            controls=controls,
        )
        captured = await runtime_store.capture(
            RuntimeCaptureRequest(("robot.joint_position",))
        )
        assert isinstance(captured, Ok)
        submitting = asyncio.create_task(runtime_store.submit_control(intent()))
        await controls.started.wait()
        stopping = await runtime_store.cancel_active_control("hold")
        controls.released.set()
        submitted = await submitting
        return controls, stopping, submitted

    controls, stopping, submitted = asyncio.run(scenario())

    assert isinstance(stopping, Err)
    assert stopping.error.code == "CONTROL_SUBMISSION_IN_FLIGHT"
    assert stopping.error.reconcile_required
    assert isinstance(submitted, Err)
    assert submitted.error.code == "CONTROL_SUBMISSION_CANCELLED_DURING_STOP"
    assert submitted.error.reconcile_required
    assert controls.cancelled == ["receipt-1"]


def test_nonterminal_wait_keeps_receipt_for_fail_closed_cancel() -> None:
    controls = FakeControls(
        [
            # The legacy driver returned an acknowledgement instead of a terminal result.
            terminal(MotionExecutionStatus.RUNNING)
        ]
    )
    runtime_store = store(
        observations=FakeObservations([observation(1), observation(2)]),
        controls=controls,
    )

    captured = asyncio.run(
        runtime_store.capture(RuntimeCaptureRequest(("robot.joint_position",)))
    )
    assert isinstance(captured, Ok)
    receipt = asyncio.run(runtime_store.submit_control(intent()))
    assert isinstance(receipt, Ok)
    waited = asyncio.run(runtime_store.wait_control(receipt.value))
    recaptured = asyncio.run(
        runtime_store.capture(RuntimeCaptureRequest(("robot.joint_position",)))
    )
    cancelled = asyncio.run(runtime_store.cancel_active_control("hold"))

    assert isinstance(waited, Err)
    assert waited.error.code == "CONTROL_RESULT_NOT_TERMINAL"
    assert waited.error.reconcile_required
    assert isinstance(recaptured, Err)
    assert recaptured.error.code == "CONTROL_OUTCOME_UNKNOWN"
    assert recaptured.error.reconcile_required
    assert isinstance(cancelled, Err)
    assert cancelled.error.code == "CONTROL_RECONCILIATION_UNAVAILABLE"
    assert cancelled.error.reconcile_required
    assert controls.cancelled == [("ticket-1", "hold")]


def test_failed_wait_keeps_same_receipt_explicitly_unresolved() -> None:
    controls = FakeControls(
        [
            RuntimeServiceError(
                "CONTROL_WAIT_TIMEOUT",
                "terminal outcome was not received",
                "control",
            )
        ]
    )
    runtime_store = store(
        observations=FakeObservations([observation(1)]),
        controls=controls,
    )

    captured = asyncio.run(
        runtime_store.capture(RuntimeCaptureRequest(("robot.joint_position",)))
    )
    receipt = asyncio.run(runtime_store.submit_control(intent()))
    assert isinstance(captured, Ok)
    assert isinstance(receipt, Ok)
    first_wait = asyncio.run(runtime_store.wait_control(receipt.value))
    repeated_wait = asyncio.run(runtime_store.wait_control(receipt.value))

    assert isinstance(first_wait, Err)
    assert first_wait.error.code == "CONTROL_WAIT_TIMEOUT"
    assert first_wait.error.reconcile_required
    assert isinstance(repeated_wait, Err)
    assert repeated_wait.error.code == "CONTROL_OUTCOME_UNKNOWN"
    assert repeated_wait.error.ticket_id == receipt.value.id
    assert repeated_wait.error.reconcile_required


def test_concurrent_submit_cannot_overwrite_active_submission() -> None:
    async def scenario():
        controls = BlockingSubmitControls(asyncio.Event(), asyncio.Event())
        runtime_store = store(
            observations=FakeObservations([observation(1)]),
            controls=controls,
        )
        captured = await runtime_store.capture(
            RuntimeCaptureRequest(("robot.joint_position",))
        )
        assert isinstance(captured, Ok)
        first_task = asyncio.create_task(runtime_store.submit_control(intent()))
        await controls.started.wait()
        second = await runtime_store.submit_control(intent())
        controls.released.set()
        first = await first_task
        return first, second

    first, second = asyncio.run(scenario())

    assert isinstance(first, Ok)
    assert isinstance(second, Err)
    assert second.error.code == "CONTROL_SUBMISSION_IN_FLIGHT"
    assert second.error.reconcile_required


def test_submit_error_poison_is_preserved_until_authoritative_reconciliation() -> None:
    controls = FakeControls(
        [],
        submit_error=RuntimeServiceError(
            "CONTROL_SUBMIT_TRANSPORT_FAILED",
            "submit response was lost",
            "control",
        ),
    )
    runtime_store = store(
        observations=FakeObservations([observation(1)]),
        controls=controls,
    )

    captured = asyncio.run(
        runtime_store.capture(RuntimeCaptureRequest(("robot.joint_position",)))
    )
    submitted = asyncio.run(runtime_store.submit_control(intent()))
    stopped = asyncio.run(runtime_store.cancel_active_control("hold"))

    assert isinstance(captured, Ok)
    assert isinstance(submitted, Err)
    assert submitted.error.reconcile_required
    assert isinstance(stopped, Err)
    assert stopped.error.code == "CONTROL_OUTCOME_UNKNOWN"
    assert stopped.error.reconcile_required


def test_control_intent_must_consume_latest_capture_exactly_once() -> None:
    controls = FakeControls([terminal(MotionExecutionStatus.SUCCEEDED)])
    runtime_store = store(
        observations=FakeObservations([observation(1)]),
        controls=controls,
    )

    captured = asyncio.run(
        runtime_store.capture(RuntimeCaptureRequest(("robot.joint_position",)))
    )
    mismatched = asyncio.run(runtime_store.submit_control(intent(2)))
    submitted = asyncio.run(runtime_store.submit_control(intent(1)))
    assert isinstance(submitted, Ok)
    terminal_result = asyncio.run(runtime_store.wait_control(submitted.value))
    reused = asyncio.run(runtime_store.submit_control(intent(1)))

    assert isinstance(captured, Ok)
    assert isinstance(mismatched, Err)
    assert mismatched.error.code == "CONTROL_CAPTURE_MISMATCH"
    assert isinstance(terminal_result, Ok)
    assert isinstance(reused, Err)
    assert reused.error.code == "CONTROL_CAPTURE_REQUIRED"


@dataclass
class BlockingObservations:
    started: asyncio.Event
    released: asyncio.Event

    async def next(self, channels: tuple[str, ...]):
        self.started.set()
        await self.released.wait()
        return Ok(observation(1))


def test_stop_during_observation_capture_prevents_follow_on_geometry_read() -> None:
    async def scenario():
        observations = BlockingObservations(asyncio.Event(), asyncio.Event())
        geometry = FakeGeometry([])
        runtime_store = ServiceBackedRuntimeStore(
            observations=observations,
            geometry=geometry,
            controls=FakeControls([]),
            recovery=FakeRecovery(),
            poses=FakePoses(),
        )
        capturing = asyncio.create_task(
            runtime_store.capture(
                RuntimeCaptureRequest(
                    ("robot.joint_position",),
                    PlanningGeometryRequest(("robot:robot",), "robot:robot"),
                )
            )
        )
        await observations.started.wait()
        stopped = await runtime_store.cancel_active_control("hold")
        observations.released.set()
        captured = await capturing
        return geometry, stopped, captured

    geometry, stopped, captured = asyncio.run(scenario())

    assert isinstance(stopped, Ok)
    assert isinstance(captured, Err)
    assert captured.error.code == "RUNTIME_STORE_STOPPING"
    assert geometry.requests == []


def test_recovery_cannot_overtake_an_in_flight_capture() -> None:
    async def scenario():
        observations = BlockingObservations(asyncio.Event(), asyncio.Event())
        recovery = FakeRecovery()
        controls = FakeControls([])
        runtime_store = ServiceBackedRuntimeStore(
            observations=observations,
            geometry=None,
            controls=controls,
            recovery=recovery,
            poses=FakePoses(),
        )
        capturing = asyncio.create_task(
            runtime_store.capture(
                RuntimeCaptureRequest(("robot.joint_position",))
            )
        )
        await observations.started.wait()
        restored = await runtime_store.restore_recovery_snapshot(
            ScenarioCheckpoint(
                "checkpoint-generation-0",
                observation(1, generation=0).basis,
            )
        )
        observations.released.set()
        captured = await capturing
        assert isinstance(captured, Ok)
        submitted = await runtime_store.submit_control(intent())
        return recovery, restored, captured, submitted

    recovery, restored, captured, submitted = asyncio.run(scenario())

    assert isinstance(restored, Err)
    assert restored.error.code == "CAPTURE_OPERATION_IN_FLIGHT"
    assert recovery.restore_count == 0
    assert isinstance(captured, Ok)
    assert isinstance(submitted, Ok)


def test_invalid_observation_adapter_value_returns_typed_error() -> None:
    runtime_store = store(observations=FakeObservations([object()]))

    captured = asyncio.run(
        runtime_store.capture(RuntimeCaptureRequest(("robot.joint_position",)))
    )

    assert isinstance(captured, Err)
    assert captured.error.code == "OBSERVATION_VALUE_INVALID"


@dataclass
class BlockingWaitControls:
    started: asyncio.Event
    released: asyncio.Event
    wait_count: int = 0

    async def submit(self, value: ScenarioMotionIntent):
        return Ok(ExecutionReceipt("receipt-1"))

    async def wait(self, receipt: ExecutionReceipt):
        self.wait_count += 1
        self.started.set()
        await self.released.wait()
        return Ok(
            MotionExecutionOutcome(
                receipt.id,
                MotionExecutionStatus.SUCCEEDED,
                2,
                RetryHint.DO_NOT_RETRY,
            )
        )

    async def cancel(self, receipt: ExecutionReceipt, behavior: str):
        return Ok(None)


def test_control_receipt_allows_only_one_active_wait() -> None:
    async def scenario():
        controls = BlockingWaitControls(asyncio.Event(), asyncio.Event())
        runtime_store = store(
            observations=FakeObservations([observation(1)]),
            controls=controls,
        )
        captured = await runtime_store.capture(
            RuntimeCaptureRequest(("robot.joint_position",))
        )
        assert isinstance(captured, Ok)
        submitted = await runtime_store.submit_control(intent())
        assert isinstance(submitted, Ok)
        first_task = asyncio.create_task(
            runtime_store.wait_control(submitted.value)
        )
        await controls.started.wait()
        second = await runtime_store.wait_control(submitted.value)
        controls.released.set()
        first = await first_task
        return controls, first, second

    controls, first, second = asyncio.run(scenario())

    assert isinstance(first, Ok)
    assert isinstance(second, Err)
    assert second.error.code == "CONTROL_WAIT_IN_PROGRESS"
    assert second.error.reconcile_required
    assert controls.wait_count == 1


@dataclass
class WrongGenerationRecovery:
    restore_count: int = 0

    async def create_snapshot(self):
        return Ok(
            ScenarioCheckpoint(
                "checkpoint-old-generation",
                observation(1, generation=0).basis,
            )
        )

    async def restore_snapshot(self, checkpoint: ScenarioCheckpoint):
        self.restore_count += 1
        return Ok(observation(2, generation=0))


def test_recovery_checkpoint_cannot_cross_store_generation() -> None:
    recovery = WrongGenerationRecovery()
    runtime_store = ServiceBackedRuntimeStore(
        observations=FakeObservations([observation(1, generation=1)]),
        geometry=None,
        controls=FakeControls([]),
        recovery=recovery,
        poses=FakePoses(),
    )
    captured = asyncio.run(
        runtime_store.capture(RuntimeCaptureRequest(("robot.joint_position",)))
    )
    created = asyncio.run(runtime_store.create_recovery_snapshot())
    restored = asyncio.run(
        runtime_store.restore_recovery_snapshot(
            ScenarioCheckpoint(
                "checkpoint-old-generation",
                observation(1, generation=0).basis,
            )
        )
    )

    assert isinstance(captured, Ok)
    assert isinstance(created, Err)
    assert created.error.code == "RECOVERY_GENERATION_MISMATCH"
    assert isinstance(restored, Err)
    assert restored.error.code == "RECOVERY_GENERATION_MISMATCH"
    assert recovery.restore_count == 0


def test_recovery_checkpoint_binds_generation_before_first_capture() -> None:
    runtime_store = ServiceBackedRuntimeStore(
        observations=FakeObservations([observation(2, generation=1)]),
        geometry=None,
        controls=FakeControls([]),
        recovery=FakeRecovery(),
        poses=FakePoses(),
    )

    checkpoint = asyncio.run(runtime_store.create_recovery_snapshot())
    captured = asyncio.run(
        runtime_store.capture(RuntimeCaptureRequest(("robot.joint_position",)))
    )

    assert isinstance(checkpoint, Ok)
    assert checkpoint.value.basis.generation == 0
    assert isinstance(captured, Err)
    assert captured.error.code == "GENERATION_CHANGED"
    assert captured.error.generation == 1


@dataclass
class CrossGenerationRestore:
    async def create_snapshot(self):
        return Ok(
            ScenarioCheckpoint(
                "checkpoint-generation-0",
                observation(1, generation=0).basis,
            )
        )

    async def restore_snapshot(self, checkpoint: ScenarioCheckpoint):
        return Ok(observation(2, generation=1))


def test_recovery_result_must_match_checkpoint_generation() -> None:
    runtime_store = ServiceBackedRuntimeStore(
        observations=FakeObservations([]),
        geometry=None,
        controls=FakeControls([]),
        recovery=CrossGenerationRestore(),
        poses=FakePoses(),
    )
    checkpoint = ScenarioCheckpoint(
        "checkpoint-generation-0",
        observation(1, generation=0).basis,
    )

    restored = asyncio.run(runtime_store.restore_recovery_snapshot(checkpoint))
    recaptured = asyncio.run(
        runtime_store.capture(RuntimeCaptureRequest(("robot.joint_position",)))
    )

    assert isinstance(restored, Err)
    assert restored.error.code == "GENERATION_CHANGED"
    assert restored.error.generation == 1
    assert restored.error.reconcile_required is False
    assert isinstance(recaptured, Err)
    assert recaptured.error.code == "RUNTIME_STORE_STOPPING"


@dataclass
class BlockingRecovery:
    create_started: asyncio.Event
    create_released: asyncio.Event
    restore_started: asyncio.Event
    restore_released: asyncio.Event

    async def create_snapshot(self):
        self.create_started.set()
        await self.create_released.wait()
        return Ok(
            ScenarioCheckpoint(
                "checkpoint-generation-0",
                observation(1, generation=0).basis,
            )
        )

    async def restore_snapshot(self, checkpoint: ScenarioCheckpoint):
        self.restore_started.set()
        await self.restore_released.wait()
        return Ok(observation(2, generation=checkpoint.basis.generation))


def test_recovery_creation_blocks_control_submission() -> None:
    async def scenario():
        recovery = BlockingRecovery(
            asyncio.Event(),
            asyncio.Event(),
            asyncio.Event(),
            asyncio.Event(),
        )
        controls = FakeControls([])
        runtime_store = ServiceBackedRuntimeStore(
            observations=FakeObservations([observation(1)]),
            geometry=None,
            controls=controls,
            recovery=recovery,
            poses=FakePoses(),
        )
        captured = await runtime_store.capture(
            RuntimeCaptureRequest(("robot.joint_position",))
        )
        assert isinstance(captured, Ok)
        creating = asyncio.create_task(runtime_store.create_recovery_snapshot())
        await recovery.create_started.wait()
        submitted = await runtime_store.submit_control(intent())
        recovery.create_released.set()
        created = await creating
        return controls, submitted, created

    controls, submitted, created = asyncio.run(scenario())

    assert isinstance(submitted, Err)
    assert submitted.error.code == "RECOVERY_OPERATION_IN_FLIGHT"
    assert submitted.error.reconcile_required
    assert isinstance(created, Ok)
    assert controls.chunks == []


def test_stop_during_restore_reports_in_flight_recovery() -> None:
    async def scenario():
        recovery = BlockingRecovery(
            asyncio.Event(),
            asyncio.Event(),
            asyncio.Event(),
            asyncio.Event(),
        )
        runtime_store = ServiceBackedRuntimeStore(
            observations=FakeObservations([]),
            geometry=None,
            controls=FakeControls([]),
            recovery=recovery,
            poses=FakePoses(),
        )
        checkpoint = ScenarioCheckpoint(
            "checkpoint-generation-0",
            observation(1, generation=0).basis,
        )
        restoring = asyncio.create_task(
            runtime_store.restore_recovery_snapshot(checkpoint)
        )
        await recovery.restore_started.wait()
        stopped = await runtime_store.cancel_active_control("hold")
        recovery.restore_released.set()
        restored = await restoring
        return runtime_store, stopped, restored

    runtime_store, stopped, restored = asyncio.run(scenario())

    assert isinstance(stopped, Err)
    assert stopped.error.code == "RECOVERY_OPERATION_IN_FLIGHT"
    assert stopped.error.reconcile_required
    assert isinstance(restored, Err)
    assert restored.error.code == "RECOVERY_COMPLETED_DURING_STOP"
    assert not restored.error.reconcile_required
    recaptured = asyncio.run(
        runtime_store.capture(RuntimeCaptureRequest(("robot.joint_position",)))
    )
    assert isinstance(recaptured, Err)
    assert recaptured.error.code == "RUNTIME_STORE_STOPPING"


def test_unknown_restore_outcome_poison_stops_further_world_use() -> None:
    recovery = FakeRecovery(
        restore_error=RuntimeServiceError(
            "RECOVERY_TRANSPORT_FAILED",
            "restore response was lost",
            "recovery",
        )
    )
    runtime_store = ServiceBackedRuntimeStore(
        observations=FakeObservations([observation(1), observation(2)]),
        geometry=None,
        controls=FakeControls([]),
        recovery=recovery,
        poses=FakePoses(),
    )
    captured = asyncio.run(
        runtime_store.capture(RuntimeCaptureRequest(("robot.joint_position",)))
    )
    assert isinstance(captured, Ok)
    restored = asyncio.run(
        runtime_store.restore_recovery_snapshot(
            ScenarioCheckpoint("checkpoint-1", captured.value.observation.basis)
        )
    )
    recaptured = asyncio.run(
        runtime_store.capture(RuntimeCaptureRequest(("robot.joint_position",)))
    )

    assert isinstance(restored, Err)
    assert restored.error.code == "RECOVERY_TRANSPORT_FAILED"
    assert restored.error.reconcile_required
    assert isinstance(recaptured, Err)
    assert recaptured.error.code == "RUNTIME_STORE_STOPPING"
