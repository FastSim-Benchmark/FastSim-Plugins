from __future__ import annotations

import threading
from contextlib import suppress
from types import SimpleNamespace

from fastsim.control import (
    ActuatorResource,
    ChunkStartMode,
    ChunkStatus,
    ChunkTiming,
    CommandSpaceId,
    ControlChunk,
    ControlFrame,
    ControllerId,
    ControlTrack,
    ResourceGroupId,
    ResourceSet,
    SessionPolicy,
    WorldDependencyStamp,
)
from fastsim.control.authority import ControlAuthorityDriver
from fastsim.control.controllers import default_passthrough_registry
from fastsim.control.executor import ControlChunkExecutor
from fastsim.control.service import ControlService
from fastsim.runtime import BackendTick, EntityId, RuntimeKernel


class _Backend:
    def __init__(self) -> None:
        self.tick = 0
        self.sim_time = 0.0

    def prepare(self, plan: object, *, seed: int) -> BackendTick:
        del plan, seed
        return BackendTick(0, 0.0)

    def reset(self, *, seed: int) -> BackendTick:
        del seed
        self.tick = 0
        self.sim_time = 0.0
        return BackendTick(0, 0.0)

    def step(self) -> BackendTick:
        self.tick += 1
        self.sim_time += 0.01
        return BackendTick(self.tick, self.sim_time)

    def read_observation(self, entity_id: str, provider_key: str) -> object:
        raise AssertionError(f"unexpected observation read {entity_id}:{provider_key}")

    def close(self) -> None:
        pass


class _DependencyProvider:
    def current(self, *, generation: int, scopes: tuple[str, ...]) -> WorldDependencyStamp:
        return WorldDependencyStamp(
            generation,
            "scene-static",
            "collision-static",
            tuple((scope, f"revision-{scope}") for scope in scopes),
        )


class _Actuation:
    def __init__(self) -> None:
        self.frames: list[object] = []
        self.terminals: list[object] = []
        self.thread_ids: list[int] = []

    def apply_control(self, frame: object) -> None:
        self.thread_ids.append(threading.get_ident())
        self.frames.append(frame)

    def apply_terminal(self, resources: object, policy: object) -> None:
        self.thread_ids.append(threading.get_ident())
        self.terminals.append((resources, policy))

    def controller_converged(self, controller: object, resource: object) -> bool:
        del controller, resource
        return False


def _track(resource: ActuatorResource, value: float) -> ControlTrack:
    return ControlTrack(
        track_id=f"arm-{value}",
        resource=resource,
        controller=ControllerId("joint.passthrough@1"),
        command_space=CommandSpaceId("joint.position@1"),
        frames=(
            ControlFrame(0.0, ("joint1",), (value,), ("rad",)),
            ControlFrame(1.0, ("joint1",), (value,), ("rad",)),
        ),
    )


def test_absolute_replay_challenger_preempts_only_when_recorded_sim_time_is_due() -> None:
    backend = _Backend()
    actuation = _Actuation()
    holder: dict[str, RuntimeKernel] = {}
    executor = ControlChunkExecutor(
        "run-replay-absolute",
        controller_registry=default_passthrough_registry(),
        dependency_provider=_DependencyProvider(),
        authority_submitter=lambda command, **kwargs: holder["runtime"].submit_authority(command, **kwargs),
    )
    runtime = RuntimeKernel(
        SimpleNamespace(runtime={"seed": 17, "physics_hz": 100.0}),
        backend,
        run_id="run-replay-absolute",
        authority_participants=(ControlAuthorityDriver(executor, actuation).participant_spec(),),
    )
    holder["runtime"] = runtime
    executor.request_start().result(1.0)
    runtime.prepare(timeout=1.0)
    runtime.start(timeout=1.0)
    runtime.pause(timeout=1.0)
    runtime.reset(timeout=1.0)

    resource = ActuatorResource(EntityId("robots.droid"), ResourceGroupId("arm"))
    session = ControlService(executor).bind_session_factory(
        SessionPolicy(
            principal_id="plugin:replay",
            source_id="replay",
            allowed_resources=ResourceSet((resource,)),
            observation_channels=(),
            precedence_tier=0,
        )
    ).open_session()
    try:
        first_context = session.observe(timeout=1.0)
        incumbent = session.submit(
            ControlChunk(
                run_id="run-replay-absolute",
                chunk_id="replay-incumbent",
                session_id=session.session_id,
                generation=first_context.generation,
                dependency=first_context.dependency,
                observation=first_context.observation_ref,
                tracks=(_track(resource, 1.0),),
            )
        )
        incumbent.wait_admitted(timeout=1.0)
        runtime.single_step(timeout=1.0)

        challenger_context = session.observe(timeout=1.0)
        due_time = challenger_context.observation_ref.sim_time_s + 0.05
        challenger = session.submit(
            ControlChunk(
                run_id="run-replay-absolute",
                chunk_id="replay-challenger",
                session_id=session.session_id,
                generation=challenger_context.generation,
                dependency=challenger_context.dependency,
                observation=challenger_context.observation_ref,
                tracks=(_track(resource, 9.0),),
                timing=ChunkTiming(
                    start_mode=ChunkStartMode.ABSOLUTE_SIM_TIME,
                    start_sim_time_s=due_time,
                ),
            )
        )
        challenger.wait_admitted(timeout=1.0)
        assert executor.arbitration_snapshot.waiters[0].waiting_reason == "waiting_for_start_time"
        assert all(frame.commands[0].values == (1.0,) for frame in actuation.frames)

        while backend.sim_time + 0.01 < due_time - 1e-12:
            runtime.single_step(timeout=1.0)
            assert not incumbent.execution.done
            assert not challenger.execution.done
            assert all(frame.commands[0].values == (1.0,) for frame in actuation.frames)
            reason = executor.arbitration_snapshot.waiters[0].waiting_reason
            if backend.sim_time + 0.01 < due_time - 1e-12:
                assert reason == "waiting_for_start_time"
            else:
                assert reason == "waiting_for_self_preemption_boundary"

        assert backend.sim_time < due_time
        runtime.single_step(timeout=1.0)
        incumbent_result = incumbent.wait_result(timeout=1.0)
        assert incumbent_result.status is ChunkStatus.PREEMPTED
        assert incumbent_result.finished_tick == runtime.snapshot.tick
        assert backend.sim_time >= due_time
        assert not challenger.execution.done
        assert actuation.frames[-1].commands[0].values == (9.0,)
    finally:
        with suppress(Exception):
            session.close(timeout=1.0)
        with suppress(Exception):
            runtime.close(timeout=1.0)
        with suppress(Exception):
            executor.request_close().result(1.0)
