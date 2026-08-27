from __future__ import annotations

import asyncio
import threading
from dataclasses import replace

from fastsim.api import ApplicationAuthority, ApplicationState
from fastsim.api.application import application_plan
from fastsim.api.snapshots import ApplicationSnapshot
from fastsim.application.services import ApplicationServiceGrant
from fastsim.plan import ExecutionPlan, FrozenDict, ScenarioPlan, content_digest, freeze
from fastsim.runtime import (
    BackendTick,
    CameraRgbFrame,
    RuntimeKernel,
    RuntimeOptions,
    RuntimeService,
    RuntimeState,
    SimulationQueryService,
)

from _fixtures import scene_values
from fastsim_plugin_interactive_debug import InteractiveDebugSession


class ReferenceBackend:
    """Portable in-memory physics clock for the FastSim application boundary."""

    def __init__(self) -> None:
        self.tick = 0

    def prepare(self, _plan: object, *, seed: int) -> BackendTick:
        del seed
        self.tick = 0
        return BackendTick(0, 0.0)

    def reset(self, *, seed: int) -> BackendTick:
        del seed
        self.tick = 0
        return BackendTick(0, 0.0)

    def step(self) -> BackendTick:
        self.tick += 1
        return BackendTick(self.tick, self.tick / 100.0)

    def read_observation(self, entity_id: str, provider_key: str) -> object:
        raise AssertionError(f"unexpected observation read: {entity_id}.{provider_key}")

    def close(self) -> None:
        return None


class ReferenceApplicationRoot:
    """Owner-loop root backed by a real RuntimeKernel and no simulator SDK."""

    def __init__(self, plan: ExecutionPlan, run_id: str) -> None:
        self.run_id = run_id
        self._plan = plan
        self._runtime = RuntimeService(
            RuntimeKernel(
                plan,
                ReferenceBackend(),
                run_id=run_id,
                options=RuntimeOptions(step_pacing_seconds=0.001),
            )
        )
        self._scene = ReferenceScene(self)
        self._simulation = SimulationQueryService(
            camera_rgb=self._camera_rgb,
            particle_fluid=self._particle_fluid,
        )

    @property
    def snapshot(self) -> ApplicationSnapshot:
        runtime = self._runtime.snapshot
        state = {
            RuntimeState.NEW: ApplicationState.NEW,
            RuntimeState.READY: ApplicationState.READY,
            RuntimeState.RUNNING: ApplicationState.RUNNING,
            RuntimeState.PAUSED: ApplicationState.PAUSED,
            RuntimeState.STOPPED: ApplicationState.STOPPED,
            RuntimeState.FAILED: ApplicationState.FAILED,
            RuntimeState.CLOSED: ApplicationState.CLOSED,
        }.get(runtime.state)
        if state is None:
            raise AssertionError(f"reference root published transient runtime state {runtime.state}")
        return ApplicationSnapshot(
            run_id=self.run_id,
            plan_digest=self._plan.digest,
            state=state,
            runtime=runtime,
            plugins=None,
            failures=(),
            application_thread_id=threading.get_ident(),
        )

    async def snapshot_async(self) -> ApplicationSnapshot:
        return self.snapshot

    async def plugin_status_async(self) -> None:
        return None

    async def plugin_events_async(self) -> tuple[object, ...]:
        return ()

    async def application_services_async(self) -> ApplicationServiceGrant:
        return ApplicationServiceGrant(
            authority=ApplicationAuthority.READ_ONLY,
            control=None,
            targets=None,
            descriptors=(),
            scene=self._scene,
            frames=object(),
            geometry=object(),
        )

    async def simulation_query_async(self) -> SimulationQueryService:
        return self._simulation

    def _camera_rgb(self, entity_id: str, _timeout: float | None) -> CameraRgbFrame:
        runtime = self._runtime.snapshot
        return CameraRgbFrame(
            run_id=self.run_id,
            generation=runtime.generation,
            sim_tick=runtime.tick,
            sim_time_s=runtime.sim_time_seconds,
            entity_id=entity_id,
            width_px=2,
            height_px=1,
            data=bytes(range(6)),
        )

    def _particle_fluid(self, _entity_id: str, _timeout: float | None):
        raise NotImplementedError("reference application test does not expose fluids")

    async def prepare(self, timeout: float | None = None) -> ApplicationSnapshot:
        self._runtime.prepare(timeout)
        return self.snapshot

    async def start(self, timeout: float | None = None) -> ApplicationSnapshot:
        self._runtime.start(timeout)
        return self.snapshot

    async def pause(self, timeout: float | None = None) -> ApplicationSnapshot:
        self._runtime.pause(timeout)
        return self.snapshot

    async def resume(self, timeout: float | None = None) -> ApplicationSnapshot:
        self._runtime.resume(timeout)
        return self.snapshot

    async def single_step(self, timeout: float | None = None) -> ApplicationSnapshot:
        self._runtime.single_step(timeout)
        return self.snapshot

    async def reset(self, timeout: float | None = None) -> ApplicationSnapshot:
        self._runtime.reset(timeout)
        return self.snapshot

    async def stop(self, timeout: float | None = None) -> ApplicationSnapshot:
        self._runtime.stop(timeout)
        return self.snapshot

    async def close(self, timeout: float | None = None) -> ApplicationSnapshot:
        self._runtime.close(timeout)
        return self.snapshot


class ReferenceScene:
    def __init__(self, root: ReferenceApplicationRoot) -> None:
        self._root = root

    def catalog(self, _query: object = None) -> object:
        runtime = self._root._runtime.snapshot
        catalog, _ = scene_values(tick=runtime.tick, generation=runtime.generation)
        return replace(catalog, run_id=self._root.run_id, plan_digest=self._root._plan.digest)

    def state(self, _query: object = None) -> object:
        runtime = self._root._runtime.snapshot
        _, state = scene_values(tick=runtime.tick, generation=runtime.generation)
        return replace(state, run_id=self._root.run_id)


def _plan() -> ExecutionPlan:
    scenario = ScenarioPlan(
        schema="fastsim-scenario-plan/1",
        source=FrozenDict({"authoring_path": "scenario", "kind": "inline"}),
        scene=FrozenDict(),
        behavior=None,
        evaluation=None,
        digest=content_digest(
            {
                "behavior": None,
                "evaluation": None,
                "scene": {},
                "schema": "fastsim-scenario-plan/1",
            }
        ),
    )
    provisional = ExecutionPlan(
        schema="fastsim-execution-plan/2",
        name="interactive-debug-reference",
        backend="reference",
        runtime=freeze({"physics_hz": 100.0, "seed": 7}),
        scenario=scenario,
        entities=FrozenDict(),
        control=freeze({"default_robot": None, "precedence": []}),
        plugins=FrozenDict(),
        components=(),
        provenance=FrozenDict(),
        authoring_sha256="a" * 64,
        effective_sha256="b" * 64,
        digest="0" * 64,
    )
    return replace(
        provisional,
        digest=content_digest(provisional.to_dict(include_digest=False, portable=True)),
    )


def test_application_session_runs_on_fastsim_reference_backend(monkeypatch) -> None:
    roots: list[ReferenceApplicationRoot] = []

    async def open_reference(plan: ExecutionPlan, *, run_id: str, **options: object) -> ReferenceApplicationRoot:
        assert options["application_enabled"] is True
        assert options["application_planning_reads"] is True
        assert str(options["application_authority"]) == "read_only"
        root = ReferenceApplicationRoot(plan, run_id)
        roots.append(root)
        return root

    monkeypatch.setattr("fastsim.api.application.CompositionRoot.open_plan", open_reference)

    async def exercise() -> None:
        application = application_plan(_plan(), authority="read_only", planning_reads=True)
        async with application:
            await application.prepare()
            debug = InteractiveDebugSession(application)
            debug.add_watch("tick", "/application/runtime/tick")
            debug.add_breakpoint("tick_started", watch="tick", operator="ge", expected=1, action="pause")
            attached = await debug.attach()
            assert attached.application_state == "ready"

            await application.start()
            await asyncio.sleep(0.01)
            paused = await debug.refresh(source="reference_backend")
            assert paused.application_state == "paused"
            assert paused.tick is not None and paused.tick >= 1
            assert paused.breakpoint_hits[-1].name == "tick_started"
            assert (await debug.inspect_object("box")).kind == "object"
            assert (await debug.inspect_articulation("door")).kind == "articulation"
            assert (await debug.inspect_robot("robot")).kind == "robot"
            screenshot = await debug.request_screenshot("sensors.overview")
            assert screenshot.rgb24 == bytes(range(6))
            assert screenshot.metadata.entity_id == "sensors.overview"

            stepped = await debug.step(3)
            assert stepped.tick == paused.tick + 3
            await debug.resume()
            await debug.pause()
            reset = await debug.reset(confirm=True)
            assert reset.generation == 2
            stopped = await debug.stop(confirm=True)
            assert stopped.application_state == "stopped"
            await debug.close()

        closed = await application.close()
        assert closed is not None
        assert closed.state is ApplicationState.CLOSED

    asyncio.run(exercise())
    assert len(roots) == 1
