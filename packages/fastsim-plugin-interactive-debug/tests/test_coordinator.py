from __future__ import annotations

import asyncio
from dataclasses import dataclass

import pytest
from fastsim.api.scene import SceneQuery

from _fixtures import scene_values
from fastsim_plugin_interactive_debug import (
    BreakpointAction,
    DebugActionRejectedError,
    DebugCapabilityUnavailableError,
    InteractiveDebugSession,
)


@dataclass(frozen=True)
class RuntimeSnapshot:
    state: str
    tick: int
    sim_time_seconds: float
    generation: int


@dataclass(frozen=True)
class ApplicationSnapshot:
    run_id: str
    plan_digest: str
    state: str
    runtime: RuntimeSnapshot
    failures: tuple[object, ...] = ()


@dataclass(frozen=True)
class PluginEvent:
    instance: str
    sequence: int
    topic: str


@dataclass(frozen=True)
class CameraFrame:
    run_id: str
    generation: int
    sim_tick: int
    sim_time_s: float
    entity_id: str
    width_px: int
    height_px: int
    data: bytes
    dtype: str = "uint8"
    encoding: str = "rgb24"


class ApplicationScene:
    def __init__(self, application: FakeApplication) -> None:
        self.application = application
        self.catalog_calls = 0
        self.state_calls = 0
        self.catalog_queries: list[object] = []
        self.state_queries: list[object] = []

    async def catalog(self, query: object = None) -> object:
        if self.application.state == "stopped":
            raise AssertionError("scene reads are revoked after stop")
        self.catalog_calls += 1
        self.catalog_queries.append(query)
        return scene_values(
            position=self.application.position,
            tick=self.application.tick,
            generation=self.application.generation,
        )[0]

    async def state(self, query: object = None) -> object:
        if self.application.state == "stopped":
            raise AssertionError("scene reads are revoked after stop")
        self.state_calls += 1
        self.state_queries.append(query)
        return scene_values(
            position=self.application.position,
            tick=self.application.tick,
            generation=self.application.generation,
        )[1]


class FakeApplication:
    def __init__(self) -> None:
        self.state = "ready"
        self.tick = 0
        self.generation = 1
        self.position = 0.0
        self.pause_count = 0
        self.close_count = 0
        self.scene = ApplicationScene(self)
        self.events = (PluginEvent("model", 1, "ready"),)

    async def snapshot(self) -> ApplicationSnapshot:
        return ApplicationSnapshot(
            "run-1",
            "b" * 64,
            self.state,
            RuntimeSnapshot(self.state, self.tick, self.tick * 0.01, self.generation),
        )

    async def pause(self, timeout: float | None = None) -> ApplicationSnapshot:
        del timeout
        self.pause_count += 1
        self.state = "paused"
        return await self.snapshot()

    async def resume(self, timeout: float | None = None) -> ApplicationSnapshot:
        del timeout
        self.state = "running"
        return await self.snapshot()

    async def single_step(self, timeout: float | None = None) -> ApplicationSnapshot:
        del timeout
        if self.state != "paused":
            raise RuntimeError("single_step requires paused state")
        self.tick += 1
        self.position += 0.25
        return await self.snapshot()

    async def reset(self, timeout: float | None = None) -> ApplicationSnapshot:
        del timeout
        self.generation += 1
        self.tick = 0
        self.position = 0.0
        return await self.snapshot()

    async def stop(self, timeout: float | None = None) -> ApplicationSnapshot:
        del timeout
        self.state = "stopped"
        return await self.snapshot()

    async def close(self) -> None:
        self.close_count += 1

    async def plugin_events(self) -> tuple[PluginEvent, ...]:
        return self.events

    async def camera_rgb(self, entity_id: str, timeout: float | None = None) -> CameraFrame:
        del timeout
        return CameraFrame("run-1", self.generation, self.tick, self.tick * 0.01, entity_id, 2, 1, bytes(range(6)))


def test_session_coordinates_lifecycle_breakpoints_inspection_and_screenshot() -> None:
    async def exercise() -> None:
        application = FakeApplication()
        session = InteractiveDebugSession(application, event_history=4, state_history=3, breakpoint_history=2)
        session.add_watch("joint", "/scene/entities/robot/articulation/state/positions/0")
        session.add_breakpoint(
            "joint_limit",
            watch="joint",
            operator="ge",
            expected=0.5,
            action=BreakpointAction.PAUSE,
        )

        attached = await session.attach()
        assert attached.application_state == "ready"
        assert attached.tick == 0
        assert session.event_history[0].source == "plugin"
        assert application.scene.catalog_calls == 1
        assert application.scene.state_calls == 1
        query = application.scene.state_queries[0]
        assert type(query) is SceneQuery
        assert query.entity_ids == ("robot",)

        application.state = "running"
        application.position = 0.5
        application.tick = 1
        status = await session.refresh()
        assert application.scene.catalog_calls == 1
        assert application.scene.state_calls == 2
        assert application.state == "paused"
        assert application.pause_count == 1
        assert status.breakpoint_hits[-1].name == "joint_limit"

        await session.resume()
        assert application.state == "running"
        await session.pause()
        stepped = await session.step(2)
        assert stepped.tick == 3
        assert len(session.state_history) == 3

        assert (await session.inspect_object("box")).kind == "object"
        assert (await session.inspect_articulation("door")).kind == "articulation"
        assert (await session.inspect_robot("robot")).articulation is not None
        screenshot = await session.request_screenshot("camera")
        assert screenshot.metadata.width == 2
        assert screenshot.metadata.byte_length == 6
        assert len(screenshot.metadata.sha256) == 64
        assert screenshot.rgb24 == bytes(range(6))

        evidence = await session.capture_evidence(camera_entity_id="camera")
        assert evidence.status.tick == 3
        assert evidence.watches[0].name == "joint"
        assert evidence.breakpoint_hits[-1].name == "joint_limit"
        assert evidence.states[-1].source == "evidence"
        assert evidence.screenshot is not None
        assert evidence.screenshot.metadata.entity_id == "camera"

        with pytest.raises(DebugActionRejectedError, match="confirm=True"):
            await session.reset()
        reset = await session.reset(confirm=True)
        assert reset.generation == 2
        with pytest.raises(DebugActionRejectedError, match="confirm=True"):
            await session.stop()
        stopped = await session.stop(confirm=True)
        assert stopped.application_state == "stopped"

        await session.close()
        assert application.close_count == 0

    asyncio.run(exercise())


def test_monitor_is_bounded_idempotent_and_does_not_own_application() -> None:
    async def exercise() -> None:
        application = FakeApplication()
        session = InteractiveDebugSession(application, monitor_interval_s=0.01)
        first = await session.start_monitoring()
        second = await session.start_monitoring()
        assert first.monitoring and second.monitoring
        await asyncio.sleep(0.03)
        assert application.scene.catalog_calls == 0
        assert application.scene.state_calls == 0
        closed = await session.close()
        assert not closed.monitoring
        assert application.close_count == 0

    asyncio.run(exercise())


def test_full_scene_history_is_explicit_and_caches_static_catalog() -> None:
    async def exercise() -> None:
        application = FakeApplication()
        session = InteractiveDebugSession(application, full_scene_history=True)
        await session.attach()
        await session.refresh()
        assert application.scene.catalog_calls == 1
        assert application.scene.state_calls == 2
        query = application.scene.state_queries[0]
        assert type(query) is SceneQuery
        assert query.entity_ids == ()
        assert session.state_history[-1].payload["scene"] is not None
        await session.close()

    asyncio.run(exercise())


def test_unavailable_application_capabilities_fail_explicitly() -> None:
    async def exercise() -> None:
        session = InteractiveDebugSession(object())
        with pytest.raises(DebugCapabilityUnavailableError) as caught:
            await session.attach()
        assert caught.value.capability == "snapshot"
        with pytest.raises(DebugCapabilityUnavailableError) as caught:
            await session.inspect_entity("robot")
        assert caught.value.capability == "scene.query"
        with pytest.raises(DebugCapabilityUnavailableError) as caught:
            await session.request_screenshot("camera")
        assert caught.value.capability == "camera_rgb"

    asyncio.run(exercise())


def test_step_count_is_bounded_before_application_call() -> None:
    async def exercise() -> None:
        session = InteractiveDebugSession(FakeApplication())
        with pytest.raises(DebugActionRejectedError) as caught:
            await session.step(0)
        assert caught.value.code == "INVALID_STEP_COUNT"

    asyncio.run(exercise())
