from __future__ import annotations

import asyncio
from dataclasses import dataclass, replace
from types import MappingProxyType

from fastsim.api.scene import (
    ArticulationDescriptor,
    ArticulationState,
    EntityDescriptor,
    EntityState,
    JointDescriptor,
    LinkDescriptor,
    LinkState,
    Pose,
    SceneCatalogSnapshot,
    SceneStateSnapshot,
    Twist,
)
from fastsim.plan import FrozenDict, freeze
from fastsim.plugins import PluginBinding, PluginRuntimeContext, PluginServices


def config(
    *,
    enabled: bool = False,
    events: int = 8,
    states: int = 8,
    hits: int = 8,
    lifecycle: bool = True,
    plugin_events: bool = True,
    scene: bool = True,
    watches: dict[str, object] | None = None,
    breakpoints: dict[str, object] | None = None,
) -> dict[str, object]:
    return {
        "enabled": enabled,
        "history": {"events": events, "states": states, "breakpoint_hits": hits},
        "streams": {
            "lifecycle": lifecycle,
            "plugin_events": plugin_events,
            "scene": scene,
            "queue_capacity": 8,
            "max_item_bytes": 4096,
        },
        "watches": watches or {},
        "breakpoints": breakpoints or {},
    }


def binding(config_value: dict[str, object]) -> PluginBinding:
    component = freeze(
        {
            "identity": "plugin://fastsim/interactive-debug",
            "version": "0.1.2",
            "variant": "*",
            "manifest_sha256": "a" * 64,
        }
    )
    empty = freeze({})
    config_frozen = freeze(config_value)
    assert isinstance(component, FrozenDict)
    assert isinstance(empty, FrozenDict)
    assert isinstance(config_frozen, FrozenDict)
    return PluginBinding(
        instance="debug",
        component=component,
        role="interface",
        requirements=empty,
        bindings=empty,
        access=empty,
        session=empty,
        config=config_frozen,
    )


def context(config_value: dict[str, object], services: PluginServices) -> PluginRuntimeContext:
    return PluginRuntimeContext(
        run_id="run-1",
        plan_digest="b" * 64,
        binding=binding(config_value),
        services=services,
    )


def scene_values(*, position: float = 0.0, tick: int = 0, generation: int = 1):
    identity_pose = Pose("world", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    identity_twist = Twist("world", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    entities = (
        EntityDescriptor("box", "box", "object", True, "object://example/box", "1.0.0"),
        EntityDescriptor(
            "door",
            "door",
            "articulation",
            True,
            "articulation://example/door",
            "1.0.0",
            link_ids=("door/frame", "door/panel"),
            frame_ids=("door/frame_ref", "door/hinge_frame", "door/panel_ref"),
        ),
        EntityDescriptor(
            "robot",
            "robot",
            "robot",
            True,
            "robot://example/arm",
            "1.0.0",
            link_ids=("robot/base", "robot/tool"),
            frame_ids=("robot/base_frame", "robot/joint_frame", "robot/tool_frame"),
            control_resource_groups=("arm",),
        ),
    )
    links = (
        LinkDescriptor("door/frame", "door", "frame", "door/frame_ref"),
        LinkDescriptor(
            "door/panel",
            "door",
            "panel",
            "door/panel_ref",
            parent_link_id="door/frame",
        ),
        LinkDescriptor("robot/base", "robot", "base", "robot/base_frame"),
        LinkDescriptor(
            "robot/tool",
            "robot",
            "tool",
            "robot/tool_frame",
            parent_link_id="robot/base",
        ),
    )
    door_joint = JointDescriptor(
        "door/hinge",
        "hinge",
        "door/frame",
        "door/panel",
        "revolute",
        "door/hinge_frame",
        (0.0, 0.0, 1.0),
        "rad",
        0.0,
        2.0,
    )
    robot_joint = JointDescriptor(
        "robot/joint",
        "joint",
        "robot/base",
        "robot/tool",
        "revolute",
        "robot/joint_frame",
        (0.0, 0.0, 1.0),
        "rad",
        -1.0,
        1.0,
    )
    catalog = SceneCatalogSnapshot(
        run_id="run-1",
        plan_digest="b" * 64,
        generation=generation,
        catalog_revision=1,
        content_sha256="c" * 64,
        entities=entities,
        links=links,
        articulations=(
            ArticulationDescriptor("door", (door_joint,)),
            ArticulationDescriptor("robot", (robot_joint,)),
        ),
    )
    state = SceneStateSnapshot(
        run_id="run-1",
        generation=generation,
        sim_tick=tick,
        sim_time_s=tick * 0.01,
        sequence=tick + 1,
        captured_monotonic_ns=tick + 1,
        world_revision=tick + 1,
        catalog_revision=1,
        catalog_content_sha256="c" * 64,
        attachment_revision=1,
        entity_states=(
            EntityState("box", identity_pose, identity_twist),
            EntityState("door", identity_pose, identity_twist),
            EntityState("robot", identity_pose, identity_twist),
        ),
        link_states=(
            LinkState("door/frame", identity_pose, identity_twist),
            LinkState("door/panel", identity_pose, identity_twist),
            LinkState("robot/base", identity_pose, identity_twist),
            LinkState("robot/tool", identity_pose, identity_twist),
        ),
        articulation_states=(
            ArticulationState("door", ("door/hinge",), (position,), (0.0,), ("rad",), ("rad/s",)),
            ArticulationState("robot", ("robot/joint",), (position,), (0.0,), ("rad",), ("rad/s",)),
        ),
        attachments=(),
    )
    return catalog, state


class QueueSubscription:
    def __init__(self) -> None:
        self.queue: asyncio.Queue[object] = asyncio.Queue()
        self.closed = False
        self.dropped = 0

    async def get_async(self, timeout: float | None = None) -> object:
        if timeout is None:
            return await self.queue.get()
        return await asyncio.wait_for(self.queue.get(), timeout)

    def get(self, timeout: float | None = None) -> object:
        raise AssertionError("tests use the application-loop async read")

    def close(self) -> None:
        self.closed = True


class RunInfoService:
    service_id = "fastsim.run.info@1"

    def get(self) -> object:
        return RunInfo("run-1", "b" * 64, "test", "pybullet")


@dataclass(frozen=True)
class RunInfo:
    run_id: str
    plan_digest: str
    name: str
    backend: str


class LifecycleService:
    service_id = "fastsim.run.lifecycle@1"

    def __init__(self) -> None:
        self.subscription = QueueSubscription()
        self.snapshot = MappingProxyType(
            {"state": "ready", "runtime": MappingProxyType({"state": "ready", "generation": 1, "tick": 0})}
        )
        self.requests: list[object] = []

    def subscribe(self, **_: object) -> QueueSubscription:
        return self.subscription

    def request_completion(self, request: object) -> object:
        self.requests.append(request)
        return CompletionReceipt(request.request_id, True)  # type: ignore[attr-defined]


@dataclass(frozen=True)
class CompletionReceipt:
    request_id: str
    won: bool


class EventSubscribeService:
    service_id = "fastsim.event.subscribe@1"

    def __init__(self) -> None:
        self.subscription = QueueSubscription()

    def subscribe(self, **_: object) -> QueueSubscription:
        return self.subscription


class EventPublishService:
    service_id = "fastsim.event.publish@1"

    def __init__(self) -> None:
        self.events: list[tuple[str, object]] = []

    def publish(self, topic: str, payload: object = None) -> object:
        self.events.append((topic, payload))
        return {"topic": topic}


class SceneService:
    service_id = "fastsim.scene.query@3"

    def __init__(self) -> None:
        self.position = 0.0
        self.tick = 0
        self.catalog_revision = 1
        self.catalog_digest = "c" * 64
        self.subscription = QueueSubscription()
        self.catalog_calls = 0
        self.state_calls = 0
        self.catalog_queries: list[object] = []
        self.state_queries: list[object] = []
        self.subscription_query: object = None

    def catalog(self, query: object = None) -> object:
        self.catalog_calls += 1
        self.catalog_queries.append(query)
        catalog = scene_values(position=self.position, tick=self.tick)[0]
        return replace(
            catalog,
            catalog_revision=self.catalog_revision,
            content_sha256=self.catalog_digest,
        )

    def state(self, query: object = None) -> object:
        self.state_calls += 1
        self.state_queries.append(query)
        state = scene_values(position=self.position, tick=self.tick)[1]
        return replace(
            state,
            catalog_revision=self.catalog_revision,
            catalog_content_sha256=self.catalog_digest,
        )

    def subscribe(self, query: object = None, capacity: int = 16) -> QueueSubscription:
        del capacity
        self.subscription_query = query
        return self.subscription


def service_catalog() -> tuple[
    PluginServices,
    RunInfoService,
    LifecycleService,
    EventSubscribeService,
    EventPublishService,
    SceneService,
]:
    info = RunInfoService()
    lifecycle = LifecycleService()
    events = EventSubscribeService()
    publish = EventPublishService()
    scene = SceneService()
    services = PluginServices(
        {
            "run.info": info,
            "run.lifecycle": lifecycle,
            "event.subscribe": events,
            "event.publish": publish,
            "scene.query": scene,
        }
    )
    return services, info, lifecycle, events, publish, scene
