from __future__ import annotations

import asyncio
from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np
import pytest
from fastsim.api.geometry import (
    CollisionFilterMetadata,
    GeometryCatalogEntry,
    GeometryDType,
    GeometryMotionClass,
    GeometryPurpose,
    GeometryRepresentation,
    InlineBox,
    MeshResourceSchema,
)
from fastsim.api.scene import Pose
from fastsim.control import ControlAuditKind
from fastsim.plan import FrozenDict, freeze
from fastsim.plugins import PluginBinding, PluginRuntimeContext, PluginServices, PluginStopReason

from fastsim_plugin_visualizer import VisualizerLifecycle, VisualizerPlugin
from fastsim_plugin_visualizer.config import parse_config
from fastsim_plugin_visualizer.plugin import _bounded_visualization_snapshot


class VisualizationService:
    service_id = "fastsim.visualization@1"

    def __init__(self) -> None:
        self.published: list[tuple[object, ...]] = []
        self.cleared: list[dict[str, object]] = []
        self.metrics: list[tuple[str, dict[str, float], dict[str, object]]] = []
        self.publish_options: list[dict[str, object]] = []

    def snapshot(self) -> object:
        return SimpleNamespace(active_primitives=(), metric_samples=(), events=())

    def publish(self, values: tuple[object, ...], **kwargs: object) -> object:
        self.published.append(values)
        self.publish_options.append(dict(kwargs))
        return SimpleNamespace(accepted_count=len(values))

    def clear(self, **kwargs: object) -> object:
        self.cleared.append(dict(kwargs))
        return SimpleNamespace(cleared_count=0)

    def metric(self, series_id: str, values: dict[str, float], **kwargs: object) -> object:
        self.metrics.append((series_id, values, dict(kwargs)))
        return SimpleNamespace(sequence=len(self.metrics))


class GeometryService:
    service_id = "fastsim.scene.geometry@2"

    def __init__(self) -> None:
        entry = GeometryCatalogEntry(
            geometry_id="robot/link/collision",
            entity_id="robot",
            link_id="robot/link",
            purpose=GeometryPurpose.COLLISION,
            representation=GeometryRepresentation.BOX,
            local_pose=Pose("robot/link", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
            scale_xyz=(1.0, 1.0, 1.0),
            motion_class=GeometryMotionClass.DYNAMIC,
            collision_filter=CollisionFilterMetadata("robot", ("world",)),
            provenance_sha256="a" * 64,
            inline=InlineBox((0.4, 0.2, 0.1)),
        )
        transform = SimpleNamespace(
            geometry_id=entry.geometry_id,
            world_pose=Pose("world", (1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0)),
        )
        self._catalog = SimpleNamespace(entries=(entry,))
        self._transforms = SimpleNamespace(world_frame_id="world", transforms=(transform,))

    def catalog(self) -> object:
        return self._catalog

    def transforms(self) -> object:
        return self._transforms


class MeshGeometryService:
    service_id = "fastsim.scene.geometry@2"

    def __init__(self) -> None:
        schema = MeshResourceSchema(
            GeometryDType.FLOAT32,
            (3, 3),
            GeometryDType.UINT32,
            (1, 3),
        )
        vertices = np.asarray(((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)), dtype="<f4")
        indices = np.asarray(((0, 1, 2),), dtype="<u4")
        self.payload = vertices.tobytes() + indices.tobytes()
        self.schema = schema
        self.closed = False
        entry = SimpleNamespace(
            geometry_id="object/mesh/collision",
            resource_id="resource.object_mesh",
            sha256="d" * 64,
            representation=GeometryRepresentation.TRIANGLE_MESH,
            scale_xyz=(0.5, 0.75, 1.25),
            inline=None,
        )
        transform = SimpleNamespace(
            geometry_id=entry.geometry_id,
            world_pose=Pose("world", (1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0)),
        )
        self._catalog = SimpleNamespace(entries=(entry,))
        self._transforms = SimpleNamespace(world_frame_id="world", transforms=(transform,))

    def catalog(self) -> object:
        return self._catalog

    def transforms(self) -> object:
        return self._transforms

    async def resolve(self, geometry_id: str, representation: object) -> object:
        assert geometry_id == "object/mesh/collision"
        assert representation is GeometryRepresentation.TRIANGLE_MESH
        owner = self

        class Lease:
            descriptor = SimpleNamespace(schema=owner.schema, byte_size=len(owner.payload))

            def read(self, offset: int = 0, length: int | None = None) -> bytes:
                return owner.payload[offset:] if length is None else owner.payload[offset : offset + length]

            def close(self) -> None:
                owner.closed = True

        return Lease()


@dataclass(frozen=True)
class _VisualizationSnapshot:
    metric_samples: tuple[object, ...]
    events: tuple[object, ...]


def _binding(config: dict[str, object]) -> PluginBinding:
    component = freeze(
        {
            "identity": "plugin://fastsim/visualizer",
            "version": "0.1.2",
            "variant": "*",
            "manifest_sha256": "b" * 64,
        }
    )
    empty = freeze({})
    frozen_config = freeze(config)
    assert isinstance(component, FrozenDict)
    assert isinstance(empty, FrozenDict)
    assert isinstance(frozen_config, FrozenDict)
    return PluginBinding(
        instance="visualizer",
        component=component,
        role="interface",
        requirements=empty,
        bindings=empty,
        access=empty,
        session=empty,
        config=frozen_config,
    )


def _config(*, enabled: bool, planning_geometry: bool = False, telemetry: bool = False) -> dict[str, object]:
    return {
        "enabled": enabled,
        "native": {
            "enabled": True,
            "planning_geometry": planning_geometry,
            "geometry_update_hz": 2.0,
            "max_geometry_items": 2_000,
            "geometry_color_rgba": [0.12, 0.72, 1.0, 0.35],
        },
        "telemetry": {
            "enabled": telemetry,
            "sample_hz": 10.0,
            "history_seconds": 600.0,
            "max_series": 256,
        },
    }


@pytest.mark.asyncio
async def test_disabled_visualizer_has_zero_service_or_task_activity() -> None:
    binding = _binding(_config(enabled=False))
    plugin = VisualizerPlugin(binding)
    context = PluginRuntimeContext("run-1", "c" * 64, binding, PluginServices())

    await plugin.prepare(context)
    await plugin.start()

    assert plugin.status.lifecycle is VisualizerLifecycle.STARTED
    assert not plugin.status.enabled
    await plugin.stop(PluginStopReason.COMPLETED)
    await plugin.close()
    assert plugin.status.lifecycle is VisualizerLifecycle.CLOSED


@pytest.mark.asyncio
async def test_stop_allows_web_server_to_finish_gracefully() -> None:
    binding = _binding(_config(enabled=True))
    visualization = VisualizationService()
    plugin = VisualizerPlugin(binding)
    await plugin.prepare(
        PluginRuntimeContext(
            "run-1",
            "c" * 64,
            binding,
            PluginServices({"visualization": visualization}),
        )
    )
    release = asyncio.Event()

    class Web:
        def request_stop(self) -> None:
            release.set()

    async def serve() -> None:
        await release.wait()

    web_task = asyncio.create_task(serve(), name="fastsim-visualizer-web")
    plugin._web = Web()  # type: ignore[assignment]
    plugin._tasks = [web_task]
    plugin._lifecycle = VisualizerLifecycle.STARTED

    await plugin.stop(PluginStopReason.COMPLETED)

    assert web_task.done()
    assert not web_task.cancelled()


@pytest.mark.asyncio
async def test_enabled_visualizer_captures_shared_snapshot() -> None:
    binding = _binding(_config(enabled=True))
    visualization = VisualizationService()
    context = PluginRuntimeContext(
        "run-1",
        "c" * 64,
        binding,
        PluginServices({"visualization": visualization}),
    )
    plugin = VisualizerPlugin(binding)

    await plugin.prepare(context)

    assert plugin.snapshot.visualization is not None
    assert plugin.status.active_primitives == 0


@pytest.mark.asyncio
async def test_empty_attachment_snapshot_does_not_touch_the_native_overlay() -> None:
    binding = _binding(_config(enabled=True))
    visualization = VisualizationService()
    catalog = SimpleNamespace(entities=(), articulations=(), links=())
    state = SimpleNamespace(
        generation=1,
        sim_tick=1,
        sim_time_s=1.0 / 60.0,
        entity_states=(),
        link_states=(),
        articulation_states=(),
        attachments=(),
    )
    scene = SimpleNamespace(service_id="fastsim.scene.query@1", catalog=lambda: catalog, state=lambda: state)
    services = PluginServices({"visualization": visualization, "scene.query": scene})
    plugin = VisualizerPlugin(binding)

    await plugin.prepare(PluginRuntimeContext("run-1", "c" * 64, binding, services))

    assert visualization.cleared == []
    assert visualization.published == []


@pytest.mark.asyncio
async def test_planning_geometry_publishes_native_box_overlay() -> None:
    binding = _binding(_config(enabled=True, planning_geometry=True))
    visualization = VisualizationService()
    geometry = GeometryService()
    services = PluginServices({"visualization": visualization, "scene.geometry": geometry})
    plugin = VisualizerPlugin(binding)

    await plugin.prepare(PluginRuntimeContext("run-1", "c" * 64, binding, services))

    assert len(visualization.published) == 1
    primitive = visualization.published[0][0]
    assert primitive.layer == "planning_geometry"
    assert primitive.group == "collision"
    assert primitive.primitive_id == "collision_boxes"
    assert plugin.status.geometry_items == 1


@pytest.mark.asyncio
async def test_planning_mesh_geometry_publishes_filled_cached_resource_instances() -> None:
    binding = _binding(_config(enabled=True, planning_geometry=True))
    visualization = VisualizationService()
    geometry = MeshGeometryService()
    services = PluginServices({"visualization": visualization, "scene.geometry": geometry})
    plugin = VisualizerPlugin(binding)

    await plugin.prepare(PluginRuntimeContext("run-1", "c" * 64, binding, services))

    assert geometry.closed
    primitive = visualization.published[0][0]
    assert primitive.kind.value == "mesh_instance"
    assert primitive.geometry_m.values[7:10] == (0.5, 0.75, 1.25)
    resources = visualization.publish_options[0]["mesh_resources"]
    assert len(resources) == 1
    assert resources[0].triangle_count == 1


@pytest.mark.asyncio
async def test_explicit_camera_channel_is_encoded_once_and_exposed_to_web() -> None:
    config = _config(enabled=True)
    config["web"] = {
        "enabled": True,
        "host": "127.0.0.1",
        "port": 8030,
        "update_hz": 10.0,
        "cameras": {"overview": "sensors.overview.camera.rgb"},
        "camera_mode": "explicit",
        "jpeg_quality": 88,
    }
    binding = _binding(config)
    visualization = VisualizationService()
    sample = SimpleNamespace(
        sequence=5,
        generation=1,
        sim_tick=12,
        sim_time_s=0.2,
        shape=(2, 3, 3),
        dtype="uint8",
        value=np.full((2, 3, 3), 127, dtype=np.uint8),
    )
    observations = SimpleNamespace(
        service_id="fastsim.observations@1",
        latest=lambda channel, **_: sample if channel == "sensors.overview.camera.rgb" else None,
    )
    services = PluginServices({"visualization": visualization, "observations": observations})
    plugin = VisualizerPlugin(binding)

    await plugin.prepare(PluginRuntimeContext("run-1", "c" * 64, binding, services))

    assert plugin.snapshot.cameras["overview"]["sequence"] == 5
    sequence, payload = plugin._camera_frame("overview")
    assert sequence == 5
    assert payload.startswith(b"\xff\xd8") and payload.endswith(b"\xff\xd9")


def test_config_rejects_unknown_fields_and_bad_rates() -> None:
    value = _config(enabled=True)
    value["mystery"] = True
    with pytest.raises(ValueError, match="unsupported fields"):
        parse_config(value)

    value = _config(enabled=True)
    assert isinstance(value["telemetry"], dict)
    value["telemetry"]["sample_hz"] = 0
    with pytest.raises(ValueError, match="sample_hz"):
        parse_config(value)


def test_ui_snapshot_enforces_history_and_recent_series_budget_without_a_second_buffer() -> None:
    metrics = (
        SimpleNamespace(series_id="old", sim_time_s=1.0),
        SimpleNamespace(series_id="second", sim_time_s=2.0),
        SimpleNamespace(series_id="recent", sim_time_s=3.0),
        SimpleNamespace(series_id="second", sim_time_s=4.0),
    )
    events = (
        SimpleNamespace(sim_time_s=1.0),
        SimpleNamespace(sim_time_s=3.5),
    )
    bounded = _bounded_visualization_snapshot(
        _VisualizationSnapshot(metrics, events),
        history_seconds=1.5,
        max_series=2,
    )

    assert isinstance(bounded, _VisualizationSnapshot)
    assert [item.series_id for item in bounded.metric_samples] == ["recent", "second"]
    assert [item.sim_time_s for item in bounded.events] == [3.5]


@pytest.mark.asyncio
async def test_scene_snapshot_combines_joint_command_state_limits_links_and_attachments() -> None:
    binding = _binding(_config(enabled=True, telemetry=True))
    visualization = VisualizationService()
    joint = SimpleNamespace(
        joint_id="joint.opaque123",
        authored_name="joint_1",
        joint_type="revolute",
        lower=-1.0,
        upper=1.0,
    )
    catalog = SimpleNamespace(
        entities=(
            SimpleNamespace(
                entity_id="robot",
                authored_name="arm",
                kind="robot",
                enabled=True,
                component_identity="robot://example/arm",
            ),
            SimpleNamespace(
                entity_id="object",
                authored_name="cup",
                kind="object",
                enabled=True,
                component_identity="object://example/cup",
            ),
        ),
        articulations=(SimpleNamespace(entity_id="robot", joints=(joint,)),),
        links=(
            SimpleNamespace(
                link_id="robot/tool",
                entity_id="robot",
                authored_name="tool",
                parent_link_id="robot/base",
                frame_id="robot/tool",
            ),
        ),
    )
    state = SimpleNamespace(
        generation=1,
        sim_tick=12,
        sim_time_s=0.2,
        entity_states=(
            SimpleNamespace(entity_id="robot", pose=Pose("world", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))),
            SimpleNamespace(entity_id="object", pose=Pose("world", (0.3, 0.0, 0.4), (0.0, 0.0, 0.0, 1.0))),
        ),
        link_states=(
            SimpleNamespace(
                link_id="robot/tool",
                pose=Pose("world", (0.2, 0.0, 0.5), (0.0, 0.0, 0.0, 1.0)),
            ),
        ),
        articulation_states=(
            SimpleNamespace(
                entity_id="robot",
                joint_ids=("joint.opaque123",),
                positions=(0.98,),
                velocities=(0.1,),
                position_units=("rad",),
            ),
        ),
        attachments=(
            SimpleNamespace(
                attachment_id="held-cup",
                parent_entity_id="robot",
                child_entity_id="object",
                parent_link_id="robot/tool",
                child_link_id=None,
                geometry_ids=("object/collision",),
            ),
        ),
    )
    scene = SimpleNamespace(service_id="fastsim.scene.query@1", catalog=lambda: catalog, state=lambda: state)
    services = PluginServices({"visualization": visualization, "scene.query": scene})
    plugin = VisualizerPlugin(binding)
    await plugin.prepare(PluginRuntimeContext("run-1", "c" * 64, binding, services))

    command = SimpleNamespace(
        resource=SimpleNamespace(entity_id=SimpleNamespace(value="robot"), group=SimpleNamespace(value="arm")),
        axes=("joint_1",),
        values=(0.75,),
        units=("rad",),
    )
    plugin._consume_control(
        SimpleNamespace(
            kind=ControlAuditKind.APPLIED_FRAME,
            payload=SimpleNamespace(commands=(command,), chunk_id="chunk-1"),
        )
    )
    plugin._capture()

    entity = plugin.snapshot.scene["entities"][0]
    assert entity["links"][0]["name"] == "tool"
    assert entity["joints"][0]["lower"] == -1.0
    assert entity["joints"][0]["upper"] == 1.0
    assert entity["joints"][0]["near_limit"] is True
    assert plugin.snapshot.scene["attachments"][0]["id"] == "held-cup"
    joint_samples = [item for item in visualization.metrics if item[0] == "joint.robot.joint.opaque123"]
    assert joint_samples[-1][1] == {"state": 0.98, "command": 0.75}
    assert any(
        primitive.layer == "runtime_relations" and primitive.group == "attachments"
        for batch in visualization.published
        for primitive in batch
    )
