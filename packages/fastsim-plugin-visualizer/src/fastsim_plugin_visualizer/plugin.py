"""Demand-activated native overlays and live diagnostic snapshots."""

from __future__ import annotations

import asyncio
import hashlib
import io
import time
from collections.abc import Mapping
from contextlib import suppress
from dataclasses import is_dataclass, replace
from typing import Any, cast

from fastsim.api.geometry import (
    GeometryCatalogEntry,
    GeometryDType,
    InlineBox,
    InlineCapsule,
    InlineCompound,
    InlineCylinder,
    InlineSphere,
    MeshResourceSchema,
)
from fastsim.api.visualization import (
    VisualizationMeshResource,
    VisualizationMeshStyle,
    boxes,
    labels,
    lines,
    mesh_instances,
    mesh_resource,
    poses,
)
from fastsim.control import ControlAuditKind
from fastsim.plugins import PluginBinding, PluginContractError, PluginRuntimeContext, PluginStopReason

from ._contract import PLUGIN_ID, PLUGIN_VERSION
from .config import VisualizerConfig, parse_config
from .diagnostics import ProcessTreeSampler
from .model import VisualizerLifecycle, VisualizerSnapshot, VisualizerStatus


class VisualizerPlugin:
    """Collect portable diagnostics and optionally mirror planning geometry."""

    def __init__(self, binding: PluginBinding) -> None:
        if not isinstance(binding, PluginBinding):
            raise PluginContractError("Visualizer plugin requires a canonical PluginBinding")
        if (binding.plugin_id, binding.plugin_version, binding.role) != (
            PLUGIN_ID,
            PLUGIN_VERSION,
            "interface",
        ):
            raise PluginContractError("Visualizer binding does not match its component contract")
        self._binding = binding
        self._config: VisualizerConfig = parse_config(binding.config)
        self._services: dict[str, Any] = {}
        self._tasks: list[asyncio.Task[None]] = []
        self._subscriptions: list[Any] = []
        self._lifecycle = VisualizerLifecycle.CREATED
        self._sequence = 0
        self._scene: dict[str, Any] = {}
        self._run_lifecycle: dict[str, Any] = {}
        self._visualization: object | None = None
        self._geometry_items = 0
        self._dropped_geometry_items = 0
        self._geometry_mesh_resources: dict[
            str,
            tuple[str, VisualizationMeshResource],
        ] = {}
        self._last_error: str | None = None
        self._web: Any | None = None
        self._last_commands: dict[tuple[str, str], tuple[float, str]] = {}
        self._camera_frames: dict[str, tuple[int, bytes]] = {}
        self._camera_metadata: dict[str, dict[str, object]] = {}
        self._process_sampler = (
            ProcessTreeSampler() if self._config.enabled and self._config.telemetry.enabled else None
        )
        self._performance_stamp: tuple[float, int, float] | None = None

    @property
    def status(self) -> VisualizerStatus:
        visualization = self._visualization
        active = len(getattr(visualization, "active_primitives", ()))
        metrics = len(getattr(visualization, "metric_samples", ()))
        events = len(getattr(visualization, "events", ()))
        return VisualizerStatus(
            lifecycle=self._lifecycle,
            enabled=self._config.enabled,
            native_overlay=self._config.enabled and self._config.native.enabled,
            planning_geometry=self._config.enabled and self._config.native.planning_geometry,
            active_primitives=active,
            metric_samples=metrics,
            events=events,
            geometry_items=self._geometry_items,
            dropped_geometry_items=self._dropped_geometry_items,
            last_error=self._last_error,
        )

    @property
    def snapshot(self) -> VisualizerSnapshot:
        self._sequence += 1
        return VisualizerSnapshot(
            sequence=self._sequence,
            captured_monotonic_ns=time.monotonic_ns(),
            status=self.status,
            scene=self._scene,
            visualization=self._visualization,
            lifecycle=self._run_lifecycle,
            cameras=self._camera_metadata,
        )

    async def prepare(self, context: PluginRuntimeContext) -> None:
        if self._lifecycle is not VisualizerLifecycle.CREATED:
            raise PluginContractError("Visualizer plugin was already prepared")
        if not isinstance(context, PluginRuntimeContext) or context.binding != self._binding:
            raise PluginContractError("Visualizer runtime context differs from the factory binding")
        if not self._config.enabled:
            self._lifecycle = VisualizerLifecycle.PREPARED
            return
        self._services["visualization"] = context.services.require("visualization")
        self._try_service(context, "scene.query")
        self._try_service(context, "run.lifecycle")
        self._try_service(context, "control.audit")
        self._try_service(context, "event.subscribe")
        if self._config.web.cameras:
            self._services["observations"] = context.services.require("observations")
        control_audit = self._services.get("control.audit")
        if control_audit is not None:
            self._subscriptions.append(
                ("control", control_audit.subscribe(capacity=2_048, overload="drop_oldest"))
            )
        event_stream = self._services.get("event.subscribe")
        if event_stream is not None:
            self._subscriptions.append(
                (
                    "events",
                    event_stream.subscribe(
                        capacity=1_024,
                        overload="drop_oldest",
                        replay_history=False,
                    ),
                )
            )
        if self._config.native.planning_geometry:
            self._services["scene.geometry"] = context.services.require("scene.geometry")
        self._capture()
        if self._config.native.planning_geometry:
            await self._publish_geometry()
        if self._config.web.enabled:
            from .web import VisualizerWebServer

            self._web = VisualizerWebServer(
                snapshot=lambda: self.snapshot,
                visualization=self._services["visualization"],
                camera_frame=self._camera_frame,
                config=self._config.web,
            )
        self._lifecycle = VisualizerLifecycle.PREPARED

    async def start(self) -> None:
        if self._lifecycle is not VisualizerLifecycle.PREPARED:
            raise PluginContractError("Visualizer plugin must be prepared before start")
        if self._config.enabled:
            if self._web is not None:
                self._tasks.append(asyncio.create_task(self._web.serve(), name="fastsim-visualizer-web"))
            if self._config.telemetry.enabled:
                self._tasks.append(asyncio.create_task(self._telemetry_loop(), name="fastsim-visualizer-telemetry"))
            for source, subscription in self._subscriptions:
                self._tasks.append(
                    asyncio.create_task(
                        self._consume_subscription(source, subscription),
                        name=f"fastsim-visualizer-{source}",
                    )
                )
            if self._config.native.planning_geometry:
                self._tasks.append(asyncio.create_task(self._geometry_loop(), name="fastsim-visualizer-geometry"))
        self._lifecycle = VisualizerLifecycle.STARTED

    async def stop(self, reason: PluginStopReason) -> None:
        if not isinstance(reason, PluginStopReason):
            raise PluginContractError("Visualizer stop reason must be canonical")
        tasks, self._tasks = self._tasks, []
        web_tasks = tuple(task for task in tasks if task.get_name() == "fastsim-visualizer-web")
        worker_tasks = tuple(task for task in tasks if task not in web_tasks)
        if self._web is not None:
            self._web.request_stop()
        for task in worker_tasks:
            task.cancel()
        if worker_tasks:
            await asyncio.gather(*worker_tasks, return_exceptions=True)
        for task in web_tasks:
            try:
                await asyncio.wait_for(asyncio.shield(task), timeout=3.0)
            except TimeoutError:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
        for _, subscription in self._subscriptions:
            with suppress(Exception):
                subscription.close()
        self._subscriptions.clear()
        if self._config.enabled and "visualization" in self._services:
            with suppress(Exception):
                self._services["visualization"].clear(layer="planning_geometry")
        self._lifecycle = VisualizerLifecycle.STOPPED

    async def close(self) -> None:
        if self._lifecycle is VisualizerLifecycle.CLOSED:
            return
        if self._tasks:
            await self.stop(PluginStopReason.RUNTIME_STOPPED)
        self._services.clear()
        self._camera_frames.clear()
        self._camera_metadata.clear()
        if self._process_sampler is not None:
            self._process_sampler.close()
            self._process_sampler = None
        self._web = None
        self._lifecycle = VisualizerLifecycle.CLOSED

    def _try_service(self, context: PluginRuntimeContext, name: str) -> None:
        with suppress(Exception):
            self._services[name] = context.services.require(name)

    async def _telemetry_loop(self) -> None:
        interval = 1.0 / self._config.telemetry.sample_hz
        while True:
            await asyncio.sleep(interval)
            try:
                self._capture()
            except Exception as error:
                self._last_error = f"telemetry capture failed: {type(error).__name__}: {error}"

    async def _geometry_loop(self) -> None:
        interval = 1.0 / self._config.native.geometry_update_hz
        while True:
            await asyncio.sleep(interval)
            try:
                await self._publish_geometry()
            except Exception as error:
                self._last_error = f"planning geometry visualization failed: {type(error).__name__}: {error}"

    def _capture(self) -> None:
        visualization = self._services["visualization"]
        self._visualization = _bounded_visualization_snapshot(
            visualization.snapshot(),
            history_seconds=self._config.telemetry.history_seconds,
            max_series=self._config.telemetry.max_series,
        )
        scene = self._services.get("scene.query")
        if scene is not None:
            catalog, state = scene.catalog(), scene.state()
            self._scene = _scene_document(catalog, state)
            if self._config.telemetry.enabled:
                self._publish_joint_state_metrics(catalog, state)
                self._publish_runtime_metrics(state)
            if self._config.native.enabled:
                self._publish_attachment_overlays(state)
        lifecycle = self._services.get("run.lifecycle")
        if lifecycle is not None:
            value = lifecycle.snapshot
            self._run_lifecycle = dict(value) if isinstance(value, Mapping) else {"value": value}
        self._capture_cameras()

    def _capture_cameras(self) -> None:
        observations = self._services.get("observations")
        if observations is None:
            return
        for name, channel in self._config.web.cameras.items():
            try:
                sample = observations.latest(channel, allow_stale=True)
            except Exception:
                continue
            sequence = getattr(sample, "sequence", None)
            shape = getattr(sample, "shape", ())
            value = getattr(sample, "value", None)
            if (
                type(sequence) is not int
                or not isinstance(shape, tuple)
                or len(shape) != 3
                or shape[2] != 3
                or getattr(sample, "dtype", None) != "uint8"
                or value is None
            ):
                continue
            previous = self._camera_frames.get(name)
            if previous is not None and previous[0] == sequence:
                continue
            payload = _jpeg(value, self._config.web.jpeg_quality)
            self._camera_frames[name] = (sequence, payload)
            self._camera_metadata[name] = {
                "name": name,
                "channel": channel,
                "sequence": sequence,
                "generation": getattr(sample, "generation", None),
                "tick": getattr(sample, "sim_tick", None),
                "sim_time_s": getattr(sample, "sim_time_s", None),
                "width": shape[1],
                "height": shape[0],
                "media_type": "image/jpeg",
                "byte_length": len(payload),
            }

    def _camera_frame(self, name: str) -> tuple[int, bytes] | None:
        return self._camera_frames.get(name)

    def _publish_joint_state_metrics(self, catalog: object, state: object) -> None:
        visualization = self._services["visualization"]
        descriptors = {
            descriptor.entity_id: descriptor
            for descriptor in getattr(catalog, "articulations", ())
        }
        for articulation in getattr(state, "articulation_states", ()):
            if not articulation.joint_ids:
                continue
            descriptor = descriptors.get(articulation.entity_id)
            joints_by_id = {
                joint.joint_id: joint
                for joint in getattr(descriptor, "joints", ())
            }
            visualization.metric(
                f"state.{articulation.entity_id}.joints",
                dict(zip(articulation.joint_ids, articulation.positions, strict=True)),
                units=dict(zip(articulation.joint_ids, articulation.position_units, strict=True)),
                metadata={"entity_id": articulation.entity_id, "kind": "joint_state"},
            )
            for joint_id, state_value, unit in zip(
                articulation.joint_ids,
                articulation.positions,
                articulation.position_units,
                strict=True,
            ):
                values = {"state": state_value}
                units = {"state": unit}
                command = self._last_commands.get((articulation.entity_id, joint_id))
                if command is None:
                    joint = joints_by_id.get(joint_id)
                    authored_name = getattr(joint, "authored_name", None)
                    if type(authored_name) is str:
                        command = self._last_commands.get((articulation.entity_id, authored_name))
                if command is not None:
                    values["command"] = command[0]
                    units["command"] = command[1]
                visualization.metric(
                    f"joint.{articulation.entity_id}.{joint_id}",
                    values,
                    units=units,
                    metadata={"entity_id": articulation.entity_id, "joint_id": joint_id, "kind": "joint_compare"},
                )

    def _publish_runtime_metrics(self, state: object) -> None:
        sampler = self._process_sampler
        if sampler is None:
            return
        sample = sampler.sample()
        tick = getattr(state, "sim_tick", None)
        sim_time_s = getattr(state, "sim_time_s", None)
        if type(tick) is not int or not isinstance(sim_time_s, (int, float)):
            return
        fps = 0.0
        rtf = 0.0
        if self._performance_stamp is not None:
            previous_wall, previous_tick, previous_sim_time = self._performance_stamp
            elapsed = sample.captured_monotonic_s - previous_wall
            if elapsed > 0.0:
                fps = max(0.0, (tick - previous_tick) / elapsed)
                rtf = max(0.0, (float(sim_time_s) - previous_sim_time) / elapsed)
        self._performance_stamp = (sample.captured_monotonic_s, tick, float(sim_time_s))
        values: dict[str, float] = {
            "fps": fps,
            "rtf": rtf,
            "cpu_percent": sample.cpu_percent,
            "rss_bytes": float(sample.rss_bytes),
            "process_count": float(sample.process_count),
        }
        units = {
            "fps": "Hz",
            "rtf": "1",
            "cpu_percent": "%",
            "rss_bytes": "B",
            "process_count": "1",
        }
        if sample.gpu_memory_bytes is not None:
            values["gpu_memory_bytes"] = float(sample.gpu_memory_bytes)
            units["gpu_memory_bytes"] = "B"
        self._services["visualization"].metric(
            "runtime.performance",
            values,
            units=units,
            metadata={
                "kind": "runtime_performance",
                "gpu_memory_available": sample.gpu_memory_available,
            },
        )

    def _publish_attachment_overlays(self, state: object) -> None:
        if not self._layer_visible("runtime_relations"):
            return
        visualization = self._services["visualization"]
        entity_positions = {item.entity_id: item.pose.xyz_m for item in getattr(state, "entity_states", ())}
        link_positions = {item.link_id: item.pose.xyz_m for item in getattr(state, "link_states", ())}
        segments = []
        anchors = []
        text = []
        for attachment in getattr(state, "attachments", ()):
            parent = (
                link_positions.get(attachment.parent_link_id)
                if attachment.parent_link_id is not None
                else entity_positions.get(attachment.parent_entity_id)
            )
            child = (
                link_positions.get(attachment.child_link_id)
                if attachment.child_link_id is not None
                else entity_positions.get(attachment.child_entity_id)
            )
            if parent is None or child is None:
                continue
            segments.append((parent, child))
            anchors.append(child)
            text.append(attachment.attachment_id)
        if not segments:
            return
        visualization.clear(layer="runtime_relations", group="attachments")
        visualization.publish(
            (
                lines(
                    "attachment_constraints",
                    segments,
                    layer="runtime_relations",
                    group="attachments",
                    color_rgba=(1.0, 0.62, 0.12, 1.0),
                    size=3.0,
                    source="plugin.visualizer",
                ),
                labels(
                    "attachment_labels",
                    anchors,
                    text,
                    layer="runtime_relations",
                    group="attachments",
                    color_rgba=(1.0, 0.78, 0.35, 1.0),
                    size=13.0,
                    source="plugin.visualizer",
                ),
            ),
            event_id="visualizer.attachments",
        )

    async def _consume_subscription(self, source: str, subscription: Any) -> None:
        while True:
            try:
                item = await subscription.get_async()
                if source == "control":
                    self._consume_control(item)
                else:
                    self._consume_event(item)
            except asyncio.CancelledError:
                raise
            except Exception as error:
                self._last_error = f"{source} stream failed: {type(error).__name__}: {error}"
                return

    def _consume_control(self, item: object) -> None:
        if getattr(item, "kind", None) is not ControlAuditKind.APPLIED_FRAME:
            return
        payload = getattr(item, "payload", None)
        if payload is None:
            return
        for command in getattr(payload, "commands", ()):
            entity_id = command.resource.entity_id.value
            group = command.resource.group.value
            for axis, value, unit in zip(command.axes, command.values, command.units, strict=True):
                self._last_commands[(entity_id, axis)] = (value, unit)
            self._services["visualization"].metric(
                f"command.{entity_id}.{group}",
                dict(zip(command.axes, command.values, strict=True)),
                units=dict(zip(command.axes, command.units, strict=True)),
                metadata={
                    "entity_id": entity_id,
                    "group": group,
                    "chunk_id": payload.chunk_id,
                    "kind": "joint_command",
                },
            )

    def _consume_event(self, item: object) -> None:
        sequence = getattr(item, "journal_sequence", 0)
        publisher = getattr(item, "publisher_instance", "plugin")
        topic = getattr(item, "local_topic", "event")
        payload = getattr(item, "payload", {})
        message = _event_message(payload, topic)
        severity = _event_severity(payload, topic)
        self._services["visualization"].event(
            f"plugin_event.{sequence}",
            message,
            category=f"{publisher}.{topic}",
            severity=severity,
            metadata={"publisher": publisher, "topic": topic},
        )

    async def _publish_geometry(self) -> None:
        geometry = self._services["scene.geometry"]
        catalog = geometry.catalog()
        transforms = geometry.transforms()
        entries = {item.geometry_id: item for item in catalog.entries}
        box_values: list[tuple[tuple[float, ...], tuple[float, ...], tuple[float, ...]]] = []
        pose_values: list[tuple[tuple[float, ...], tuple[float, ...]]] = []
        mesh_values: dict[
            str,
            list[tuple[tuple[float, ...], tuple[float, ...], tuple[float, ...]]],
        ] = {}
        mesh_resources: dict[str, VisualizationMeshResource] = {}
        maximum = self._config.native.max_geometry_items
        visible = transforms.transforms[:maximum]
        self._geometry_items = len(visible)
        self._dropped_geometry_items = max(0, len(transforms.transforms) - len(visible))
        if not self._layer_visible("planning_geometry"):
            return
        for transform in visible:
            entry = entries.get(transform.geometry_id)
            if entry is None:
                continue
            dimensions = _box_dimensions(entry)
            if entry.resource_id is not None:
                resource = await self._mesh_resource(geometry, entry)
                mesh_resources[resource.resource_id] = resource
                mesh_values.setdefault(resource.resource_id, []).append(
                    (transform.world_pose.xyz_m, transform.world_pose.quat_xyzw, entry.scale_xyz)
                )
            elif dimensions is None:
                pose_values.append((transform.world_pose.xyz_m, transform.world_pose.quat_xyzw))
            else:
                box_values.append((transform.world_pose.xyz_m, dimensions, transform.world_pose.quat_xyzw))
        primitives = []
        common = {
            "layer": "planning_geometry",
            "frame_id": transforms.world_frame_id,
            "source": "plugin.visualizer",
            "color_rgba": self._config.native.geometry_color_rgba,
        }
        if box_values:
            primitives.append(boxes("collision_boxes", box_values, group="collision", **common))
        if pose_values:
            primitives.append(
                poses("resource_geometry_frames", pose_values, group="resource_frames", size=0.08, **common)
            )
        for resource_id, values in sorted(mesh_values.items()):
            token = hashlib.sha256(resource_id.encode("utf-8")).hexdigest()[:20]
            primitives.append(
                mesh_instances(
                    f"collision_mesh_{token}",
                    resource_id,
                    tuple(values),
                    style=VisualizationMeshStyle.SOLID_WITH_EDGES,
                    group="collision_meshes",
                    size=0.001,
                    **common,
                )
            )
        self._services["visualization"].clear(layer="planning_geometry")
        if primitives:
            self._services["visualization"].publish(
                tuple(primitives),
                mesh_resources=tuple(mesh_resources[key] for key in sorted(mesh_resources)),
                event_id="visualizer.geometry",
            )

    async def _mesh_resource(self, geometry: object, entry: GeometryCatalogEntry) -> VisualizationMeshResource:
        assert entry.resource_id is not None
        assert entry.sha256 is not None
        cached = self._geometry_mesh_resources.get(entry.resource_id)
        if cached is not None and cached[0] == entry.sha256:
            return cached[1]
        lease = await cast(Any, geometry).resolve(entry.geometry_id, entry.representation)
        try:
            descriptor = lease.descriptor
            schema = descriptor.schema
            if type(schema) is not MeshResourceSchema:
                raise PluginContractError(
                    f"planning geometry {entry.geometry_id!r} does not expose a mesh resource schema"
                )
            payload = bytearray()
            offset = 0
            while offset < descriptor.byte_size:
                chunk = lease.read(offset)
                if not chunk:
                    raise PluginContractError(
                        f"planning geometry {entry.geometry_id!r} returned an incomplete mesh resource"
                    )
                payload.extend(chunk)
                offset += len(chunk)
            resource = _decode_mesh_resource(entry.resource_id, schema, bytes(payload))
        finally:
            lease.close()
        self._geometry_mesh_resources[entry.resource_id] = (entry.sha256, resource)
        return resource

    def _layer_visible(self, layer: str) -> bool:
        web = self._web
        return web is None or web.is_layer_visible(layer)


def _box_dimensions(entry: GeometryCatalogEntry) -> tuple[float, float, float] | None:
    inline = entry.inline
    scale = entry.scale_xyz
    raw: tuple[float, float, float]
    if type(inline) is InlineBox:
        raw = inline.size_xyz_m
    elif type(inline) is InlineSphere:
        raw = (2.0 * inline.radius_m,) * 3
    elif type(inline) in (InlineCapsule, InlineCylinder):
        assert isinstance(inline, (InlineCapsule, InlineCylinder))
        diameter = 2.0 * inline.radius_m
        raw_values = [diameter, diameter, diameter]
        axis_index = {"x": 0, "y": 1, "z": 2}[inline.axis.value]
        raw_values[axis_index] = inline.axial_length_m + (diameter if type(inline) is InlineCapsule else 0.0)
        raw = cast(tuple[float, float, float], tuple(raw_values))
    elif type(inline) is InlineCompound:
        return None
    else:
        return None
    return cast(tuple[float, float, float], tuple(value * factor for value, factor in zip(raw, scale, strict=True)))


def _decode_mesh_resource(
    resource_id: str,
    schema: MeshResourceSchema,
    payload: bytes,
) -> VisualizationMeshResource:
    import numpy as np

    if len(payload) != schema.decoded_byte_size:
        raise PluginContractError("planning geometry mesh bytes differ from the declared schema")
    dtype_names = {
        GeometryDType.FLOAT32: "<f4",
        GeometryDType.FLOAT64: "<f8",
        GeometryDType.UINT16: "<u2",
        GeometryDType.UINT32: "<u4",
        GeometryDType.UINT64: "<u8",
    }
    vertex_dtype = dtype_names.get(schema.vertex_dtype)
    index_dtype = dtype_names.get(schema.index_dtype)
    if vertex_dtype is None or index_dtype is None:
        raise PluginContractError("planning geometry mesh uses an unsupported numeric layout")
    vertices_array = np.frombuffer(
        payload,
        dtype=vertex_dtype,
        count=schema.vertex_shape[0] * 3,
        offset=0,
    ).reshape(schema.vertex_shape)
    indices_array = np.frombuffer(
        payload,
        dtype=index_dtype,
        count=schema.index_shape[0] * 3,
        offset=schema.index_byte_offset,
    ).reshape(schema.index_shape)
    vertices = tuple(tuple(float(value) for value in row) for row in vertices_array)
    triangles = tuple(tuple(int(value) for value in row) for row in indices_array)
    return mesh_resource(resource_id, vertices, triangles)


def _bounded_visualization_snapshot(
    value: object,
    *,
    history_seconds: float,
    max_series: int,
) -> object:
    """Apply the Visualizer's UI retention policy without growing a second buffer."""

    metrics = tuple(getattr(value, "metric_samples", ()))
    events = tuple(getattr(value, "events", ()))
    if not metrics and not events:
        return value

    latest_sim_time = max(
        (float(getattr(item, "sim_time_s", 0.0)) for item in (*metrics, *events)),
        default=0.0,
    )
    cutoff = latest_sim_time - history_seconds
    recent_metrics = tuple(
        item for item in metrics if float(getattr(item, "sim_time_s", 0.0)) >= cutoff
    )
    selected_series: set[str] = set()
    for item in reversed(recent_metrics):
        series_id = getattr(item, "series_id", None)
        if type(series_id) is not str:
            continue
        if series_id not in selected_series and len(selected_series) >= max_series:
            continue
        selected_series.add(series_id)
    bounded_metrics = tuple(
        item for item in recent_metrics if getattr(item, "series_id", None) in selected_series
    )
    bounded_events = tuple(
        item for item in events if float(getattr(item, "sim_time_s", 0.0)) >= cutoff
    )
    if bounded_metrics == metrics and bounded_events == events:
        return value
    if is_dataclass(value) and not isinstance(value, type):
        return replace(value, metric_samples=bounded_metrics, events=bounded_events)
    return value


def _scene_document(catalog: object, state: object) -> dict[str, Any]:
    state_by_id = {item.entity_id: item for item in getattr(state, "entity_states", ())}
    articulation_by_id = {item.entity_id: item for item in getattr(state, "articulation_states", ())}
    articulation_descriptors = {item.entity_id: item for item in getattr(catalog, "articulations", ())}
    link_states = {item.link_id: item for item in getattr(state, "link_states", ())}
    links_by_entity: dict[str, list[Any]] = {}
    for link in getattr(catalog, "links", ()):
        links_by_entity.setdefault(link.entity_id, []).append(link)
    entities = []
    for descriptor in getattr(catalog, "entities", ()):
        entity_state = state_by_id.get(descriptor.entity_id)
        articulation = articulation_by_id.get(descriptor.entity_id)
        articulation_descriptor = articulation_descriptors.get(descriptor.entity_id)
        joints_by_id = {
            item.joint_id: item for item in getattr(articulation_descriptor, "joints", ())
        }
        entities.append(
            {
                "id": descriptor.entity_id,
                "name": descriptor.authored_name,
                "kind": descriptor.kind,
                "enabled": descriptor.enabled,
                "component": descriptor.component_identity,
                "pose": None if entity_state is None else {
                    "frame": entity_state.pose.frame_id,
                    "xyz_m": entity_state.pose.xyz_m,
                    "quat_xyzw": entity_state.pose.quat_xyzw,
                },
                "links": [
                    {
                        "id": link.link_id,
                        "name": link.authored_name,
                        "parent": link.parent_link_id,
                        "frame": link.frame_id,
                        "pose": None
                        if link.link_id not in link_states
                        else {
                            "frame": link_states[link.link_id].pose.frame_id,
                            "xyz_m": link_states[link.link_id].pose.xyz_m,
                            "quat_xyzw": link_states[link.link_id].pose.quat_xyzw,
                        },
                    }
                    for link in links_by_entity.get(descriptor.entity_id, ())
                ],
                "joints": [] if articulation is None else [
                    {
                        "id": joint_id,
                        "name": getattr(joints_by_id.get(joint_id), "authored_name", joint_id.rsplit("/", 1)[-1]),
                        "type": getattr(joints_by_id.get(joint_id), "joint_type", None),
                        "position": position,
                        "velocity": velocity,
                        "unit": unit,
                        "lower": getattr(joints_by_id.get(joint_id), "lower", None),
                        "upper": getattr(joints_by_id.get(joint_id), "upper", None),
                        "near_limit": _near_joint_limit(position, joints_by_id.get(joint_id)),
                    }
                    for joint_id, position, velocity, unit in zip(
                        articulation.joint_ids,
                        articulation.positions,
                        articulation.velocities,
                        articulation.position_units,
                        strict=True,
                    )
                ],
            }
        )
    return {
        "generation": getattr(state, "generation", None),
        "tick": getattr(state, "sim_tick", None),
        "sim_time_s": getattr(state, "sim_time_s", None),
        "entities": entities,
        "attachments": [
            {
                "id": item.attachment_id,
                "parent_entity": item.parent_entity_id,
                "parent_link": item.parent_link_id,
                "child_entity": item.child_entity_id,
                "child_link": item.child_link_id,
                "geometry_ids": item.geometry_ids,
            }
            for item in getattr(state, "attachments", ())
        ],
    }


def _near_joint_limit(position: float, descriptor: object | None) -> bool:
    if descriptor is None:
        return False
    lower = getattr(descriptor, "lower", None)
    upper = getattr(descriptor, "upper", None)
    if not isinstance(lower, (int, float)) or not isinstance(upper, (int, float)) or upper <= lower:
        return False
    margin = max(1.0e-6, 0.05 * (upper - lower))
    return position - lower <= margin or upper - position <= margin


def _event_message(payload: object, fallback: str) -> str:
    if isinstance(payload, Mapping):
        for key in ("message", "summary", "action", "status", "outcome"):
            value = payload.get(key)
            if type(value) is str and value:
                return value[:4096]
    return fallback


def _event_severity(payload: object, topic: str) -> str:
    text = f"{topic} {payload}".lower()
    if "critical" in text or "fatal" in text:
        return "critical"
    if "error" in text or "failed" in text or "failure" in text:
        return "error"
    if "warn" in text or "retry" in text:
        return "warning"
    return "info"


def _jpeg(value: Any, quality: int) -> bytes:
    try:
        from PIL import Image
    except ImportError:
        raise RuntimeError(
            "Visualizer camera views require Pillow; install 'fastsim-plugin-visualizer[web]'"
        ) from None
    with io.BytesIO() as output:
        Image.fromarray(value, mode="RGB").save(
            output,
            format="JPEG",
            quality=quality,
            subsampling=0,
            optimize=False,
        )
        return output.getvalue()


__all__ = ("VisualizerPlugin",)
