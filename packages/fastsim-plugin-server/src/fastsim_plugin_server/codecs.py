"""Explicit fastsim-http/1 codecs for known public FastSim value types."""

from __future__ import annotations

import json
import math
import struct
import zlib
from collections.abc import Mapping
from functools import lru_cache
from io import BytesIO
from typing import Any, Final, cast

from .contract import DeformableFrame, JsonValue, ParticleFluidFrame, RgbFrame
from .operations import _redact_operation_error_text

NOT_HANDLED: Final = object()
_INLINE_ARRAY_VALUES = 16_384
MAX_PORTABLE_JSON_BYTES: Final = 16 * 1024 * 1024
MAX_PORTABLE_STRING_BYTES: Final = 1024 * 1024
MAX_PNG_BYTES: Final = 64 * 1024 * 1024
MAX_JPEG_BYTES: Final = 64 * 1024 * 1024


class PublicCodecError(ValueError):
    pass


class PublicPayloadTooLargeError(PublicCodecError):
    pass


@lru_cache(maxsize=1)
def _public_types() -> dict[str, type[object]]:
    """Load optional public DTO identities without coupling module import order."""

    try:
        import fastsim.api as api
        import fastsim.control as control
        import fastsim.plan as plan
        import fastsim.plugins as plugins
        import fastsim.runtime as runtime
    except (ImportError, AttributeError):
        return {}
    candidates = {
        "ApplicationSnapshot": getattr(api, "ApplicationSnapshot", None),
        "ApplicationStateSnapshot": getattr(api, "ApplicationStateSnapshot", None),
        "ApplicationControlStatus": getattr(api, "ApplicationControlStatus", None),
        "CameraRgbFrame": getattr(runtime, "CameraRgbFrame", None),
        "DeformableSnapshot": getattr(runtime, "DeformableSnapshot", None),
        "ChunkResult": getattr(control, "ChunkResult", None),
        "ControlAxisDescriptor": getattr(api, "ControlAxisDescriptor", None),
        "ControlCommandSpaceDescriptor": getattr(api, "ControlCommandSpaceDescriptor", None),
        "ControlContext": getattr(control, "ControlContext", None),
        "ControlControllerExecutionDescriptor": getattr(api, "ControlControllerExecutionDescriptor", None),
        "ControlEmbeddedBaseJointDescriptor": getattr(api, "ControlEmbeddedBaseJointDescriptor", None),
        "ControlTargetDescriptor": getattr(api, "ControlTargetDescriptor", None),
        "FrameCatalogSnapshot": getattr(api, "FrameCatalogSnapshot", None),
        "FrozenDict": getattr(plan, "FrozenDict", None),
        "GeometryCapabilities": getattr(api, "GeometryCapabilities", None),
        "GeometryCatalogSnapshot": getattr(api, "GeometryCatalogSnapshot", None),
        "GeometryResourceLeaseDescriptor": getattr(api, "GeometryResourceLeaseDescriptor", None),
        "GeometryTransformSnapshot": getattr(api, "GeometryTransformSnapshot", None),
        "HeightfieldResourceSchema": getattr(api, "HeightfieldResourceSchema", None),
        "InlineBox": getattr(api, "InlineBox", None),
        "InlineCapsule": getattr(api, "InlineCapsule", None),
        "InlineCompound": getattr(api, "InlineCompound", None),
        "InlineCylinder": getattr(api, "InlineCylinder", None),
        "InlineHalfspace": getattr(api, "InlineHalfspace", None),
        "InlineSphere": getattr(api, "InlineSphere", None),
        "MeshResourceSchema": getattr(api, "MeshResourceSchema", None),
        "ObservationSample": getattr(runtime, "ObservationSample", None),
        "ObservationSnapshot": getattr(runtime, "ObservationSnapshot", None),
        "ParticleFluidSnapshot": getattr(runtime, "ParticleFluidSnapshot", None),
        "PluginHostSnapshot": getattr(plugins, "PluginHostSnapshot", None),
        "PublishedPluginEvent": getattr(api, "PublishedPluginEvent", None),
        "RuntimeSnapshot": getattr(runtime, "RuntimeSnapshot", None),
        "RunInfoSnapshot": getattr(api, "RunInfoSnapshot", None),
        "SceneCatalogSnapshot": getattr(api, "SceneCatalogSnapshot", None),
        "SceneCommandResult": getattr(api, "SceneCommandResult", None),
        "SceneStateSnapshot": getattr(api, "SceneStateSnapshot", None),
        "SdfResourceSchema": getattr(api, "SdfResourceSchema", None),
        "TransformStamped": getattr(api, "TransformStamped", None),
        "VisualizationClearResult": getattr(api, "VisualizationClearResult", None),
        "VisualizationEventRecord": getattr(api, "VisualizationEventRecord", None),
        "VisualizationMetricRecord": getattr(api, "VisualizationMetricRecord", None),
        "VisualizationPrimitive": getattr(api, "VisualizationPrimitive", None),
        "VisualizationPublishResult": getattr(api, "VisualizationPublishResult", None),
        "VisualizationSnapshot": getattr(api, "VisualizationSnapshot", None),
        "WorldStateSnapshot": getattr(runtime, "WorldStateSnapshot", None),
        "WorldStateValue": getattr(runtime, "WorldStateValue", None),
        "VoxelResourceSchema": getattr(api, "VoxelResourceSchema", None),
    }
    return {name: candidate for name, candidate in candidates.items() if isinstance(candidate, type)}


@lru_cache(maxsize=1)
def _kinematics_types() -> dict[str, type[object]]:
    """Load the optional solver DTOs only when the kinematics extra is installed."""

    try:
        import fastsim_kinematics_solver_spi as kinematics
    except (ImportError, AttributeError):
        return {}
    candidates = {
        "IKSolveResponse": getattr(kinematics, "IKSolveResponse", None),
        "KinematicsSolverDescriptor": getattr(kinematics, "KinematicsSolverDescriptor", None),
    }
    return {name: candidate for name, candidate in candidates.items() if isinstance(candidate, type)}


def encode_known_public(value: object) -> JsonValue | object:
    """Encode exact public FastSim DTOs; return ``NOT_HANDLED`` otherwise."""

    types = _public_types()
    item = cast(Any, value)
    if type(value) is types.get("ApplicationStateSnapshot"):
        return {
            "run_id": item.run_id,
            "generation": item.generation,
            "sim_tick": item.sim_tick,
            "sim_time_s": item.sim_time_s,
            "world": _world_snapshot(item.world),
            "observation": _observation_snapshot(item.observation),
        }
    if type(value) is types.get("ControlContext"):
        return {
            "run_id": item.run_id,
            "generation": item.generation,
            "world": _world_snapshot(item.world_state),
            "observation": _observation_snapshot(item.observation),
            "dependency": {
                "generation": item.dependency.generation,
                "scene_revision": item.dependency.scene_revision,
                "collision_revision": item.dependency.collision_revision,
                "scoped_revisions": [list(revision) for revision in item.dependency.scoped_revisions],
            },
            "allowed_channels": list(item.allowed_channels),
        }
    if type(value) is types.get("ApplicationControlStatus"):
        return {
            "operation_id": item.operation_id,
            "chunk_id": item.chunk_id,
            "status": item.status.value,
            "done": item.done,
            "progress": _chunk_progress(item.progress),
        }
    if type(value) is types.get("ControlTargetDescriptor"):
        return _target(item)
    if type(value) is types.get("FrozenDict"):
        return _portable_payload(item)
    if type(value) is types.get("ApplicationSnapshot"):
        return _application_snapshot(item)
    if type(value) is types.get("RuntimeSnapshot"):
        return _runtime_snapshot(item)
    if type(value) is types.get("RunInfoSnapshot"):
        return {
            "run_id": item.run_id,
            "plan_digest": item.plan_digest,
            "name": item.name,
            "backend": item.backend,
        }
    if type(value) is types.get("SceneCatalogSnapshot"):
        return _scene_catalog(item)
    if type(value) is types.get("SceneCommandResult"):
        return {
            "command_id": item.command_id,
            "entity_id": item.entity_id,
            "kind": item.kind.value,
            "status": item.status.value,
            "run_id": item.run_id,
            "generation": item.generation,
            "scene_sequence": item.scene_sequence,
            "sim_tick": item.sim_tick,
            "sim_time_s": item.sim_time_s,
            "drag_id": item.drag_id,
            "attachment_id": item.attachment_id,
            "error_code": item.error_code,
            "message": item.message,
        }
    if type(value) is types.get("SceneStateSnapshot"):
        return _scene_state(item)
    if type(value) is types.get("FrameCatalogSnapshot"):
        return _frame_catalog(item)
    if type(value) is types.get("GeometryCapabilities"):
        return _geometry_capabilities(item)
    if type(value) is types.get("GeometryCatalogSnapshot"):
        return _geometry_catalog(item)
    if type(value) is types.get("GeometryTransformSnapshot"):
        return _geometry_transforms(item)
    if type(value) is types.get("PluginHostSnapshot"):
        return _plugin_host(item)
    if type(value) is types.get("PublishedPluginEvent"):
        return _published_plugin_event(item)
    if type(value) is types.get("TransformStamped"):
        return _transform_stamped(item)
    if type(value) is types.get("VisualizationPrimitive"):
        return _visualization_primitive(item)
    if type(value) is types.get("VisualizationPublishResult"):
        return {
            "run_id": item.run_id,
            "generation": item.generation,
            "sim_tick": item.sim_tick,
            "sim_time_s": item.sim_time_s,
            "accepted_count": item.accepted_count,
            "dropped_count": item.dropped_count,
            "active_count": item.active_count,
            "filtered_count": item.filtered_count,
            "elapsed_ms": item.elapsed_ms,
            "budget_exceeded": item.budget_exceeded,
            "sink_failures": list(item.sink_failures),
        }
    if type(value) is types.get("VisualizationClearResult"):
        return {
            "run_id": item.run_id,
            "generation": item.generation,
            "sim_tick": item.sim_tick,
            "sim_time_s": item.sim_time_s,
            "cleared_count": item.cleared_count,
        }
    if type(value) is types.get("VisualizationMetricRecord"):
        return _visualization_metric(item)
    if type(value) is types.get("VisualizationEventRecord"):
        return _visualization_event(item)
    if type(value) is types.get("VisualizationSnapshot"):
        return {
            "run_id": item.run_id,
            "generation": item.generation,
            "sim_tick": item.sim_tick,
            "sim_time_s": item.sim_time_s,
            "sequence": item.sequence,
            "active_primitives": [_visualization_primitive(value) for value in item.active_primitives],
            "metric_samples": [_visualization_metric(value) for value in item.metric_samples],
            "events": [_visualization_event(value) for value in item.events],
        }
    if type(value) is types.get("WorldStateSnapshot"):
        return _world_snapshot(item)
    if type(value) is types.get("ObservationSnapshot"):
        return _observation_snapshot(item)
    kinematics_types = _kinematics_types()
    if type(value) is kinematics_types.get("KinematicsSolverDescriptor"):
        return _kinematics_descriptor(item)
    if type(value) is kinematics_types.get("IKSolveResponse"):
        return _ik_solve_response(item)
    return NOT_HANDLED


def _visualization_primitive(value: Any) -> dict[str, JsonValue]:
    sample_times = value.sample_times_s
    return {
        "primitive_id": value.primitive_id,
        "layer": value.layer,
        "group": value.group,
        "source": value.source,
        "kind": value.kind.value,
        "geometry": {
            "shape": list(value.geometry_m.shape),
            "values": list(value.geometry_m.values),
            "dtype": value.geometry_m.dtype,
        },
        "environment_indices": list(value.environment_indices),
        "color_rgba": list(value.color_rgba),
        "size": value.size,
        "lifetime": {
            "mode": value.lifetime.mode.value,
            "step_count": value.lifetime.step_count,
        },
        "text": None if value.text is None else [list(row) for row in value.text],
        "sample_times_s": None
        if sample_times is None
        else {"shape": list(sample_times.shape), "values": list(sample_times.values), "dtype": sample_times.dtype},
        "metadata": _portable_payload(value.metadata),
    }


def _visualization_metric(value: Any) -> dict[str, JsonValue]:
    return {
        "sequence": value.sequence,
        "run_id": value.run_id,
        "generation": value.generation,
        "sim_tick": value.sim_tick,
        "sim_time_s": value.sim_time_s,
        "series_id": value.series_id,
        "values": _portable_payload(value.values),
        "units": _portable_payload(value.units),
        "metadata": _portable_payload(value.metadata),
    }


def _visualization_event(value: Any) -> dict[str, JsonValue]:
    return {
        "sequence": value.sequence,
        "run_id": value.run_id,
        "generation": value.generation,
        "sim_tick": value.sim_tick,
        "sim_time_s": value.sim_time_s,
        "event_id": value.event_id,
        "category": value.category,
        "severity": value.severity.value,
        "message": value.message,
        "metadata": _portable_payload(value.metadata),
    }


def _kinematics_descriptor(value: Any) -> dict[str, JsonValue]:
    return {
        "api_version": value.api_version,
        "solver_id": value.solver_id,
        "solver_version": value.solver_version,
        "model_formats": list(value.model_formats),
        "joint_types": [item.value for item in value.joint_types],
        "collision_modes": [item.value for item in value.collision_modes],
        "supports_virtual_joints": value.supports_virtual_joints,
        "supports_multi_arm_chains": value.supports_multi_arm_chains,
        "supports_closed_chains": value.supports_closed_chains,
        "supports_multiple_solutions": value.supports_multiple_solutions,
        "supports_warm_start": value.supports_warm_start,
        "supports_fk_diagnostics": value.supports_fk_diagnostics,
        "cooperative_cancellation": value.cooperative_cancellation,
        "algorithms": list(value.algorithms),
        "config_schema": _portable_payload(value.config_schema),
        "distribution": value.distribution,
        "distribution_version": value.distribution_version,
        "entry_point_name": value.entry_point_name,
        "entry_point_value": value.entry_point_value,
    }


def _ik_solve_response(value: Any) -> dict[str, JsonValue]:
    return {
        "request_id": value.request_id,
        "run_id": value.run_id,
        "generation": value.generation,
        "robot_entity_id": value.robot_entity_id,
        "base_frame_id": value.base_frame_id,
        "tip_frame_id": value.tip_frame_id,
        "status": value.status.value,
        "solver_id": value.solver_id,
        "solver_version": value.solver_version,
        "solver_distribution": value.solver_distribution,
        "algorithm": value.algorithm,
        "model_digest": value.model_digest,
        "solutions": [
            {
                "joints": {
                    "joint_ids": list(solution.joints.joint_ids),
                    "positions": list(solution.joints.positions),
                    "units": list(solution.joints.units),
                },
                "achieved_pose": {
                    "reference_frame_id": solution.achieved_pose.reference_frame_id,
                    "xyz_m": list(solution.achieved_pose.xyz_m),
                    "quat_xyzw": list(solution.achieved_pose.quat_xyzw),
                },
                "position_residual_m": solution.position_residual_m,
                "orientation_residual_rad": solution.orientation_residual_rad,
            }
            for solution in value.solutions
        ],
        "iterations": value.iterations,
        "elapsed_s": value.elapsed_s,
        "collision_mode": value.collision_mode.value,
        "collision_check_performed": value.collision_check_performed,
        "world_revision": value.world_revision,
        "geometry_transform_revision": value.geometry_transform_revision,
        "failure_code": None if value.failure_code is None else value.failure_code.value,
        "message": value.message,
        "diagnostics": list(value.diagnostics),
    }


def encode_catalog_page(
    value: object,
    *,
    offset: int,
    limit: int,
) -> dict[str, JsonValue] | object:
    """Encode one bounded page of an exact public catalog DTO.

    This intentionally slices the immutable DTO before encoding entries.  A
    transport page therefore does not allocate or JSON-encode the full native
    catalog merely to discard most of it afterwards.
    """

    types = _public_types()
    item = cast(Any, value)
    if type(value) is types.get("SceneCatalogSnapshot"):
        entity_page = item.entities[offset : offset + limit]
        link_page = item.links[offset : offset + limit]
        articulation_page = item.articulations[offset : offset + limit]
        entity_total = len(item.entities)
        link_total = len(item.links)
        articulation_total = len(item.articulations)
        return {
            "run_id": item.run_id,
            "plan_digest": item.plan_digest,
            "generation": item.generation,
            "catalog_revision": item.catalog_revision,
            "content_sha256": item.content_sha256,
            "entities": [_scene_entity(entry) for entry in entity_page],
            "links": [_scene_link(entry) for entry in link_page],
            "articulations": [_scene_articulation(entry) for entry in articulation_page],
            "pagination": {
                "offset": offset,
                "limit": limit,
                "total": {
                    "entities": entity_total,
                    "links": link_total,
                    "articulations": articulation_total,
                },
                "next_offset": {
                    "entities": _next_offset(offset, len(entity_page), entity_total),
                    "links": _next_offset(offset, len(link_page), link_total),
                    "articulations": _next_offset(offset, len(articulation_page), articulation_total),
                },
            },
        }
    if type(value) is types.get("FrameCatalogSnapshot"):
        page = item.frames[offset : offset + limit]
        total = len(item.frames)
        return {
            "run_id": item.run_id,
            "plan_digest": item.plan_digest,
            "generation": item.generation,
            "catalog_revision": item.catalog_revision,
            "content_sha256": item.content_sha256,
            "frames": [_frame_descriptor(entry) for entry in page],
            "offset": offset,
            "limit": limit,
            "total": total,
            "next_offset": _next_offset(offset, len(page), total),
        }
    if type(value) is types.get("GeometryCatalogSnapshot"):
        page = item.entries[offset : offset + limit]
        total = len(item.entries)
        return {
            "run_id": item.run_id,
            "plan_digest": item.plan_digest,
            "generation": item.generation,
            "world_revision": item.world_revision,
            "catalog_revision": item.catalog_revision,
            "geometry_revision": item.geometry_revision,
            "content_sha256": item.content_sha256,
            "entries": [_geometry_entry(entry) for entry in page],
            "offset": offset,
            "limit": limit,
            "total": total,
            "next_offset": _next_offset(offset, len(page), total),
        }
    return NOT_HANDLED


def encode_plugin_instance_status(value: object, instance: str) -> dict[str, JsonValue] | object:
    """Encode one exact public plugin instance without private host internals."""

    if type(value) is not _public_types().get("PluginHostSnapshot"):
        return NOT_HANDLED
    item = cast(Any, value)
    selected = next((entry for entry in item.instances if entry.instance == instance), None)
    if selected is None:
        return None
    return {
        "status": _plugin_instance(selected),
        "host": {
            "run_id": item.run_id,
            "plan_digest": item.plan_digest,
            "state": item.state.value,
            "event_sequence": item.event_sequence,
        },
    }


def _next_offset(offset: int, page_size: int, total: int) -> int | None:
    candidate = offset + page_size
    return candidate if candidate < total else None


def chunk_result_summary(result: object) -> dict[str, JsonValue]:
    """Return a bounded terminal identity from a public ChunkResult."""

    if type(result) is not _public_types().get("ChunkResult"):
        return {}
    item = cast(Any, result)
    return {
        "chunk_id": item.chunk_id,
        "status": item.status.value,
        "accepted_sequence": item.accepted_sequence,
        "accepted_tick": item.accepted_tick,
        "started_tick": item.started_tick,
        "finished_tick": item.finished_tick,
        "planned_frames": item.planned_frames,
        "applied_batches": item.applied_batches,
        "applied_frames": item.applied_frames,
        "reason_code": item.reason_code,
    }


def _chunk_progress(progress: Any) -> dict[str, JsonValue]:
    return {
        "chunk_id": progress.chunk_id,
        "session_id": progress.session_id,
        "status": progress.status.value,
        "accepted_sequence": progress.accepted_sequence,
        "accepted_tick": progress.accepted_tick,
        "scheduled_tick": progress.scheduled_tick,
        "started_tick": progress.started_tick,
        "latest_applied_tick": progress.latest_applied_tick,
        "planned_frames": progress.planned_frames,
        "applied_frames": progress.applied_frames,
        "applied_batches": progress.applied_batches,
    }


def normalize_rgb_frame(value: object) -> RgbFrame | None:
    """Translate the exact public FastSim RGB value to the HTTP transport DTO."""

    if type(value) is not _public_types().get("CameraRgbFrame"):
        return None
    item = cast(Any, value)
    return RgbFrame(
        data=item.data,
        width=item.width_px,
        height=item.height_px,
        generation=item.generation,
        tick=item.sim_tick,
        run_id=item.run_id,
        entity_id=item.entity_id,
        sim_time_s=float(item.sim_time_s),
    )


def normalize_particle_fluid(value: object) -> ParticleFluidFrame | None:
    """Translate an exact public particle snapshot into one portable binary payload."""

    if type(value) is ParticleFluidFrame:
        return value
    if type(value) is not _public_types().get("ParticleFluidSnapshot"):
        return None
    item = cast(Any, value)
    try:
        import numpy as np
    except ImportError:
        return None
    positions = np.asarray(item.positions_m, dtype="<f8", order="C")
    velocities = np.asarray(item.velocities_m_s, dtype="<f8", order="C")
    return ParticleFluidFrame(
        data=positions.tobytes(order="C") + velocities.tobytes(order="C"),
        particle_count=item.particle_count,
        generation=item.generation,
        tick=item.sim_tick,
        sim_time_s=float(item.sim_time_s),
        run_id=item.run_id,
        entity_id=item.entity_id,
    )


def normalize_deformable(value: object) -> DeformableFrame | None:
    """Translate an exact public deformable snapshot into one portable binary payload."""

    if type(value) is DeformableFrame:
        return value
    if type(value) is not _public_types().get("DeformableSnapshot"):
        return None
    item = cast(Any, value)
    try:
        import numpy as np
    except ImportError:
        return None
    positions = np.asarray(item.positions_m, dtype="<f8", order="C")
    velocities = np.asarray(item.velocities_m_s, dtype="<f8", order="C")
    return DeformableFrame(
        data=positions.tobytes(order="C") + velocities.tobytes(order="C"),
        node_count=item.node_count,
        generation=item.generation,
        tick=item.sim_tick,
        sim_time_s=float(item.sim_time_s),
        run_id=item.run_id,
        entity_id=item.entity_id,
    )


def rgb24_to_png(frame: RgbFrame) -> bytes:
    """Encode packed RGB24 as a deterministic, lossless, non-interlaced PNG."""

    row_bytes = frame.width * 3
    scanlines = b"".join(
        b"\x00" + frame.data[offset : offset + row_bytes] for offset in range(0, len(frame.data), row_bytes)
    )
    header = struct.pack(">IIBBBBB", frame.width, frame.height, 8, 2, 0, 0, 0)
    payload = (
        b"\x89PNG\r\n\x1a\n"
        + _png_chunk(b"IHDR", header)
        + _png_chunk(b"IDAT", zlib.compress(scanlines, level=6))
        + _png_chunk(b"IEND", b"")
    )
    if len(payload) > MAX_PNG_BYTES:
        raise PublicPayloadTooLargeError("encoded PNG exceeds the response size limit")
    return payload


def rgb24_to_jpeg(frame: RgbFrame, quality: int) -> bytes:
    """Encode packed RGB24 as a low-latency baseline JPEG for live monitoring."""

    if type(quality) is not int or not 40 <= quality <= 95:
        raise PublicCodecError("JPEG quality must be between 40 and 95")
    from PIL import Image

    image = Image.frombytes("RGB", (frame.width, frame.height), frame.data)
    output = BytesIO()
    image.save(
        output,
        format="JPEG",
        quality=quality,
        optimize=False,
        progressive=False,
        subsampling=2,
    )
    payload = output.getvalue()
    if len(payload) > MAX_JPEG_BYTES:
        raise PublicPayloadTooLargeError("encoded JPEG exceeds the response size limit")
    return payload


def _png_chunk(kind: bytes, payload: bytes) -> bytes:
    return struct.pack(">I", len(payload)) + kind + payload + struct.pack(">I", zlib.crc32(kind + payload) & 0xFFFFFFFF)


def _target(target: Any) -> dict[str, JsonValue]:
    return {
        "binding_role": target.binding_role,
        "entity_id": target.entity_id,
        "resource_group": target.resource_group,
        "controller_ids": list(target.controller_ids),
        "controller_executions": [_controller_execution(item) for item in target.controller_executions],
        "command_space_ids": list(target.command_space_ids),
        "command_spaces": [_command_space(item) for item in target.command_spaces],
        "max_command_rate_hz": target.max_command_rate_hz,
        "embedded_base_joints": (
            None if target.embedded_base_joints is None else _embedded_base(target.embedded_base_joints)
        ),
    }


def _axis(axis: Any) -> dict[str, JsonValue]:
    return {"name": axis.name, "units": list(axis.units)}


def _command_space(space: Any) -> dict[str, JsonValue]:
    return {
        "command_space_id": space.command_space_id,
        "controller_ids": list(space.controller_ids),
        "axes": [_axis(axis) for axis in space.axes],
        "frame_requirement": space.frame_requirement,
        "allowed_frames": None if space.allowed_frames is None else list(space.allowed_frames),
        "default_frame": space.default_frame,
        "required_semantics": {key: list(choices) for key, choices in space.required_semantics.items()},
        "unit_rule": space.unit_rule,
        "supports_linear": space.supports_linear,
    }


def _controller_execution(item: Any) -> dict[str, JsonValue]:
    return {
        "controller_id": item.controller_id,
        "terminal_policies": list(item.terminal_policies),
        "supports_convergence": item.supports_convergence,
    }


def _embedded_base(item: Any) -> dict[str, JsonValue]:
    return {
        "declaration_id": item.declaration_id,
        "physical_joint_names": list(item.physical_joint_names),
        "units": list(item.units),
        "supported_models": list(item.supported_models),
        "controller_id": item.controller_id,
    }


def _runtime_snapshot(snapshot: Any) -> dict[str, JsonValue]:
    return {
        "run_id": snapshot.run_id,
        "state": snapshot.state.value,
        "tick": snapshot.tick,
        "sim_time_seconds": snapshot.sim_time_seconds,
        "wall_time_seconds": snapshot.wall_time_seconds,
        "generation": snapshot.generation,
    }


def _application_snapshot(snapshot: Any) -> dict[str, JsonValue]:
    return {
        "run_id": snapshot.run_id,
        "plan_digest": snapshot.plan_digest,
        "state": snapshot.state.value,
        "runtime": _runtime_snapshot(snapshot.runtime),
        "plugins": None if snapshot.plugins is None else _plugin_host(snapshot.plugins),
        "failures": [
            {
                "operation": failure.operation,
                "error_type": failure.error_type,
                "message": _redact_operation_error_text(failure.message, maximum=1024),
                "fatal": failure.fatal,
            }
            for failure in snapshot.failures
        ],
        "application_thread_id": snapshot.application_thread_id,
    }


def _world_snapshot(snapshot: Any) -> dict[str, JsonValue]:
    return {
        **_envelope(snapshot),
        "values": {path: _world_value(item) for path, item in snapshot.values.items()},
    }


def _world_value(item: Any) -> dict[str, JsonValue]:
    schema = item.schema
    return {
        "value": _portable_payload(item.value),
        "dtype": schema.dtype,
        "shape": list(schema.shape),
        "unit": schema.unit,
        "frame": schema.frame,
        "provider": schema.provider,
        "provider_version": schema.provider_version,
        "schema_version": schema.schema_version,
        "freshness": item.freshness.value,
        "age_ticks": item.age_ticks,
    }


def _observation_snapshot(snapshot: Any) -> dict[str, JsonValue]:
    return {
        **_envelope(snapshot),
        "values": {key: _observation_sample(sample) for key, sample in snapshot.values.items()},
    }


def _observation_sample(sample: Any) -> dict[str, JsonValue]:
    return {
        "key": sample.key.value,
        "entity_id": sample.entity_id.value,
        "value": _portable_payload(sample.value),
        "schema": sample.schema,
        "schema_version": sample.schema_version,
        "shape": list(sample.shape),
        "dtype": sample.dtype,
        "frame": sample.frame,
        "unit": sample.unit,
        "provider": sample.provider,
        "provider_version": sample.provider_version,
        "provenance": _portable_payload(sample.provenance),
        "freshness": sample.freshness.value,
        "age_ticks": sample.age_ticks,
        "error_code": sample.error_code,
    }


def _pose(value: Any) -> dict[str, JsonValue]:
    return {
        "frame_id": value.frame_id,
        "xyz_m": list(value.xyz_m),
        "quat_xyzw": list(value.quat_xyzw),
    }


def _twist(value: Any) -> dict[str, JsonValue]:
    return {
        "frame_id": value.frame_id,
        "linear_m_s": list(value.linear_m_s),
        "angular_rad_s": list(value.angular_rad_s),
    }


def _scene_catalog(value: Any) -> dict[str, JsonValue]:
    return {
        "run_id": value.run_id,
        "plan_digest": value.plan_digest,
        "generation": value.generation,
        "catalog_revision": value.catalog_revision,
        "content_sha256": value.content_sha256,
        "entities": [_scene_entity(item) for item in value.entities],
        "links": [_scene_link(item) for item in value.links],
        "articulations": [_scene_articulation(item) for item in value.articulations],
    }


def _scene_entity(item: Any) -> dict[str, JsonValue]:
    return {
        "entity_id": item.entity_id,
        "authored_name": item.authored_name,
        "kind": item.kind,
        "enabled": item.enabled,
        "component_identity": item.component_identity,
        "component_version": item.component_version,
        "link_ids": list(item.link_ids),
        "frame_ids": list(item.frame_ids),
        "geometry_ids": list(item.geometry_ids),
        "control_resource_groups": list(item.control_resource_groups),
    }


def _scene_link(item: Any) -> dict[str, JsonValue]:
    return {
        "link_id": item.link_id,
        "entity_id": item.entity_id,
        "authored_name": item.authored_name,
        "frame_id": item.frame_id,
        "parent_link_id": item.parent_link_id,
        "geometry_ids": list(item.geometry_ids),
    }


def _scene_articulation(item: Any) -> dict[str, JsonValue]:
    return {
        "entity_id": item.entity_id,
        "joints": [
            {
                "joint_id": joint.joint_id,
                "authored_name": joint.authored_name,
                "parent_link_id": joint.parent_link_id,
                "child_link_id": joint.child_link_id,
                "joint_type": joint.joint_type,
                "axis_frame_id": joint.axis_frame_id,
                "axis_xyz": list(joint.axis_xyz),
                "position_unit": joint.position_unit,
                "lower": joint.lower,
                "upper": joint.upper,
                "max_velocity": joint.max_velocity,
                "max_effort": joint.max_effort,
            }
            for joint in item.joints
        ],
    }


def _scene_state(value: Any) -> dict[str, JsonValue]:
    return {
        "run_id": value.run_id,
        "generation": value.generation,
        "sim_tick": value.sim_tick,
        "sim_time_s": value.sim_time_s,
        "sequence": value.sequence,
        "world_revision": value.world_revision,
        "catalog_revision": value.catalog_revision,
        "catalog_content_sha256": value.catalog_content_sha256,
        "attachment_revision": value.attachment_revision,
        "entity_states": [
            {"entity_id": item.entity_id, "pose": _pose(item.pose), "twist": _twist(item.twist)}
            for item in value.entity_states
        ],
        "link_states": [
            {"link_id": item.link_id, "pose": _pose(item.pose), "twist": _twist(item.twist)}
            for item in value.link_states
        ],
        "articulation_states": [
            {
                "entity_id": item.entity_id,
                "joint_ids": list(item.joint_ids),
                "positions": list(item.positions),
                "velocities": list(item.velocities),
                "position_units": list(item.position_units),
                "velocity_units": list(item.velocity_units),
            }
            for item in value.articulation_states
        ],
        "attachments": [
            {
                "attachment_id": item.attachment_id,
                "parent_entity_id": item.parent_entity_id,
                "child_entity_id": item.child_entity_id,
                "parent_frame_id": item.parent_frame_id,
                "child_frame_id": item.child_frame_id,
                "parent_T_child": _pose(item.parent_T_child),
                "geometry_ids": list(item.geometry_ids),
                "parent_link_id": item.parent_link_id,
                "child_link_id": item.child_link_id,
            }
            for item in value.attachments
        ],
    }


def _frame_catalog(value: Any) -> dict[str, JsonValue]:
    return {
        "run_id": value.run_id,
        "plan_digest": value.plan_digest,
        "generation": value.generation,
        "catalog_revision": value.catalog_revision,
        "content_sha256": value.content_sha256,
        "frames": [_frame_descriptor(item) for item in value.frames],
    }


def _frame_descriptor(item: Any) -> dict[str, JsonValue]:
    return {
        "frame_id": item.frame_id,
        "kind": item.kind.value,
        "parent_frame_id": item.parent_frame_id,
        "owner_entity_id": item.owner_entity_id,
        "owner_link_id": item.owner_link_id,
        "name": item.name,
    }


def _transform_stamped(value: Any) -> dict[str, JsonValue]:
    return {
        "run_id": value.run_id,
        "generation": value.generation,
        "sim_tick": value.sim_tick,
        "sim_time_s": value.sim_time_s,
        "sequence": value.sequence,
        "world_revision": value.world_revision,
        "catalog_revision": value.catalog_revision,
        "catalog_content_sha256": value.catalog_content_sha256,
        "transform_revision": value.transform_revision,
        "target_frame": value.target_frame,
        "source_frame": value.source_frame,
        "target_T_source": _pose(value.target_T_source),
    }


def _plugin_provenance(value: Any) -> dict[str, JsonValue]:
    return {
        "distribution": value.distribution,
        "distribution_version": value.distribution_version,
        "entry_point": value.entry_point,
        "entry_point_value": value.entry_point_value,
        "api_version": value.api_version,
    }


def _plugin_failure(value: Any) -> dict[str, JsonValue]:
    return {
        "instance": value.instance,
        "plugin_id": value.plugin_id,
        "phase": value.phase.value,
        "error_type": value.error_type,
        "message": _redact_operation_error_text(value.message, maximum=1024),
        "fatal": value.fatal,
        "timeout_seconds": value.timeout_seconds,
    }


def _plugin_host(value: Any) -> dict[str, JsonValue]:
    return {
        "run_id": value.run_id,
        "plan_digest": value.plan_digest,
        "state": value.state.value,
        "event_sequence": value.event_sequence,
        "instances": [_plugin_instance(item) for item in value.instances],
        "failures": [_plugin_failure(item) for item in value.failures],
        "active_task_count": value.active_task_count,
    }


def _plugin_instance(item: Any) -> dict[str, JsonValue]:
    return {
        "instance": item.instance,
        "role": item.role,
        "plugin_id": item.plugin_id,
        "plugin_version": item.plugin_version,
        "manifest_sha256": item.manifest_sha256,
        "variant": item.variant,
        "provenance": _plugin_provenance(item.provenance),
        "state": item.state.value,
        "active_task_count": item.active_task_count,
        "failure": None if item.failure is None else _plugin_failure(item.failure),
    }


def _published_plugin_event(value: Any) -> dict[str, JsonValue]:
    return {
        "run_id": value.run_id,
        "plan_digest": value.plan_digest,
        "instance": value.instance,
        "topic": value.topic,
        "qualified_topic": value.qualified_topic,
        "sequence": value.sequence,
        "published_monotonic_ns": value.published_monotonic_ns,
        "payload": _portable_payload(value.payload),
    }


def _geometry_capabilities(value: Any) -> dict[str, JsonValue]:
    return {
        "representations": [item.value for item in value.representations],
        "storage_kinds": [item.value for item in value.storage_kinds],
        "content_profiles": [item.value for item in value.content_profiles],
        "max_catalog_entries": value.max_catalog_entries,
        "max_subscription_capacity": value.max_subscription_capacity,
        "max_resource_bytes": value.max_resource_bytes,
        "max_decoded_resource_bytes": value.max_decoded_resource_bytes,
        "supports_structural_deltas": value.supports_structural_deltas,
        "supports_transform_deltas": value.supports_transform_deltas,
    }


def _geometry_catalog(value: Any) -> dict[str, JsonValue]:
    return {
        "run_id": value.run_id,
        "plan_digest": value.plan_digest,
        "generation": value.generation,
        "world_revision": value.world_revision,
        "catalog_revision": value.catalog_revision,
        "geometry_revision": value.geometry_revision,
        "content_sha256": value.content_sha256,
        "entries": [_geometry_entry(item) for item in value.entries],
    }


def _geometry_entry(value: Any) -> dict[str, JsonValue]:
    return {
        "geometry_id": value.geometry_id,
        "entity_id": value.entity_id,
        "link_id": value.link_id,
        "purpose": value.purpose.value,
        "representation": value.representation.value,
        "local_pose": _pose(value.local_pose),
        "scale_xyz": list(value.scale_xyz),
        "motion_class": value.motion_class.value,
        "collision_filter": {
            "layer": value.collision_filter.layer,
            "collides_with": list(value.collision_filter.collides_with),
        },
        "provenance_sha256": value.provenance_sha256,
        "resource_id": value.resource_id,
        "sha256": value.sha256,
        "content_profile": None if value.content_profile is None else value.content_profile.value,
        "inline": None if value.inline is None else _inline_geometry(value.inline),
    }


def _inline_geometry(value: Any) -> dict[str, JsonValue]:
    types = _public_types()
    item = cast(Any, value)
    if type(value) is types.get("InlineBox"):
        return {"representation": "box", "size_xyz_m": list(item.size_xyz_m)}
    if type(value) is types.get("InlineSphere"):
        return {"representation": "sphere", "radius_m": item.radius_m}
    if type(value) in {types.get("InlineCapsule"), types.get("InlineCylinder")}:
        return {
            "representation": item.representation.value,
            "radius_m": item.radius_m,
            "axial_length_m": item.axial_length_m,
            "axis": item.axis.value,
        }
    if type(value) is types.get("InlineHalfspace"):
        return {"representation": "halfspace"}
    if type(value) is types.get("InlineCompound"):
        return {
            "representation": "compound",
            "parts": [
                {
                    "part_id": part.part_id,
                    "local_pose": {
                        "xyz_m": list(part.local_pose.xyz_m),
                        "quat_xyzw": list(part.local_pose.quat_xyzw),
                    },
                    "scale_xyz": list(part.scale_xyz),
                    "primitive": _inline_geometry(part.primitive),
                }
                for part in item.parts
            ],
        }
    raise PublicCodecError("inline geometry has no fastsim-http/1 codec")


def _geometry_transforms(value: Any) -> dict[str, JsonValue]:
    return {
        "run_id": value.run_id,
        "generation": value.generation,
        "sim_tick": value.sim_tick,
        "sim_time_s": value.sim_time_s,
        "sequence": value.sequence,
        "world_revision": value.world_revision,
        "catalog_revision": value.catalog_revision,
        "geometry_revision": value.geometry_revision,
        "catalog_content_sha256": value.catalog_content_sha256,
        "transform_revision": value.transform_revision,
        "attachment_revision": value.attachment_revision,
        "world_frame_id": value.world_frame_id,
        "transforms": [
            {"geometry_id": item.geometry_id, "world_pose": _pose(item.world_pose)} for item in value.transforms
        ],
        "attachments": [
            {
                "attachment_id": item.attachment_id,
                "parent_entity_id": item.parent_entity_id,
                "child_entity_id": item.child_entity_id,
                "parent_frame_id": item.parent_frame_id,
                "child_frame_id": item.child_frame_id,
                "parent_T_child": _pose(item.parent_T_child),
                "geometry_ids": list(item.geometry_ids),
                "parent_link_id": item.parent_link_id,
                "child_link_id": item.child_link_id,
            }
            for item in value.attachments
        ],
    }


def geometry_resource_metadata(value: object) -> dict[str, JsonValue] | None:
    """Return remote-safe lease metadata without provider locator or lease token."""

    if type(value) is not _public_types().get("GeometryResourceLeaseDescriptor"):
        return None
    item = cast(Any, value)
    return {
        "run_id": item.run_id,
        "plan_digest": item.plan_digest,
        "generation": item.generation,
        "catalog_revision": item.catalog_revision,
        "geometry_revision": item.geometry_revision,
        "catalog_content_sha256": item.catalog_content_sha256,
        "resource_id": item.resource_id,
        "geometry_id": item.geometry_id,
        "representation": item.representation.value,
        "storage_kind": item.storage_kind.value,
        "format": item.format.value,
        "units": item.units,
        "axis_convention": {
            "up_axis": item.axis_convention.up_axis.value,
            "forward_axis": item.axis_convention.forward_axis.value,
            "handedness": item.axis_convention.handedness,
        },
        "schema": _geometry_resource_schema(item.schema),
        "byte_size": item.byte_size,
        "sha256": item.sha256,
    }


def _geometry_resource_schema(value: Any) -> dict[str, JsonValue]:
    types = _public_types()
    item = cast(Any, value)
    if type(value) is types.get("MeshResourceSchema"):
        return {
            "kind": "mesh",
            "vertex_dtype": item.vertex_dtype.value,
            "vertex_shape": list(item.vertex_shape),
            "index_dtype": item.index_dtype.value,
            "index_shape": list(item.index_shape),
            "index_byte_offset": item.index_byte_offset,
            "decoded_byte_size": item.decoded_byte_size,
        }
    if type(value) is types.get("SdfResourceSchema"):
        return {
            "kind": "sdf",
            "dtype": item.dtype.value,
            "shape_xyz": list(item.shape_xyz),
            "origin_xyz_m": list(item.origin_xyz_m),
            "cell_size_xyz_m": list(item.cell_size_xyz_m),
            "sign_convention": item.sign_convention.value,
            "decoded_byte_size": item.decoded_byte_size,
        }
    if type(value) is types.get("VoxelResourceSchema"):
        return {
            "kind": "voxel",
            "dtype": item.dtype.value,
            "shape_xyz": list(item.shape_xyz),
            "origin_xyz_m": list(item.origin_xyz_m),
            "cell_size_xyz_m": list(item.cell_size_xyz_m),
            "value_semantics": item.value_semantics.value,
            "decoded_byte_size": item.decoded_byte_size,
        }
    if type(value) is types.get("HeightfieldResourceSchema"):
        return {
            "kind": "heightfield",
            "dtype": item.dtype.value,
            "shape_yx": list(item.shape_yx),
            "origin_xy_m": list(item.origin_xy_m),
            "spacing_xy_m": list(item.spacing_xy_m),
            "height_scale_m": item.height_scale_m,
            "height_offset_m": item.height_offset_m,
            "decoded_byte_size": item.decoded_byte_size,
        }
    raise PublicCodecError("geometry resource schema has no fastsim-http/1 codec")


def _envelope(snapshot: Any) -> dict[str, JsonValue]:
    return {
        "run_id": snapshot.run_id,
        "generation": snapshot.generation,
        "sim_tick": snapshot.sim_tick,
        "sim_time_s": snapshot.sim_time_s,
        "sequence": snapshot.sequence,
        "schema_version": snapshot.schema_version,
    }


def _portable_payload(
    value: object,
    *,
    depth: int = 0,
    byte_budget: list[int] | None = None,
) -> JsonValue:
    remaining = [MAX_PORTABLE_JSON_BYTES] if byte_budget is None else byte_budget
    if depth > 16:
        raise PublicCodecError("public payload exceeds the codec depth")
    if value is None:
        _consume_json_bytes(remaining, 4)
        return None
    if type(value) is str:
        _consume_json_string(remaining, value)
        return value
    if type(value) is bool:
        _consume_json_bytes(remaining, 4 if value else 5)
        return value
    if type(value) is int:
        _consume_json_bytes(remaining, len(str(value).encode("ascii")))
        return value
    if type(value) is float:
        if not math.isfinite(value):
            raise PublicCodecError("public payload contains a non-finite float")
        _consume_json_bytes(remaining, len(repr(value).encode("ascii")))
        return value
    if type(value) is complex:
        if not math.isfinite(value.real) or not math.isfinite(value.imag):
            raise PublicCodecError("public payload contains a non-finite complex value")
        return _portable_payload(
            {"real": value.real, "imag": value.imag, "encoding": "complex128"},
            depth=depth + 1,
            byte_budget=remaining,
        )
    if type(value) is bytes:
        return _portable_payload(
            {"encoding": "binary", "byte_length": len(value), "omitted": True},
            depth=depth + 1,
            byte_budget=remaining,
        )
    if isinstance(value, Mapping):
        if len(value) > 100_000:
            raise PublicPayloadTooLargeError("public payload mapping is too large")
        if any(type(key) is not str for key in value):
            raise PublicCodecError("public payload mapping has a non-string key")
        _consume_json_bytes(remaining, 2 + max(0, len(value) - 1))
        result: dict[str, JsonValue] = {}
        for key, item in value.items():
            assert type(key) is str
            _consume_json_string(remaining, key)
            _consume_json_bytes(remaining, 1)
            result[key] = _portable_payload(item, depth=depth + 1, byte_budget=remaining)
        return result
    if isinstance(value, (tuple, list)):
        if len(value) > 100_000:
            raise PublicPayloadTooLargeError("public payload sequence is too large")
        _consume_json_bytes(remaining, 2 + max(0, len(value) - 1))
        return [_portable_payload(item, depth=depth + 1, byte_budget=remaining) for item in value]
    if isinstance(value, (set, frozenset)):
        if len(value) > 100_000:
            raise PublicPayloadTooLargeError("public payload set is too large")
        _consume_json_bytes(remaining, 2 + max(0, len(value) - 1))
        encoded = [_portable_payload(item, depth=depth + 1, byte_budget=remaining) for item in value]
        return sorted(encoded, key=repr)
    try:
        import numpy as np
    except ImportError:
        np = None  # type: ignore[assignment]
    if np is not None and isinstance(value, np.ndarray):
        if value.size <= _INLINE_ARRAY_VALUES:
            return _portable_payload(value.tolist(), depth=depth + 1, byte_budget=remaining)
        return _portable_payload(
            {
                "encoding": "binary",
                "dtype": str(value.dtype),
                "shape": [int(size) for size in value.shape],
                "byte_length": int(value.nbytes),
                "omitted": True,
            },
            depth=depth + 1,
            byte_budget=remaining,
        )
    raise PublicCodecError("public payload type has no explicit fastsim-http/1 codec")


def _consume_json_string(remaining: list[int], value: str) -> None:
    raw_size = len(value.encode("utf-8"))
    if raw_size > MAX_PORTABLE_STRING_BYTES:
        raise PublicPayloadTooLargeError("public payload contains an oversized string")
    encoded_size = len(json.dumps(value, ensure_ascii=False).encode("utf-8"))
    _consume_json_bytes(remaining, encoded_size)


def _consume_json_bytes(remaining: list[int], amount: int) -> None:
    remaining[0] -= amount
    if remaining[0] < 0:
        raise PublicPayloadTooLargeError("public payload exceeds the JSON byte limit")


__all__ = (
    "MAX_PNG_BYTES",
    "NOT_HANDLED",
    "MAX_PORTABLE_JSON_BYTES",
    "MAX_PORTABLE_STRING_BYTES",
    "PublicCodecError",
    "PublicPayloadTooLargeError",
    "chunk_result_summary",
    "encode_catalog_page",
    "encode_known_public",
    "encode_plugin_instance_status",
    "geometry_resource_metadata",
    "normalize_particle_fluid",
    "normalize_deformable",
    "normalize_rgb_frame",
    "rgb24_to_png",
    "rgb24_to_jpeg",
)
