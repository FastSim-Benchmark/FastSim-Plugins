"""Explicit fastsim-http/1 codecs for known public FastSim value types."""

from __future__ import annotations

import json
import math
from collections.abc import Mapping
from functools import lru_cache
from typing import Any, Final, cast

from .contract import JsonValue, RgbFrame

NOT_HANDLED: Final = object()
_INLINE_ARRAY_VALUES = 16_384
MAX_PORTABLE_JSON_BYTES: Final = 16 * 1024 * 1024
MAX_PORTABLE_STRING_BYTES: Final = 1024 * 1024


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
        import fastsim.runtime as runtime
    except (ImportError, AttributeError):
        return {}
    try:
        return {
            "ApplicationSnapshot": getattr(api, "ApplicationSnapshot"),
            "ApplicationStateSnapshot": getattr(api, "ApplicationStateSnapshot"),
            "ApplicationControlStatus": getattr(api, "ApplicationControlStatus"),
            "CameraRgbFrame": getattr(runtime, "CameraRgbFrame"),
            "ChunkResult": getattr(control, "ChunkResult"),
            "ControlAxisDescriptor": getattr(api, "ControlAxisDescriptor"),
            "ControlCommandSpaceDescriptor": getattr(api, "ControlCommandSpaceDescriptor"),
            "ControlContext": getattr(control, "ControlContext"),
            "ControlControllerExecutionDescriptor": getattr(api, "ControlControllerExecutionDescriptor"),
            "ControlEmbeddedBaseJointDescriptor": getattr(api, "ControlEmbeddedBaseJointDescriptor"),
            "ControlTargetDescriptor": getattr(api, "ControlTargetDescriptor"),
            "FrameCatalogSnapshot": getattr(api, "FrameCatalogSnapshot"),
            "ObservationSample": getattr(runtime, "ObservationSample"),
            "ObservationSnapshot": getattr(runtime, "ObservationSnapshot"),
            "RuntimeSnapshot": getattr(runtime, "RuntimeSnapshot"),
            "RunInfoSnapshot": getattr(api, "RunInfoSnapshot"),
            "SceneCatalogSnapshot": getattr(api, "SceneCatalogSnapshot"),
            "SceneStateSnapshot": getattr(api, "SceneStateSnapshot"),
            "TransformStamped": getattr(api, "TransformStamped"),
            "WorldStateSnapshot": getattr(runtime, "WorldStateSnapshot"),
            "WorldStateValue": getattr(runtime, "WorldStateValue"),
        }
    except AttributeError:
        return {}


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
    if type(value) is types.get("SceneStateSnapshot"):
        return _scene_state(item)
    if type(value) is types.get("FrameCatalogSnapshot"):
        return _frame_catalog(item)
    if type(value) is types.get("TransformStamped"):
        return _transform_stamped(item)
    if type(value) is types.get("WorldStateSnapshot"):
        return _world_snapshot(item)
    if type(value) is types.get("ObservationSnapshot"):
        return _observation_snapshot(item)
    return NOT_HANDLED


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
    )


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
        "failures": [
            {
                "operation": failure.operation,
                "error_type": failure.error_type,
                "fatal": failure.fatal,
            }
            for failure in snapshot.failures
        ],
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
        "entities": [
            {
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
            for item in value.entities
        ],
        "links": [
            {
                "link_id": item.link_id,
                "entity_id": item.entity_id,
                "authored_name": item.authored_name,
                "frame_id": item.frame_id,
                "parent_link_id": item.parent_link_id,
                "geometry_ids": list(item.geometry_ids),
            }
            for item in value.links
        ],
        "articulations": [
            {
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
            for item in value.articulations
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
        "frames": [
            {
                "frame_id": item.frame_id,
                "kind": item.kind.value,
                "parent_frame_id": item.parent_frame_id,
                "owner_entity_id": item.owner_entity_id,
                "owner_link_id": item.owner_link_id,
                "name": item.name,
            }
            for item in value.frames
        ],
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
    "NOT_HANDLED",
    "MAX_PORTABLE_JSON_BYTES",
    "MAX_PORTABLE_STRING_BYTES",
    "PublicCodecError",
    "PublicPayloadTooLargeError",
    "chunk_result_summary",
    "encode_known_public",
    "normalize_rgb_frame",
)
