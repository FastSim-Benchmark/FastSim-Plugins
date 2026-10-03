"""Dependency-free binary codec for portable render-state frames."""

from __future__ import annotations

import json
import math
import struct
import zlib
from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType
from typing import Any, Protocol, cast

from .errors import FSRCodecError, FSRLimitError

RENDER_STATE_PAYLOAD_CODEC = "fastsim-render-state-zlib-f32-v3"
LEGACY_RENDER_STATE_PAYLOAD_CODEC = "fastsim-render-state-zlib-f32-v1"
MAX_RENDER_STATE_BYTES = 64 << 20
MAX_RENDER_STATE_METADATA_BYTES = 1 << 20
_MAGIC = b"FSRRS1\x00\x00"
_MAGIC_V2 = b"FSRRS2\x00\x00"
_MAGIC_V3 = b"FSRRS3\x00\x00"
_HEADER = struct.Struct("<8sI")


class _FramePort(Protocol):
    articulations: tuple[object, ...]
    rigids: tuple[object, ...]
    particle_fluids: tuple[object, ...]


class _GeometryCapturePort(Protocol):
    frame: object
    geometry_transforms: object | None


class _GeometryTransformSnapshotPort(Protocol):
    run_id: str
    generation: int
    sim_tick: int
    sim_time_s: float
    sequence: int
    world_frame_id: str
    transform_revision: int
    transforms: tuple[object, ...]


class _GeometryTransformPort(Protocol):
    geometry_id: str
    world_pose: object


class _PosePort(Protocol):
    xyz_m: tuple[float, float, float]
    quat_xyzw: tuple[float, float, float, float]


class _ArticulationPort(Protocol):
    entity_id: str
    joint_names: tuple[str, ...]
    joint_positions: tuple[float, ...]
    joint_velocities: tuple[float, ...]
    joint_position_units: tuple[str, ...]
    joint_velocity_units: tuple[str, ...]
    root_position_m: tuple[float, float, float] | None
    root_orientation_xyzw: tuple[float, float, float, float] | None
    root_linear_velocity_m_s: tuple[float, float, float] | None
    root_angular_velocity_rad_s: tuple[float, float, float] | None


class _RigidPort(Protocol):
    entity_id: str
    position_m: tuple[float, float, float]
    orientation_xyzw: tuple[float, float, float, float]
    linear_velocity_m_s: tuple[float, float, float]
    angular_velocity_rad_s: tuple[float, float, float]


class _FluidPort(Protocol):
    entity_id: str
    particle_count: int
    positions_f32le: bytes


@dataclass(frozen=True, slots=True)
class FSRArticulationRenderState:
    entity_id: str
    joint_names: tuple[str, ...]
    joint_positions: tuple[float, ...]
    joint_velocities: tuple[float, ...]
    joint_position_units: tuple[str, ...]
    joint_velocity_units: tuple[str, ...]
    root_position_m: tuple[float, ...] | None
    root_orientation_xyzw: tuple[float, ...] | None
    root_linear_velocity_m_s: tuple[float, ...] | None
    root_angular_velocity_rad_s: tuple[float, ...] | None


@dataclass(frozen=True, slots=True)
class FSRRigidRenderState:
    entity_id: str
    position_m: tuple[float, ...]
    orientation_xyzw: tuple[float, ...]
    linear_velocity_m_s: tuple[float, ...]
    angular_velocity_rad_s: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class FSRParticleFluidRenderState:
    entity_id: str
    particle_count: int
    positions_f32le: bytes
    colors_rgba_f32le: bytes | None = None


@dataclass(frozen=True, slots=True)
class FSRDeformableRenderState:
    entity_id: str
    node_count: int
    positions_f32le: bytes


@dataclass(frozen=True, slots=True)
class FSRGeometryTransform:
    geometry_id: str
    position_m: tuple[float, ...]
    orientation_xyzw: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class FSRGeometryTransformSnapshot:
    run_id: str
    generation: int
    sim_tick: int
    sim_time_s: float
    sequence: int
    world_frame_id: str
    transform_revision: int
    transforms: tuple[FSRGeometryTransform, ...]


@dataclass(frozen=True, slots=True)
class FSRRenderStateFrame:
    articulations: tuple[FSRArticulationRenderState, ...]
    rigids: tuple[FSRRigidRenderState, ...]
    particle_fluids: tuple[FSRParticleFluidRenderState, ...]
    geometry_transforms: FSRGeometryTransformSnapshot | None = None
    deformables: tuple[FSRDeformableRenderState, ...] = ()
    deformable_topologies: tuple[Mapping[str, Any], ...] = ()

    def __post_init__(self) -> None:
        if not (self.articulations or self.rigids or self.particle_fluids or self.geometry_transforms or self.deformables):
            raise ValueError("render-state frame must contain at least one entity")
        entity_ids = tuple(
            state.entity_id
            for states in (self.articulations, self.rigids, self.particle_fluids, self.deformables)
            for state in states
        )
        topology_ids = tuple(item["entity_id"] for item in self.deformable_topologies)
        if len(topology_ids) != len(set(topology_ids)):
            raise ValueError("deformable topology identities must be unique")
        if len(entity_ids) != len(set(entity_ids)):
            raise ValueError("render-state entity identities must be unique")


def encode_render_state_payload(value: object) -> bytes:
    """Serialize and level-1 compress one Core-shaped render-state envelope."""

    frame = _project_frame(value)
    metadata = {
        "articulations": [
            {
                "entity_id": item.entity_id,
                "joint_names": item.joint_names,
                "joint_position_units": item.joint_position_units,
                "joint_positions": item.joint_positions,
                "joint_velocities": item.joint_velocities,
                "joint_velocity_units": item.joint_velocity_units,
                "root_angular_velocity_rad_s": item.root_angular_velocity_rad_s,
                "root_linear_velocity_m_s": item.root_linear_velocity_m_s,
                "root_orientation_xyzw": item.root_orientation_xyzw,
                "root_position_m": item.root_position_m,
            }
            for item in frame.articulations
        ],
        "particle_fluids": [
            {"entity_id": item.entity_id, "particle_count": item.particle_count, "has_colors_rgba": item.colors_rgba_f32le is not None}
            for item in frame.particle_fluids
        ],
        "rigids": [
            {
                "angular_velocity_rad_s": item.angular_velocity_rad_s,
                "entity_id": item.entity_id,
                "linear_velocity_m_s": item.linear_velocity_m_s,
                "orientation_xyzw": item.orientation_xyzw,
                "position_m": item.position_m,
            }
            for item in frame.rigids
        ],
        "schema": "fastsim-render-state-frame/3",
        "deformables": [{"entity_id": item.entity_id, "node_count": item.node_count} for item in frame.deformables],
    }
    if frame.deformable_topologies:
        metadata["deformable_topologies"] = [dict(item) for item in frame.deformable_topologies]
    if frame.geometry_transforms is not None:
        geometry = frame.geometry_transforms
        metadata["geometry_transforms"] = {
            "generation": geometry.generation,
            "run_id": geometry.run_id,
            "sequence": geometry.sequence,
            "sim_tick": geometry.sim_tick,
            "sim_time_s": geometry.sim_time_s,
            "transform_revision": geometry.transform_revision,
            "transforms": [
                {
                    "geometry_id": item.geometry_id,
                    "orientation_xyzw": item.orientation_xyzw,
                    "position_m": item.position_m,
                }
                for item in geometry.transforms
            ],
            "world_frame_id": geometry.world_frame_id,
        }
    try:
        metadata_bytes = json.dumps(
            metadata,
            allow_nan=False,
            ensure_ascii=False,
            separators=(",", ":"),
            sort_keys=True,
        ).encode("utf-8")
    except (TypeError, ValueError) as error:
        raise FSRCodecError("render-state metadata is not canonically serializable") from error
    if len(metadata_bytes) > MAX_RENDER_STATE_METADATA_BYTES:
        raise FSRLimitError("render-state metadata exceeds the 1 MiB limit")
    raw_size = _HEADER.size + len(metadata_bytes) + sum(
        len(item.positions_f32le) for item in (*frame.particle_fluids, *frame.deformables)
    )
    raw_size += sum(len(item.colors_rgba_f32le or b"") for item in frame.particle_fluids)
    if raw_size > MAX_RENDER_STATE_BYTES:
        raise FSRLimitError("uncompressed render-state payload exceeds the 64 MiB limit")
    raw = b"".join(
        (
            _HEADER.pack(_MAGIC_V3, len(metadata_bytes)),
            metadata_bytes,
            *(part for item in frame.particle_fluids for part in (item.positions_f32le, item.colors_rgba_f32le or b"")),
            *(item.positions_f32le for item in frame.deformables),
        )
    )
    encoded = zlib.compress(raw, level=1)
    if len(encoded) > MAX_RENDER_STATE_BYTES:
        raise FSRLimitError("compressed render-state payload exceeds the 64 MiB FSR frame limit")
    return encoded


def decode_render_state_payload(payload: bytes) -> FSRRenderStateFrame:
    """Bound decompression, parse exact metadata and retain packed f32 particle buffers."""

    raw = _bounded_decompress(payload)
    if len(raw) < _HEADER.size:
        raise FSRCodecError("render-state payload header is truncated")
    magic, metadata_size = _HEADER.unpack_from(raw)
    if magic not in {_MAGIC, _MAGIC_V2, _MAGIC_V3}:
        raise FSRCodecError("render-state payload magic is invalid")
    if metadata_size > MAX_RENDER_STATE_METADATA_BYTES:
        raise FSRLimitError("render-state metadata exceeds the 1 MiB limit")
    metadata_end = _HEADER.size + metadata_size
    if metadata_end > len(raw):
        raise FSRCodecError("render-state metadata is truncated")
    metadata = _metadata(raw[_HEADER.size:metadata_end])
    if {_MAGIC: "fastsim-render-state-frame/1", _MAGIC_V2: "fastsim-render-state-frame/2", _MAGIC_V3: "fastsim-render-state-frame/3"}[magic] != metadata["schema"]:
        raise FSRCodecError("render-state magic and schema disagree")
    articulations = tuple(_decode_articulation(item) for item in _array(metadata, "articulations"))
    rigids = tuple(_decode_rigid(item) for item in _array(metadata, "rigids"))
    fluids: list[FSRParticleFluidRenderState] = []
    offset = metadata_end
    for item in _array(metadata, "particle_fluids"):
        fields = {"entity_id", "particle_count"}
        if magic == _MAGIC_V3:
            fields.add("has_colors_rgba")
        selected = _exact_mapping(item, fields, "particle-fluid")
        entity_id = _text(selected["entity_id"], "particle-fluid entity_id")
        count = _positive_int(selected["particle_count"], "particle-fluid particle_count")
        byte_count = count * 3 * 4
        end = offset + byte_count
        if end > len(raw):
            raise FSRCodecError("particle-fluid f32 buffer is truncated")
        positions = raw[offset:end]
        _finite_f32(positions)
        offset = end
        colors = None
        if magic == _MAGIC_V3:
            if type(selected["has_colors_rgba"]) is not bool:
                raise FSRCodecError("particle color presence must be boolean")
            if selected["has_colors_rgba"]:
                end = offset + count * 16
                colors = raw[offset:end]
                _validate_colors(colors, count)
                offset = end
        fluids.append(FSRParticleFluidRenderState(entity_id, count, positions, colors))
    deformables = []
    for item in metadata.get("deformables", []):
        selected = _exact_mapping(item, {"entity_id", "node_count"}, "deformable")
        entity_id = _text(selected["entity_id"], "deformable entity_id")
        count = _positive_int(selected["node_count"], "deformable node_count")
        end = offset + count * 12
        if end > len(raw):
            raise FSRCodecError("deformable f32 buffer is truncated")
        positions = raw[offset:end]
        _finite_f32(positions)
        deformables.append(FSRDeformableRenderState(entity_id, count, positions))
        offset = end
    if offset != len(raw):
        raise FSRCodecError("render-state payload has trailing binary data")
    try:
        geometry = _decode_geometry_transforms(metadata.get("geometry_transforms"))
        return FSRRenderStateFrame(articulations, rigids, tuple(fluids), geometry, tuple(deformables), tuple(_validate_topology(item) for item in metadata.get("deformable_topologies", [])))
    except (TypeError, ValueError) as error:
        raise FSRCodecError("render-state frame identity contract is invalid") from error


def _bounded_decompress(payload: bytes) -> bytes:
    if type(payload) is not bytes or not payload:
        raise FSRCodecError("compressed render-state payload must be non-empty exact bytes")
    decoder = zlib.decompressobj()
    try:
        value = decoder.decompress(payload, MAX_RENDER_STATE_BYTES + 1)
        if len(value) > MAX_RENDER_STATE_BYTES or decoder.unconsumed_tail:
            raise FSRLimitError(f"decoded render-state payload exceeds {MAX_RENDER_STATE_BYTES} bytes")
        value += decoder.flush(MAX_RENDER_STATE_BYTES + 1 - len(value))
    except zlib.error as error:
        raise FSRCodecError("compressed render-state payload is invalid") from error
    if len(value) > MAX_RENDER_STATE_BYTES:
        raise FSRLimitError(f"decoded render-state payload exceeds {MAX_RENDER_STATE_BYTES} bytes")
    if not decoder.eof:
        raise FSRCodecError("compressed render-state payload is truncated")
    if decoder.unused_data:
        raise FSRCodecError("compressed render-state payload has trailing data")
    return value


def _project_frame(value: object) -> FSRRenderStateFrame:
    try:
        frame_value = getattr(value, "frame", value)
        frame = cast(_FramePort, frame_value)
        articulations = tuple(_project_articulation(item) for item in frame.articulations)
        rigids = tuple(_project_rigid(item) for item in frame.rigids)
        fluids = tuple(_project_fluid(item) for item in frame.particle_fluids)
        geometry_value = getattr(value, "geometry_transforms", None)
        geometry = None if geometry_value is None else _project_geometry_transforms(geometry_value)
        deformables = []
        for item in getattr(frame, "deformables", ()):
            count = _positive_int(item.node_count, "deformable node_count")
            positions = item.positions_f32le
            if type(positions) is not bytes or len(positions) != count * 12:
                raise ValueError("deformable positions differ from shape")
            _finite_f32(positions)
            deformables.append(FSRDeformableRenderState(_text(item.entity_id, "entity_id"), count, positions))
        topologies = []
        for item in getattr(frame, "deformable_topologies", ()):
            value = dict(item) if isinstance(item, Mapping) else {key: getattr(item, key) for key in ("entity_id", "topology", "rest_positions_m", "surface_triangles", "tetrahedra")}
            topologies.append(_validate_topology(value))
        return FSRRenderStateFrame(articulations, rigids, fluids, geometry, tuple(deformables), tuple(topologies))
    except (AttributeError, TypeError, ValueError) as error:
        raise FSRCodecError("render-state encoder requires a valid immutable Core-shaped frame") from error


def _project_articulation(value: object) -> FSRArticulationRenderState:
    item = cast(_ArticulationPort, value)
    names = _text_tuple(item.joint_names, "articulation joint_names")
    positions = _float_tuple(item.joint_positions, len(names), "articulation joint_positions")
    velocities = _float_tuple(item.joint_velocities, len(names), "articulation joint_velocities")
    units = _text_tuple(item.joint_position_units, "articulation joint_position_units")
    if len(units) != len(names) or any(unit not in {"m", "rad"} for unit in units):
        raise ValueError("articulation units must match joint names and use m or rad")
    velocity_units = _text_tuple(item.joint_velocity_units, "articulation joint_velocity_units")
    if velocity_units != tuple(f"{unit}/s" for unit in units):
        raise ValueError("articulation velocity units must close position units")
    roots = (
        _optional_float_tuple(item.root_position_m, 3, "articulation root_position_m"),
        _optional_float_tuple(item.root_orientation_xyzw, 4, "articulation root_orientation_xyzw"),
        _optional_float_tuple(item.root_linear_velocity_m_s, 3, "articulation root_linear_velocity_m_s"),
        _optional_float_tuple(item.root_angular_velocity_rad_s, 3, "articulation root_angular_velocity_rad_s"),
    )
    if any(root is None for root in roots) and any(root is not None for root in roots):
        raise ValueError("articulation root pose/twist fields must be supplied together")
    return FSRArticulationRenderState(
        _text(item.entity_id, "entity_id"),
        names,
        positions,
        velocities,
        units,
        velocity_units,
        *roots,
    )


def _project_rigid(value: object) -> FSRRigidRenderState:
    item = cast(_RigidPort, value)
    return FSRRigidRenderState(
        _text(item.entity_id, "entity_id"),
        _float_tuple(item.position_m, 3, "rigid position_m"),
        _float_tuple(item.orientation_xyzw, 4, "rigid orientation_xyzw"),
        _float_tuple(item.linear_velocity_m_s, 3, "rigid linear_velocity_m_s"),
        _float_tuple(item.angular_velocity_rad_s, 3, "rigid angular_velocity_rad_s"),
    )


def _project_fluid(value: object) -> FSRParticleFluidRenderState:
    item = cast(_FluidPort, value)
    count = _positive_int(item.particle_count, "particle-fluid particle_count")
    positions = item.positions_f32le
    if type(positions) is not bytes or len(positions) != count * 3 * 4:
        raise ValueError("particle-fluid positions_f32le differs from its shape")
    _finite_f32(positions)
    colors = getattr(item, "colors_rgba_f32le", None)
    if colors is not None:
        _validate_colors(colors, count)
    return FSRParticleFluidRenderState(_text(item.entity_id, "entity_id"), count, positions, colors)


def _validate_colors(value: bytes, count: int) -> None:
    if type(value) is not bytes or len(value) != count * 16:
        raise FSRCodecError("particle RGBA buffer differs from its shape")
    for (channel,) in struct.iter_unpack("<f", value):
        if not math.isfinite(channel) or not 0.0 <= channel <= 1.0:
            raise FSRCodecError("particle RGBA must be finite normalized values")


def _project_geometry_transforms(value: object) -> FSRGeometryTransformSnapshot:
    item = cast(_GeometryTransformSnapshotPort, value)
    transforms = tuple(_project_geometry_transform(transform) for transform in item.transforms)
    identities = tuple(transform.geometry_id for transform in transforms)
    if identities != tuple(sorted(identities)) or len(identities) != len(set(identities)):
        raise ValueError("geometry transforms must use unique deterministic geometry IDs")
    return FSRGeometryTransformSnapshot(
        run_id=_text(item.run_id, "geometry run_id"),
        generation=_positive_int(item.generation, "geometry generation"),
        sim_tick=_nonnegative_int(item.sim_tick, "geometry sim_tick"),
        sim_time_s=_nonnegative_float(item.sim_time_s, "geometry sim_time_s"),
        sequence=_positive_int(item.sequence, "geometry sequence"),
        world_frame_id=_text(item.world_frame_id, "geometry world_frame_id"),
        transform_revision=_positive_int(item.transform_revision, "geometry transform_revision"),
        transforms=transforms,
    )


def _project_geometry_transform(value: object) -> FSRGeometryTransform:
    if isinstance(value, FSRGeometryTransform):
        return FSRGeometryTransform(
            geometry_id=_text(value.geometry_id, "geometry_id"),
            position_m=_float_tuple(value.position_m, 3, "geometry position_m"),
            orientation_xyzw=_float_tuple(value.orientation_xyzw, 4, "geometry orientation_xyzw"),
        )
    item = cast(_GeometryTransformPort, value)
    pose = cast(_PosePort, item.world_pose)
    return FSRGeometryTransform(
        geometry_id=_text(item.geometry_id, "geometry_id"),
        position_m=_float_tuple(pose.xyz_m, 3, "geometry position_m"),
        orientation_xyzw=_float_tuple(pose.quat_xyzw, 4, "geometry orientation_xyzw"),
    )


def _validate_topology(value):
    item = _exact_mapping(value, {"entity_id", "topology", "rest_positions_m", "surface_triangles", "tetrahedra"}, "deformable topology")
    _text(item["entity_id"], "topology entity_id")
    if item["topology"] not in {"surface", "volume"}:
        raise FSRCodecError("unknown deformable topology")
    points = item["rest_positions_m"]
    if not isinstance(points, (list, tuple)) or not points:
        raise FSRCodecError("empty deformable rest positions")
    for point in points:
        _float_tuple(point, 3, "rest position", list_ok=True)
    for key, width in (("surface_triangles", 3), ("tetrahedra", 4)):
        if not isinstance(item[key], (list, tuple)):
            raise FSRCodecError("invalid topology array")
        for face in item[key]:
            if not isinstance(face, (list, tuple)) or len(face) != width or len(set(face)) != width or any(type(i) is not int or not 0 <= i < len(points) for i in face):
                raise FSRCodecError("topology index out of range")
    frozen = dict(item)
    for key in ("rest_positions_m", "surface_triangles", "tetrahedra"):
        frozen[key] = tuple(tuple(row) for row in item[key])
    return MappingProxyType(frozen)


def _metadata(value: bytes) -> Mapping[str, Any]:
    if not value:
        raise FSRCodecError("render-state metadata must not be empty")

    def exact_object(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
        result: dict[str, Any] = {}
        for key, item in pairs:
            if key in result:
                raise ValueError("duplicate render-state metadata key")
            result[key] = item
        return result

    try:
        decoded = json.loads(
            value.decode("utf-8"),
            object_pairs_hook=exact_object,
            parse_constant=lambda constant: (_ for _ in ()).throw(ValueError(constant)),
        )
    except (UnicodeDecodeError, ValueError, json.JSONDecodeError, RecursionError) as error:
        raise FSRCodecError("render-state metadata is invalid JSON") from error
    if not isinstance(decoded, Mapping):
        raise FSRCodecError("render-state metadata must be an object")
    expected = {"articulations", "particle_fluids", "rigids", "schema"}
    if decoded.get("schema") in {"fastsim-render-state-frame/2", "fastsim-render-state-frame/3"}:
        expected.add("deformables")
        if type(decoded.get("deformables")) is not list:
            raise FSRCodecError("deformables must be an array")
    actual = frozenset(decoded)
    if actual not in {frozenset(expected), frozenset((*expected, "geometry_transforms")), frozenset((*expected, "deformable_topologies")), frozenset((*expected, "geometry_transforms", "deformable_topologies"))}:
        raise FSRCodecError("render-state metadata fields differ from the codec contract")
    result = decoded
    if result["schema"] not in {"fastsim-render-state-frame/1", "fastsim-render-state-frame/2", "fastsim-render-state-frame/3"}:
        raise FSRCodecError("render-state payload schema is incompatible")
    return MappingProxyType(dict(result))


def _decode_geometry_transforms(value: object) -> FSRGeometryTransformSnapshot | None:
    if value is None:
        return None
    item = _exact_mapping(
        value,
        {
            "generation",
            "run_id",
            "sequence",
            "sim_tick",
            "sim_time_s",
            "transform_revision",
            "transforms",
            "world_frame_id",
        },
        "geometry transforms",
    )
    raw_transforms = item["transforms"]
    if type(raw_transforms) is not list:
        raise FSRCodecError("render-state geometry transforms must be an array")
    transforms = tuple(_decode_geometry_transform(transform) for transform in raw_transforms)
    identities = tuple(transform.geometry_id for transform in transforms)
    if identities != tuple(sorted(identities)) or len(identities) != len(set(identities)):
        raise FSRCodecError("render-state geometry transforms must use unique deterministic IDs")
    return FSRGeometryTransformSnapshot(
        run_id=_text(item["run_id"], "geometry run_id"),
        generation=_positive_int(item["generation"], "geometry generation"),
        sim_tick=_nonnegative_int(item["sim_tick"], "geometry sim_tick"),
        sim_time_s=_nonnegative_float(item["sim_time_s"], "geometry sim_time_s"),
        sequence=_positive_int(item["sequence"], "geometry sequence"),
        world_frame_id=_text(item["world_frame_id"], "geometry world_frame_id"),
        transform_revision=_positive_int(item["transform_revision"], "geometry transform_revision"),
        transforms=transforms,
    )


def _decode_geometry_transform(value: object) -> FSRGeometryTransform:
    item = _exact_mapping(value, {"geometry_id", "orientation_xyzw", "position_m"}, "geometry transform")
    return FSRGeometryTransform(
        geometry_id=_text(item["geometry_id"], "geometry_id"),
        position_m=_float_tuple(item["position_m"], 3, "geometry position_m", list_ok=True),
        orientation_xyzw=_float_tuple(
            item["orientation_xyzw"],
            4,
            "geometry orientation_xyzw",
            list_ok=True,
        ),
    )


def _decode_articulation(value: object) -> FSRArticulationRenderState:
    item = _exact_mapping(
        value,
        {
            "entity_id",
            "joint_names",
            "joint_position_units",
            "joint_positions",
            "joint_velocities",
            "joint_velocity_units",
            "root_angular_velocity_rad_s",
            "root_linear_velocity_m_s",
            "root_orientation_xyzw",
            "root_position_m",
        },
        "articulation",
    )
    names = _text_tuple(item["joint_names"], "articulation joint_names", list_ok=True)
    positions = _float_tuple(item["joint_positions"], len(names), "articulation joint_positions", list_ok=True)
    velocities = _float_tuple(
        item["joint_velocities"],
        len(names),
        "articulation joint_velocities",
        list_ok=True,
    )
    units = _text_tuple(item["joint_position_units"], "articulation joint_position_units", list_ok=True)
    if len(units) != len(names) or any(unit not in {"m", "rad"} for unit in units):
        raise FSRCodecError("articulation units must match joint names and use m or rad")
    velocity_units = _text_tuple(
        item["joint_velocity_units"],
        "articulation joint_velocity_units",
        list_ok=True,
    )
    if velocity_units != tuple(f"{unit}/s" for unit in units):
        raise FSRCodecError("articulation velocity units must close position units")
    roots = (
        _optional_float_tuple(item["root_position_m"], 3, "articulation root_position_m", list_ok=True),
        _optional_float_tuple(
            item["root_orientation_xyzw"],
            4,
            "articulation root_orientation_xyzw",
            list_ok=True,
        ),
        _optional_float_tuple(
            item["root_linear_velocity_m_s"],
            3,
            "articulation root_linear_velocity_m_s",
            list_ok=True,
        ),
        _optional_float_tuple(
            item["root_angular_velocity_rad_s"],
            3,
            "articulation root_angular_velocity_rad_s",
            list_ok=True,
        ),
    )
    if any(root is None for root in roots) and any(root is not None for root in roots):
        raise FSRCodecError("articulation root pose/twist fields must be supplied together")
    return FSRArticulationRenderState(
        _text(item["entity_id"], "entity_id"),
        names,
        positions,
        velocities,
        units,
        velocity_units,
        *roots,
    )


def _decode_rigid(value: object) -> FSRRigidRenderState:
    item = _exact_mapping(
        value,
        {"angular_velocity_rad_s", "entity_id", "linear_velocity_m_s", "orientation_xyzw", "position_m"},
        "rigid",
    )
    return FSRRigidRenderState(
        _text(item["entity_id"], "entity_id"),
        _float_tuple(item["position_m"], 3, "rigid position_m", list_ok=True),
        _float_tuple(item["orientation_xyzw"], 4, "rigid orientation_xyzw", list_ok=True),
        _float_tuple(item["linear_velocity_m_s"], 3, "rigid linear_velocity_m_s", list_ok=True),
        _float_tuple(item["angular_velocity_rad_s"], 3, "rigid angular_velocity_rad_s", list_ok=True),
    )


def _exact_mapping(value: object, fields: set[str], label: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping) or frozenset(value) != fields:
        raise FSRCodecError(f"{label} fields differ from the render-state codec contract")
    return value


def _array(value: Mapping[str, Any], key: str) -> list[Any]:
    selected = value[key]
    if type(selected) is not list:
        raise FSRCodecError(f"render-state {key} must be an array")
    return selected


def _text(value: object, label: str) -> str:
    if type(value) is not str or not value or len(value) > 256 or "\x00" in value:
        raise FSRCodecError(f"render-state {label} is invalid")
    return value


def _text_tuple(value: object, label: str, *, list_ok: bool = False) -> tuple[str, ...]:
    if (type(value) is not tuple and not (list_ok and type(value) is list)) or not value:
        raise FSRCodecError(f"render-state {label} must be a non-empty exact sequence")
    result = tuple(_text(item, label) for item in value)
    if len(result) != len(set(result)) and label.endswith("joint_names"):
        raise FSRCodecError("render-state joint names must be unique")
    return result


def _float_tuple(value: object, width: int, label: str, *, list_ok: bool = False) -> tuple[float, ...]:
    if type(value) is not tuple and not (list_ok and type(value) is list):
        raise FSRCodecError(f"render-state {label} must be an exact sequence")
    if len(value) != width:
        raise FSRCodecError(f"render-state {label} has the wrong width")
    try:
        result = tuple(float(item) for item in value if type(item) in {int, float})
    except OverflowError as error:
        raise FSRCodecError(f"render-state {label} must contain finite exact numbers") from error
    if len(result) != width or any(not math.isfinite(item) for item in result):
        raise FSRCodecError(f"render-state {label} must contain finite exact numbers")
    return result


def _optional_float_tuple(
    value: object,
    width: int,
    label: str,
    *,
    list_ok: bool = False,
) -> tuple[float, ...] | None:
    return None if value is None else _float_tuple(value, width, label, list_ok=list_ok)


def _positive_int(value: object, label: str) -> int:
    if type(value) is not int or value <= 0:
        raise FSRCodecError(f"render-state {label} must be a positive exact integer")
    return value


def _nonnegative_int(value: object, label: str) -> int:
    if type(value) is not int or value < 0:
        raise FSRCodecError(f"render-state {label} must be a non-negative exact integer")
    return value


def _nonnegative_float(value: object, label: str) -> float:
    if type(value) not in {int, float}:
        raise FSRCodecError(f"render-state {label} must be a finite non-negative number")
    try:
        result = float(cast(int | float, value))
    except OverflowError as error:
        raise FSRCodecError(f"render-state {label} must be a finite non-negative number") from error
    if not math.isfinite(result) or result < 0.0:
        raise FSRCodecError(f"render-state {label} must be a finite non-negative number")
    return result


def _finite_f32(value: bytes) -> None:
    if len(value) % 4:
        raise FSRCodecError("particle-fluid f32 buffer is not float aligned")
    if any(not math.isfinite(item[0]) for item in struct.iter_unpack("<f", value)):
        raise FSRCodecError("particle-fluid f32 buffer contains a non-finite value")


__all__ = (
    "MAX_RENDER_STATE_BYTES",
    "MAX_RENDER_STATE_METADATA_BYTES",
    "RENDER_STATE_PAYLOAD_CODEC",
    "FSRDeformableRenderState",
    "FSRArticulationRenderState",
    "FSRGeometryTransform",
    "FSRGeometryTransformSnapshot",
    "FSRParticleFluidRenderState",
    "FSRRenderStateFrame",
    "FSRRigidRenderState",
    "decode_render_state_payload",
    "encode_render_state_payload",
)
