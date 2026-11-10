from __future__ import annotations

import copy
import gc
import inspect
import logging
import math
import struct
import time
from collections import OrderedDict
from collections.abc import Callable, Mapping
from dataclasses import dataclass, replace
from hashlib import sha256
from pathlib import Path
from threading import RLock
from typing import Any, cast
from xml.etree import ElementTree

from fastsim_plugin_mission.task.unisolver.arm.context import ArmPlanningContext
from fastsim_plugin_mission.task.unisolver.arm.joint_holds import JointHoldLayout
from fastsim_plugin_mission.task.unisolver.arm.model import (
    ArmSolverModelDescriptor,
    ArmSolverReferenceLink,
)
from fastsim_plugin_mission.task.unisolver.arm.protocols import ArmMpcSession
from fastsim_plugin_mission.task.unisolver.arm.types import (
    ArmMpcStartRequest,
    BatchIkRequest,
    BatchIkResult,
    EndEffectorGoal,
    FkRequest,
    FkResult,
    IkRequest,
    IkResult,
    IkSolution,
    JointPlanRequest,
    JointTrajectory,
    MotionPlanResult,
    PlanStatus,
    PosePlanRequest,
    resolve_pose_goals,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    CUROBO_LOADED_COLLISION_SOURCE,
    AlignmentIdentity,
    AttachedCollisionSphereAttestation,
    CollisionSphereTemplate,
    CuroboAlignmentFacts,
    LinkPoseFact,
    LoadedObstaclePoseAttestation,
    SimulationAlignmentFacts,
    WorldCollisionSphere,
    WorldMeshProjection,
    WorldPose,
    _OrientedSurfaceCache,
    collision_sphere_set_sha256,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.bindings import (
    CuroboBindings,
    load_ik_bindings,
    load_model_bindings,
    load_motion_bindings,
    load_mpc_bindings,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
    RobotAlignmentSource,
    alignment_source_from_model_descriptor,
    solver_joint_state_sha256,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig
from fastsim_plugin_mission.task.unisolver.backends.curobo.readback import (
    CuroboCuboidReadback,
    CuroboMeshReadback,
    CuroboReadbackCache,
    CuroboReadbackError,
    CuroboSceneReadback,
    read_collision_checker_snapshot,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.robot_config import (
    load_robot_config,
    robot_config_with_locked_joint_positions,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.trajectory_time import trajectory_time_config
from fastsim_plugin_mission.task.unisolver.backends.curobo.world import (
    CuroboWorldMaterialization,
    CuroboWorldMaterializer,
    _mesh_file_identity,
)
from fastsim_plugin_mission.task.unisolver.core.attachments import (
    ArmContextError,
    ArmContextErrorCode,
    AttachedObject,
    attached_object_geometry_sha256,
)
from fastsim_plugin_mission.task.unisolver.core.capabilities import Capability, SolverDescriptor
from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    CollisionObject,
    CollisionPolicy,
    CollisionWorld,
    LinkPoseUpdate,
    ObjectPoseUpdate,
    WorldUpdateError,
    WorldUpdateErrorCode,
    flatten_collision_world,
    replace_collision_world,
)
from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    remove_collision_objects as remove_world_objects,
)
from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    update_link_poses as apply_link_pose_updates,
)
from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    update_object_poses as apply_object_pose_updates,
)
from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    upsert_collision_objects as apply_object_upserts,
)
from fastsim_plugin_mission.task.unisolver.core.errors import (
    ConfigurationError,
    FrameMismatchError,
    UnsupportedCapabilityError,
)
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.core.geometry import (
    Capsule,
    Cuboid,
    Cylinder,
    Sphere,
    TriangleMesh,
)
from fastsim_plugin_mission.task.unisolver.core.math import rotate_vector
from fastsim_plugin_mission.task.unisolver.core.models import (
    JointState,
    Pose,
    RobotRootState,
    RobotStateUpdateError,
    RobotStateUpdateErrorCode,
    Transform,
)
from fastsim_plugin_mission.task.unisolver.core.motion import MotionConfiguration
from fastsim_plugin_mission.task.unisolver.core.result import Err, Ok, Result

_LOG = logging.getLogger(__name__)

_BOX_TRIANGLES = (
    (0, 2, 1),
    (0, 3, 2),
    (4, 5, 6),
    (4, 6, 7),
    (0, 1, 5),
    (0, 5, 4),
    (1, 2, 6),
    (1, 6, 5),
    (2, 3, 7),
    (2, 7, 6),
    (3, 0, 4),
    (3, 4, 7),
)
_LOADED_SURFACE_TOLERANCE_M = 1.0e-6
_LOADED_POSE_ANGLE_TOLERANCE_RAD = 1.0e-6
_LOADED_POSE_FLOAT32_ULP_MULTIPLIER = 32
_ATTACHED_SPHERE_LINK = "attached_object"
_ATTACHED_FK_CENTER_TOLERANCE_M = 1.0e-5
_ATTACHED_RADIUS_TOLERANCE_M = 1.0e-6
_ATTACHED_ANCHOR_ANGLE_TOLERANCE_RAD = 1.0e-6
_NATIVE_TRAJECTORY_PROJECTION_TOLERANCE = 1.0e-6
_ATTACHED_FIT_LOCK = RLock()


@dataclass(frozen=True, slots=True)
class _RimCoverageWitness:
    section_corners: tuple[tuple[tuple[float, float, float], ...], ...]
    boundary_vertices: tuple[tuple[float, float, float], ...]

    def transformed(self, transform: Transform) -> _RimCoverageWitness:
        return _RimCoverageWitness(
            tuple(tuple(transform.compose(Transform(point)).position for point in section)
                  for section in self.section_corners),
            tuple(transform.compose(Transform(point)).position for point in self.boundary_vertices),
        )

    def coverage_margins(self, spheres: tuple[tuple[float, float, float, float], ...]) -> tuple[float, float]:
        if len(spheres) != len(self.section_corners):
            raise ConfigurationError("rim coverage witness count differs from the sphere set")
        assigned = min(
            sphere[3] - math.dist(point, sphere[:3])
            for section, sphere in zip(self.section_corners, spheres, strict=True) for point in section
        )
        boundary = min(
            max(sphere[3] - math.dist(point, sphere[:3]) for sphere in spheres)
            for point in self.boundary_vertices
        )
        margin = min(assigned, boundary)
        if not math.isfinite(margin) or margin <= 0:
            raise ConfigurationError("rim sphere conversion or readback lost certified outer-contour coverage")
        return assigned, boundary

    def coverage_margin(self, spheres: tuple[tuple[float, float, float, float], ...]) -> float:
        return min(self.coverage_margins(spheres))


@dataclass(frozen=True, slots=True)
class _AttachedSphereFit:
    object_id: str
    geometry_sha256: str
    fit_mesh_sha256: str
    anchor_link_id: str
    requested_mode: str
    requested_budget: int
    actual_count: int
    configured_capacity: int
    fallback_used: bool
    used_convex_hull: bool
    fit_type: str
    seed: int
    spheres_link: tuple[tuple[float, float, float, float], ...]
    sphere_set_sha256: str
    coverage: float
    protrusion: float
    protrusion_mean_m: float
    max_uncovered_gap_m: float
    protrusion_p95_m: float
    surface_gap_mean_m: float
    surface_gap_p95_m: float
    volume_ratio: float
    full_volume_covered: bool = False
    verified_max_protrusion_m: float | None = None
    fit_policy_key: tuple[Any, ...] = ()
    rim_witness_link: _RimCoverageWitness | None = None
    rim_verified_margin_m: float | None = None


@dataclass(frozen=True, slots=True)
class _LoadedPoseDiagnostic:
    geometry_id: str
    expected: Transform
    loaded: Transform
    position_delta_m: tuple[float, float, float]
    position_linf_error_m: float
    position_euclidean_error_m: float
    angle_error_rad: float
    position_scale_m: float
    position_float32_ulp_m: float
    position_linf_limit_m: float
    expected_position_float32_ulp_m: tuple[float, float, float]


def _loaded_vector(value: object, length: int, label: str) -> tuple[float, ...]:
    if type(value) is not tuple or len(value) != length:
        raise ConfigurationError(f"cuRobo loaded {label} must be a {length}-tuple")
    if any(type(item) not in (int, float) for item in value):
        raise ConfigurationError(f"cuRobo loaded {label} must contain real numbers")
    result = tuple(float(item) for item in value)
    if any(not math.isfinite(item) for item in result):
        raise ConfigurationError(f"cuRobo loaded {label} must be finite")
    return result


def _loaded_pose(value: object, label: str) -> Transform:
    pose = _loaded_vector(value, 7, f"{label} pose")
    try:
        return Transform(pose[:3], pose[3:])  # type: ignore[arg-type]
    except (TypeError, ValueError) as error:
        raise ConfigurationError(f"cuRobo loaded {label} pose is invalid") from error


def _loaded_pose_errors(
    expected: Transform,
    observed: Transform,
) -> tuple[tuple[float, float, float], float, float]:
    position_delta = tuple(
        observed_value - expected_value
        for expected_value, observed_value in zip(
            expected.position,
            observed.position,
            strict=True,
        )
    )
    position_error = math.sqrt(sum(value * value for value in position_delta))
    quaternion_dot = abs(
        sum(
            left * right
            for left, right in zip(
                expected.quaternion,
                observed.quaternion,
                strict=True,
            )
        )
    )
    angle_error = 2.0 * math.acos(min(1.0, max(0.0, quaternion_dot)))
    return (
        (position_delta[0], position_delta[1], position_delta[2]),
        position_error,
        angle_error,
    )


def _float32_ulp(value: float) -> float:
    finite = abs(float(value))
    if not math.isfinite(finite):
        raise ValueError("float32 ULP input must be finite")
    bits = struct.unpack("<I", struct.pack("<f", finite))[0]
    if bits >= 0x7F7FFFFF:
        return math.inf
    current = struct.unpack("<f", struct.pack("<I", bits))[0]
    following = struct.unpack("<f", struct.pack("<I", bits + 1))[0]
    return float(following - current)


def _float32_value(value: float) -> float:
    finite = float(value)
    if not math.isfinite(finite):
        raise ValueError("float32 value must be finite")
    return float(struct.unpack("<f", struct.pack("<f", finite))[0])


def _set_inward_position_bounds(
    position: Any, names: tuple[str, ...], bounds: Mapping[str, tuple[float, float]],
) -> None:
    """Represent intervals without rounding a physical boundary outwards."""
    for index, name in enumerate(names):
        lower, upper = bounds[name]
        position[0, index], position[1, index] = lower, upper
        for side, boundary, direction in ((0, lower, math.inf), (1, upper, -math.inf)):
            value = position[side, index]
            outside = float(value) < boundary if side == 0 else float(value) > boundary
            if outside:
                value.copy_(value.nextafter(value.new_tensor(direction)))
        if float(position[0, index]) > float(position[1, index]):
            raise ValueError(f"position bounds contain no representable interval: {name}")


def _loaded_pose_position_limit(expected: Transform) -> tuple[float, float, float]:
    scale = max(1.0, *(abs(value) for value in expected.position))
    ulp = _float32_ulp(scale)
    limit = _LOADED_POSE_FLOAT32_ULP_MULTIPLIER * ulp
    if not math.isfinite(limit) or limit <= 0.0:
        raise ValueError("loaded pose position limit must be finite and positive")
    return scale, ulp, limit


def _nearest_rank(values: list[float], percentile: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    index = max(0, math.ceil(percentile * len(ordered)) - 1)
    return ordered[index]


def _loaded_vertices(
    value: object,
    label: str,
) -> tuple[tuple[float, float, float], ...]:
    if type(value) is not tuple or not value:
        raise ConfigurationError(f"cuRobo loaded {label} vertices must be non-empty")
    vertices: list[tuple[float, float, float]] = []
    for vertex in value:
        values = _loaded_vector(vertex, 3, f"{label} vertex")
        vertices.append((values[0], values[1], values[2]))
    return tuple(vertices)


def _loaded_faces(value: object, vertex_count: int, label: str) -> tuple[tuple[int, int, int], ...]:
    if type(value) is not tuple or not value:
        raise ConfigurationError(f"cuRobo loaded {label} faces must be non-empty")
    faces: list[tuple[int, int, int]] = []
    for face in value:
        if type(face) is not tuple or len(face) != 3 or any(type(index) is not int for index in face):
            raise ConfigurationError(f"cuRobo loaded {label} faces must contain index triples")
        triangle = (face[0], face[1], face[2])
        if any(index < 0 or index >= vertex_count for index in triangle):
            raise ConfigurationError(f"cuRobo loaded {label} faces contain invalid vertex indices")
        faces.append(triangle)
    return tuple(faces)


@dataclass(frozen=True, slots=True)
class _ValidatedLoadedMesh:
    source_vertices: object
    source_faces: object
    mesh: tuple[tuple[tuple[float, float, float], ...], tuple[tuple[int, int, int], ...]]
    retained_bytes: int


class _LoadedMeshValidationCache:
    """Reuse validation of exact immutable CPU trees, never native state.

    Successful existing validators prove every tuple and scalar is an exact
    immutable builtin. Strong source references prevent ID reuse, and both
    identities are rechecked on every hit. Fresh native content, metadata and
    poses must still be read and attested by the caller before using the result.
    """

    def __init__(self, *, max_bytes: int = 1024 * 1024 * 1024, max_entries: int = 4096) -> None:
        if type(max_bytes) is not int or max_bytes <= 0 or type(max_entries) is not int or max_entries <= 0:
            raise ValueError("loaded mesh validation cache limits must be positive exact integers")
        self._max_bytes = max_bytes
        self._max_entries = max_entries
        self._entries: OrderedDict[tuple[int, int], _ValidatedLoadedMesh] = OrderedDict()
        self._retained_bytes = 0

    def validate(
        self, vertices: object, faces: object, label: str,
    ) -> tuple[tuple[tuple[float, float, float], ...], tuple[tuple[int, int, int], ...]]:
        key = (id(vertices), id(faces))
        previous = self._entries.get(key)
        if previous is not None and previous.source_vertices is vertices and previous.source_faces is faces:
            self._entries.move_to_end(key)
            return previous.mesh
        validated_vertices = _loaded_vertices(vertices, label)
        validated_faces = _loaded_faces(faces, len(validated_vertices), label)
        mesh = (validated_vertices, validated_faces)
        size = 1024 + 256 * (len(validated_vertices) + len(validated_faces))
        if size <= self._max_bytes:
            while self._entries and (
                len(self._entries) >= self._max_entries or self._retained_bytes + size > self._max_bytes
            ):
                _, removed = self._entries.popitem(last=False)
                self._retained_bytes -= removed.retained_bytes
            self._entries[key] = _ValidatedLoadedMesh(vertices, faces, mesh, size)
            self._retained_bytes += size
        return mesh

    def clear(self) -> None:
        self._entries.clear()
        self._retained_bytes = 0


def _loaded_world_vertices(
    vertices: tuple[tuple[float, float, float], ...], transform: Transform,
) -> tuple[tuple[float, float, float], ...]:
    """Project validated readback points without composing unused orientations."""

    origin = transform.position
    return tuple(
        (origin[0] + rotated[0], origin[1] + rotated[1], origin[2] + rotated[2])
        for vertex in vertices
        for rotated in (rotate_vector(transform.quaternion, vertex),)
    )


def _loaded_cuboid_mesh(
    dims: tuple[float, float, float],
) -> tuple[
    tuple[tuple[float, float, float], ...],
    tuple[tuple[int, int, int], ...],
]:
    if any(value <= 0.0 for value in dims):
        raise ConfigurationError("cuRobo loaded cuboid dims must be positive")
    hx, hy, hz = (value * 0.5 for value in dims)
    return (
        (
            (-hx, -hy, -hz),
            (hx, -hy, -hz),
            (hx, hy, -hz),
            (-hx, hy, -hz),
            (-hx, -hy, hz),
            (hx, -hy, hz),
            (hx, hy, hz),
            (-hx, hy, hz),
        ),
        _BOX_TRIANGLES,
    )


def _native_device_name(device: str) -> str:
    """Give Warp-backed CuRobo code an explicit CUDA device index."""

    return "cuda:0" if device == "cuda" else device


def _framed_model_value(tag: str, payload: str) -> str:
    return f"{tag}{len(payload)}:{payload}"


def _canonical_model_value(value: object) -> str | None:
    if value is None:
        return "n"
    if type(value) is bool:
        return "b1" if value else "b0"
    if type(value) is int:
        return _framed_model_value("i", str(value))
    if type(value) is float:
        return _framed_model_value("f", value.hex()) if math.isfinite(value) else None
    if isinstance(value, str):
        return _framed_model_value("s", value)
    if isinstance(value, Path):
        return _framed_model_value("p", str(value))
    if isinstance(value, (list, tuple)):
        encoded_items: list[str] = []
        for item in value:
            encoded = _canonical_model_value(item)
            if encoded is None:
                return None
            encoded_items.append(encoded)
        return _framed_model_value("l", "".join(encoded_items))
    if isinstance(value, Mapping):
        keys = tuple(value.keys())
        if any(not isinstance(key, str) for key in keys):
            return None
        encoded_items = []
        for key in sorted(key for key in keys if isinstance(key, str)):
            encoded = _canonical_model_value(value[key])
            if encoded is None:
                return None
            encoded_items.append(_framed_model_value("k", key) + encoded)
        return _framed_model_value("m", "".join(encoded_items))
    return None


def _model_names(value: object, *, allow_empty: bool = False) -> tuple[str, ...] | None:
    if not isinstance(value, (list, tuple)):
        return None
    names: list[str] = []
    for item in value:
        if not isinstance(item, str) or not item or item != item.strip():
            return None
        names.append(item)
    result = tuple(names)
    if (not result and not allow_empty) or len(result) != len(set(result)):
        return None
    return result


def _native_model_payload(model: object) -> Mapping[str, object] | None:
    kinematics = getattr(model, "kinematics_config", None)
    if kinematics is None:
        return None
    limits = getattr(kinematics, "joint_limits", None)
    cspace = getattr(kinematics, "cspace", None)
    lock_state = getattr(kinematics, "lock_jointstate", None)
    return {
        "base_link": _native_root_link(model),
        "ee_link": getattr(model, "ee_link", None),
        "joint_names": getattr(model, "joint_names", None),
        "link_names": _native_link_names(model),
        "retract_config": _tolist(
            getattr(
                model,
                "retract_config",
                getattr(model, "default_joint_position", None),
            )
        ),
        "fixed_transforms": _tolist(getattr(kinematics, "fixed_transforms", None)),
        "link_map": _tolist(getattr(kinematics, "link_map", None)),
        "joint_map": _tolist(getattr(kinematics, "joint_map", None)),
        "joint_map_type": _tolist(getattr(kinematics, "joint_map_type", None)),
        "joint_offset_map": _tolist(getattr(kinematics, "joint_offset_map", None)),
        "store_link_map": _tolist(getattr(kinematics, "store_link_map", None)),
        "link_chain_map": _tolist(getattr(kinematics, "link_chain_map", None)),
        "link_spheres": _tolist(getattr(kinematics, "link_spheres", None)),
        "link_sphere_idx_map": _tolist(getattr(kinematics, "link_sphere_idx_map", None)),
        "total_spheres": getattr(kinematics, "total_spheres", None),
        "joint_limits": {
            "joint_names": getattr(limits, "joint_names", None),
            "position": _tolist(getattr(limits, "position", None)),
            "velocity": _tolist(getattr(limits, "velocity", None)),
            "acceleration": _tolist(getattr(limits, "acceleration", None)),
            "jerk": _tolist(getattr(limits, "jerk", None)),
            "effort": _tolist(getattr(limits, "effort", None)),
        },
        "cspace": {
            "joint_names": getattr(cspace, "joint_names", None),
            "retract_config": _tolist(
                getattr(
                    cspace,
                    "retract_config",
                    getattr(cspace, "default_joint_position", None),
                )
            ),
            "cspace_distance_weight": _tolist(getattr(cspace, "cspace_distance_weight", None)),
            "null_space_weight": _tolist(getattr(cspace, "null_space_weight", None)),
        },
        "locked_joint_state": (
            None
            if lock_state is None
            else {
                "joint_names": getattr(lock_state, "joint_names", None),
                "position": _tolist(getattr(lock_state, "position", None)),
            }
        ),
    }


def _native_root_link(model: object) -> object:
    root_link = getattr(model, "base_link", None)
    if root_link is not None:
        return root_link
    kinematics = getattr(model, "kinematics_config", None)
    return getattr(kinematics, "base_link", None)


def _native_link_names(model: object) -> object:
    link_names = getattr(model, "link_names", None)
    if link_names is not None:
        return link_names
    kinematics = getattr(model, "kinematics_config", None)
    return getattr(kinematics, "all_link_names", None)


def _urdf_fixed_root_references(
    robot_config: Mapping[str, object],
    root_link: str,
) -> tuple[ArmSolverReferenceLink, ...] | None:
    """Return the solver root and its fixed-link descendants from the locked URDF."""

    try:
        robot_cfg = robot_config["robot_cfg"]
        if not isinstance(robot_cfg, Mapping):
            return None
        kinematics = robot_cfg["kinematics"]
        if not isinstance(kinematics, Mapping):
            return None
        raw_urdf_path = kinematics["urdf_path"]
        if not isinstance(raw_urdf_path, (str, Path)) or not str(raw_urdf_path):
            return None
        urdf_path = Path(raw_urdf_path).expanduser()
        if not urdf_path.is_absolute():
            from curobo.content import get_assets_path

            urdf_path = Path(get_assets_path()) / urdf_path
        urdf_path = urdf_path.resolve(strict=True)
        document = ElementTree.parse(urdf_path).getroot()
    except (ImportError, KeyError, OSError, ElementTree.ParseError):
        return None

    def local_name(tag: str) -> str:
        return tag.rsplit("}", 1)[-1]

    def child_value(element: ElementTree.Element, name: str, field: str) -> str:
        return next(
            (
                child.get(field, "")
                for child in element
                if isinstance(child.tag, str) and local_name(child.tag) == name
            ),
            "",
        )

    def origin_transform(element: ElementTree.Element) -> Transform | None:
        origin = next(
            (
                child
                for child in element
                if isinstance(child.tag, str) and local_name(child.tag) == "origin"
            ),
            None,
        )
        try:
            xyz = tuple(
                float(value)
                for value in (
                    "0 0 0" if origin is None else origin.get("xyz", "0 0 0")
                ).split()
            )
            roll, pitch, yaw = tuple(
                float(value)
                for value in (
                    "0 0 0" if origin is None else origin.get("rpy", "0 0 0")
                ).split()
            )
            if len(xyz) != 3 or any(
                not math.isfinite(value) for value in (*xyz, roll, pitch, yaw)
            ):
                return None
        except (TypeError, ValueError):
            return None
        cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
        cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
        cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
        return Transform(
            (xyz[0], xyz[1], xyz[2]),
            (
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
            ),
        )

    if (
        not isinstance(document.tag, str)
        or local_name(document.tag) != "robot"
        or root_link
        not in {
            element.get("name", "")
            for element in document.iter()
            if isinstance(element.tag, str) and local_name(element.tag) == "link"
        }
    ):
        return None

    fixed_by_parent: dict[str, list[tuple[str, Transform]]] = {}
    locked_values = dict(kinematics.get("lock_joints", {}))
    for element in document.iter():
        if element.tag == "joint":
            mimic = element.find("mimic")
            if mimic is not None and mimic.get("joint") in locked_values:
                locked_values[element.get("name")] = (
                    locked_values[mimic.get("joint")] * float(mimic.get("multiplier", "1"))
                    + float(mimic.get("offset", "0"))
                )
    for element in document.iter():
        if not isinstance(element.tag, str) or local_name(element.tag) != "joint":
            continue
        joint_type = element.get("type")
        if joint_type != "fixed" and element.get("name") not in locked_values:
            continue
        parent = child_value(element, "parent", "link")
        child = child_value(element, "child", "link")
        transform = origin_transform(element)
        if not parent or not child or transform is None:
            return None
        if joint_type != "fixed":
            axis_element = element.find("axis")
            axis_text = "1 0 0" if axis_element is None else axis_element.get("xyz", "1 0 0")
            axis = tuple(float(v) for v in axis_text.split())
            length = math.sqrt(sum(v * v for v in axis))
            if len(axis) != 3 or length == 0:
                return None
            x, y, z = (v / length for v in axis)
            coordinate = locked_values[element.get("name")]
            if joint_type == "prismatic":
                movement = Transform((x * coordinate, y * coordinate, z * coordinate))
            elif joint_type in {"revolute", "continuous"}:
                sine = math.sin(coordinate / 2)
                movement = Transform(quaternion=(math.cos(coordinate / 2), x * sine, y * sine, z * sine))
            else:
                return None
            transform = transform.compose(movement)
        fixed_by_parent.setdefault(parent, []).append((child, transform))

    references = [ArmSolverReferenceLink(root_link, Transform())]
    pending = [(root_link, Transform())]
    seen = {root_link}
    while pending:
        parent, root_to_parent = pending.pop()
        for child, parent_to_child in fixed_by_parent.get(parent, ()):
            if child in seen:
                return None
            seen.add(child)
            root_to_child = root_to_parent.compose(parent_to_child)
            references.append(ArmSolverReferenceLink(child, root_to_child))
            pending.append((child, root_to_child))
    return tuple(references)


def _native_model_descriptor(
    robot_config: Mapping[str, object],
    model: object,
) -> ArmSolverModelDescriptor | None:
    root_link = _native_root_link(model)
    joint_names = _model_names(getattr(model, "joint_names", None))
    link_names = _model_names(_native_link_names(model), allow_empty=True)
    payload = _native_model_payload(model)
    reference_links = (
        _urdf_fixed_root_references(robot_config, root_link)
        if isinstance(root_link, str)
        else None
    )
    if reference_links is None and isinstance(root_link, str):
        reference_links = (ArmSolverReferenceLink(root_link, Transform()),)
    if (
        not isinstance(root_link, str)
        or not root_link
        or root_link != root_link.strip()
        or joint_names is None
        or link_names is None
        or payload is None
        or reference_links is None
    ):
        return None
    canonical = _canonical_model_value(
        {
            "schema": "fastsim_plugin_mission.task-curobo-loaded-model-v1",
            "resolved_robot_config": robot_config,
            "native_model": payload,
            "published_reference_links": tuple(
                {
                    "link_id": reference.link_id,
                    "solver_root_to_link_neutral": {
                        "position": reference.solver_root_to_link_neutral.position,
                        "quaternion_wxyz": reference.solver_root_to_link_neutral.quaternion,
                    },
                }
                for reference in reference_links
            ),
        }
    )
    if canonical is None:
        return None
    model_sha256 = sha256(canonical.encode("utf-8")).hexdigest()
    return ArmSolverModelDescriptor(
        model_id=f"curobo:{root_link}:{model_sha256[:16]}",
        model_sha256=model_sha256,
        root_link=root_link,
        joint_names=joint_names,
        reference_links=reference_links,
        multi_robot_isolation=False,
    )


def _load_native_robot_model(
    robot_config: Mapping[str, object],
    bindings: CuroboBindings,
    device: str,
    velocity_limits: Mapping[str, float] | None = None,
) -> tuple[object | None, object | None]:
    device_config_cls = bindings.device_config_cls
    kinematics_config_cls = bindings.kinematics_config_cls
    kinematics_cls = bindings.kinematics_cls
    from_robot_yaml_file = getattr(
        kinematics_config_cls,
        "from_robot_yaml_file",
        None,
    )
    if not callable(device_config_cls) or not callable(from_robot_yaml_file) or not callable(kinematics_cls):
        return None, None
    device_config = device_config_cls(device=device)
    v2_config = _v2_robot_config(robot_config)
    robot_cfg = v2_config.get("robot_cfg")
    kinematics = robot_cfg.get("kinematics") if isinstance(robot_cfg, dict) else None
    configured_tools = list(kinematics.get("tool_frames", ())) if isinstance(kinematics, dict) else []
    collision_links = list(kinematics.get("collision_link_names", ())) if isinstance(kinematics, dict) else []
    tool_frames = list(dict.fromkeys((*configured_tools, *collision_links)))
    native_config = from_robot_yaml_file(
        v2_config,
        tool_frames=tool_frames or None,
        device_cfg=device_config,
    )
    native_kinematics = getattr(native_config, "kinematics_config", None)
    all_link_names = tuple(str(name) for name in getattr(native_kinematics, "all_link_names", ()))
    complete_tool_frames = list(dict.fromkeys((*configured_tools, *all_link_names)))
    if complete_tool_frames != tool_frames:
        native_config = from_robot_yaml_file(
            v2_config,
            tool_frames=complete_tool_frames,
            device_cfg=device_config,
        )
    if velocity_limits:
        _set_native_velocity_limits(native_config, velocity_limits, bindings)
    return native_config, kinematics_cls(native_config)


def _set_native_velocity_limits(config: Any, limits: Mapping[str, float], bindings: CuroboBindings) -> None:
    """Set absolute bounds on a newly built public KinematicsCfg, before use.

    Non-unit cuRobo CSpace velocity scales can be applied again during loader
    construction and KinematicsParams.clone(). Keep scales at one and pass an
    explicit KinematicsCfg to native factories so every clone keeps the bounds.
    """
    params = config.kinematics_config
    if set(limits) != set(params.joint_names):
        raise ConfigurationError("joint_velocity_limits must exactly match native active joint names")
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0
           for v in limits.values()):
        raise ConfigurationError("joint_velocity_limits must be finite and positive")
    if not bool(bindings.torch.all(params.cspace.velocity_scale == 1.0)):
        raise ConfigurationError("absolute joint_velocity_limits require unit native velocity_scale")
    tensor = params.joint_limits.velocity
    values = bindings.torch.tensor([limits[n] for n in params.joint_names], device=tensor.device, dtype=tensor.dtype)
    if bool(bindings.torch.any(values > tensor.abs().amin(dim=0))):
        raise ConfigurationError("joint_velocity_limits cannot exceed native URDF bounds")
    tensor[0].copy_(-values)
    tensor[1].copy_(values)


def _tolist(value: Any) -> Any:
    if value is None:
        return None
    if hasattr(value, "detach"):
        value = value.detach()
    if hasattr(value, "cpu"):
        value = value.cpu()
    if hasattr(value, "tolist"):
        return value.tolist()
    return value


def _scalar(value: Any, index: int | None = None) -> Any:
    if value is None:
        return None
    value = _tolist(value)
    while isinstance(value, (list, tuple)):
        if not value:
            return None
        value = value[0 if index is None else index]
        index = None
    if hasattr(value, "item"):
        value = value.item()
    return value


def _vector(value: Any, length: int) -> tuple[float, ...]:
    value = _tolist(value)
    while isinstance(value, list) and len(value) == 1 and isinstance(value[0], list):
        value = value[0]
    result = tuple(float(item) for item in value)
    if len(result) != length:
        raise RuntimeError(f"cuRobo returned vector length {len(result)}, expected {length}")
    return result


def _matrix(value: Any) -> tuple[tuple[float, ...], ...] | None:
    if value is None:
        return None
    value = _tolist(value)
    while (
        isinstance(value, list)
        and len(value) == 1
        and isinstance(value[0], list)
        and value[0]
        and isinstance(value[0][0], list)
    ):
        value = value[0]
    if value and not isinstance(value[0], list):
        value = [value]
    return tuple(tuple(float(item) for item in row) for row in value)


def _project_trajectory_matrix(
    value: Any,
    *,
    native_names: tuple[str, ...],
    requested_names: tuple[str, ...],
) -> tuple[tuple[float, ...], ...] | None:
    matrix = (
        tuple(tuple(float(item) for item in row) for row in value)
        if isinstance(value, tuple) and all(isinstance(row, tuple) for row in value)
        else _matrix(value)
    )
    if matrix is None:
        return None
    indices = tuple(native_names.index(name) for name in requested_names)
    for row in matrix:
        if len(row) != len(native_names):
            raise RuntimeError(f"cuRobo returned trajectory width {len(row)}, expected {len(native_names)}")
    return tuple(tuple(row[index] for index in indices) for row in matrix)


def _successful(result: Any) -> bool:
    success = getattr(result, "success", None)
    if success is None:
        return False
    return _any_truthy(_tolist(success))


def _any_truthy(value: Any) -> bool:
    if isinstance(value, (list, tuple)):
        return any(_any_truthy(item) for item in value)
    if hasattr(value, "item"):
        value = value.item()
    return bool(value)


def _status_from_result(result: Any) -> PlanStatus:
    if _successful(result):
        return PlanStatus.SUCCESS
    text = str(getattr(result, "status", "")).lower()
    return PlanStatus.TIMEOUT if "timeout" in text else PlanStatus.INFEASIBLE


def _constraint_bounds(result: Any) -> dict[str, dict[str, float]] | None:
    metrics = getattr(result, "metrics", None)
    costs_and_constraints = getattr(metrics, "costs_and_constraints", None)
    if costs_and_constraints is None:
        return None
    summary: dict[str, dict[str, float]] = {}
    for group_name in ("constraints", "hybrid_costs_constraints"):
        group = getattr(costs_and_constraints, group_name, None)
        names = getattr(group, "names", None)
        values = getattr(group, "values", None)
        if not isinstance(names, (list, tuple)) or not isinstance(values, (list, tuple)):
            continue
        if len(names) != len(values):
            return None
        for name, value in zip(names, values, strict=True):
            if not isinstance(name, str) or not name:
                return None
            pending = [_tolist(value)]
            finite: list[float] = []
            while pending:
                item = pending.pop()
                if isinstance(item, (list, tuple)):
                    pending.extend(item)
                elif type(item) in (int, float) and math.isfinite(float(item)):
                    finite.append(float(item))
            if finite:
                summary[f"{group_name}.{name}"] = {
                    "minimum": min(finite),
                    "maximum": max(finite),
                }
    return summary or None


@dataclass(frozen=True, slots=True)
class RobotCollisionSphere:
    """One cuRobo robot collision sphere expressed in an explicit frame."""

    sphere_id: str
    link_id: str
    frame_id: FrameId
    center: tuple[float, float, float]
    radius: float


class _SceneConfigFactory:
    def __init__(self, scene_cls: Any) -> None:
        self._scene_cls = scene_cls

    def from_dict(self, data: Mapping[str, object]) -> object:
        return self._scene_cls.create(dict(data))


def _v2_robot_config(robot_config: Mapping[str, object]) -> dict[str, object]:
    """Translate superseded robot keys to the cuRobo v2 public schema."""

    result = copy.deepcopy(dict(robot_config))
    robot_cfg = result.get("robot_cfg")
    if not isinstance(robot_cfg, dict):
        return result
    kinematics = robot_cfg.get("kinematics")
    if not isinstance(kinematics, dict):
        return result
    kinematics.pop("use_usd_kinematics", None)
    ee_link = kinematics.pop("ee_link", None)
    if "tool_frames" not in kinematics and isinstance(ee_link, str) and ee_link:
        kinematics["tool_frames"] = [ee_link]
    cspace = kinematics.get("cspace")
    if isinstance(cspace, dict):
        retract = cspace.pop("retract_config", None)
        if "default_joint_position" not in cspace and retract is not None:
            cspace["default_joint_position"] = retract
    return result


def _configured_collision_sphere_templates(
    robot_config: Mapping[str, object],
) -> tuple[CollisionSphereTemplate, ...]:
    robot_cfg = robot_config.get("robot_cfg")
    kinematics = robot_cfg.get("kinematics") if isinstance(robot_cfg, Mapping) else None
    configured = kinematics.get("collision_spheres") if isinstance(kinematics, Mapping) else None
    if not isinstance(configured, Mapping):
        return ()
    result: list[CollisionSphereTemplate] = []
    for link_name, link_spheres in configured.items():
        if not isinstance(link_name, str) or not isinstance(link_spheres, list):
            return ()
        for local_index, sphere in enumerate(link_spheres):
            if not isinstance(sphere, Mapping):
                return ()
            radius = sphere.get("radius")
            center = sphere.get("center")
            if isinstance(radius, (int, float)) and float(radius) > 0.0 and isinstance(center, (list, tuple)):
                result.append(
                    CollisionSphereTemplate(
                        f"{link_name}/sphere_{local_index}",
                        link_name,
                        tuple(center),
                        float(radius),
                    )
                )
    return tuple(result)


def _attachment_slots(robot_config: Mapping[str, object]) -> dict[str, str]:
    robot_cfg = robot_config.get("robot_cfg")
    kin = robot_cfg.get("kinematics") if isinstance(robot_cfg, Mapping) else None
    links = kin.get("extra_links") if isinstance(kin, Mapping) else None
    return {
        name: link["parent_link_name"]
        for name, link in (links.items() if isinstance(links, Mapping) else ())
        if (name == _ATTACHED_SPHERE_LINK or name.startswith(_ATTACHED_SPHERE_LINK + "_"))
        and isinstance(link, Mapping) and isinstance(link.get("parent_link_name"), str)
    }


def _attachment_slot(robot_config: Mapping[str, object], attachment: AttachedObject) -> str:
    slots = tuple(name for name, anchor in _attachment_slots(robot_config).items() if anchor == attachment.robot_link)
    if len(slots) == 1:
        return slots[0]
    if not slots and not _attachment_slots(robot_config):
        return _ATTACHED_SPHERE_LINK  # Preserve the legacy missing-capacity diagnostic.
    raise ConfigurationError(
        f"payload anchor {attachment.robot_link!r} must have exactly one configured collision slot"
    )


@dataclass(frozen=True, slots=True)
class _CompoundSphereFit:
    """One native slot, retaining each member's independent fit certificate."""

    members: tuple[_AttachedSphereFit, ...]
    spheres_link: tuple[tuple[float, float, float, float], ...]

    @property
    def configured_capacity(self) -> int:
        return self.members[0].configured_capacity


def _active_payload_capacities(
    robot_config: Mapping[str, Any], anchors: tuple[str, ...],
) -> dict[str, Any]:
    """Compact only unoccupied slots; preserve every active allocation and shape."""
    result = copy.deepcopy(dict(robot_config))
    slots = _attachment_slots(result)
    if set(anchors) - set(slots.values()):
        raise ConfigurationError("active payload anchors must be declared anchors")
    kin = result["robot_cfg"]["kinematics"]
    allocations = kin.get("extra_collision_spheres", {})
    for slot, anchor in slots.items():
        if type(allocations.get(slot)) is not int or allocations[slot] < 1:
            raise ConfigurationError("active payload slots require positive declared capacities")
        if anchor not in anchors:
            # Native extra links remain available for FK; a single negative-radius
            # placeholder carries no active collision geometry.
            allocations[slot] = 1
    if len(_configured_collision_sphere_templates(result)) + sum(allocations.values()) > 32767:
        raise ConfigurationError("active payload capacities exceed native sphere index range")
    return result


def _attachment_config_error(
    robot_config: Mapping[str, object],
    attachment: AttachedObject,
) -> ArmContextError | None:
    try:
        slot = _attachment_slot(robot_config, attachment)
    except ConfigurationError as error:
        return ArmContextError(ArmContextErrorCode.ATTACHMENT_ANCHOR_MISMATCH, str(error))
    robot_cfg = robot_config.get("robot_cfg")
    kinematics = robot_cfg.get("kinematics") if isinstance(robot_cfg, Mapping) else None
    if not isinstance(kinematics, Mapping):
        return ArmContextError(
            ArmContextErrorCode.ATTACHMENT_ANCHOR_MISMATCH,
            "cuRobo robot config has no kinematics mapping for attached_object",
        )
    allocations = kinematics.get("extra_collision_spheres")
    configured_slots = allocations.get(slot) if isinstance(allocations, Mapping) else None
    if type(configured_slots) is not int or configured_slots <= 0:
        rendered = "missing" if configured_slots is None else repr(configured_slots)
        return ArmContextError(
            ArmContextErrorCode.ATTACHMENT_SLOT_CAPACITY,
            "cuRobo attached_object sphere allocation is "
            f"{rendered}; configure a positive "
            "robot_cfg.kinematics.extra_collision_spheres.attached_object capacity. "
            "The public explicit-budget fit's actual count is checked against this capacity",
        )
    extra_links = kinematics.get("extra_links")
    link = extra_links.get(slot) if isinstance(extra_links, Mapping) else None
    expected_transform = (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    raw_transform = link.get("fixed_transform") if isinstance(link, Mapping) else None
    try:
        fixed_transform = (
            tuple(float(value) for value in raw_transform) if isinstance(raw_transform, (list, tuple)) else None
        )
    except (TypeError, ValueError):
        fixed_transform = None
    if (
        not isinstance(link, Mapping)
        or link.get("link_name") != slot
        or link.get("parent_link_name") != attachment.robot_link
        or str(link.get("joint_type", "")).upper() != "FIXED"
        or fixed_transform != expected_transform
    ):
        return ArmContextError(
            ArmContextErrorCode.ATTACHMENT_ANCHOR_MISMATCH,
            "configured extra link 'attached_object' must be an identity FIXED "
            f"child of authored attachment anchor {attachment.robot_link!r}",
        )
    return None


def _configured_attachment_link(robot_config: Mapping[str, object]) -> str | None:
    robot_cfg = robot_config.get("robot_cfg")
    kinematics = robot_cfg.get("kinematics") if isinstance(robot_cfg, Mapping) else None
    extra_links = kinematics.get("extra_links") if isinstance(kinematics, Mapping) else None
    attached = extra_links.get(_ATTACHED_SPHERE_LINK) if isinstance(extra_links, Mapping) else None
    parent = attached.get("parent_link_name") if isinstance(attached, Mapping) else None
    return parent if type(parent) is str and parent else None


def _alignment_world_pose(pose: Pose) -> WorldPose:
    return WorldPose(pose.position, pose.quaternion)


def _same_world_pose(left: WorldPose, right: WorldPose) -> bool:
    if math.dist(left.position_m, right.position_m) > 1.0e-9:
        return False
    dot = abs(
        sum(
            a * b
            for a, b in zip(
                left.quaternion_wxyz,
                right.quaternion_wxyz,
                strict=True,
            )
        )
    )
    return abs(1.0 - dot) <= 1.0e-9


def _collision_cache_for(
    configured: Mapping[str, int],
    materialized: CuroboWorldMaterialization,
) -> dict[str, int]:
    """Grow configured native capacities to fit one materialized snapshot."""

    result = {str(name): int(value) for name, value in configured.items()}
    cuboid_key = next(
        (name for name in ("cuboid", "primitive", "obb") if name in result),
        "cuboid",
    )
    result[cuboid_key] = max(
        result.get(cuboid_key, 0),
        materialized.cuboid_count,
    )
    result["mesh"] = max(result.get("mesh", 0), materialized.mesh_count)
    return result


def _collision_cache_covers(
    capacity: Mapping[str, int] | None,
    materialized: CuroboWorldMaterialization,
) -> bool:
    if capacity is None:
        return False
    cuboid_capacity = next(
        (int(capacity[name]) for name in ("cuboid", "primitive", "obb") if name in capacity),
        0,
    )
    return cuboid_capacity >= materialized.cuboid_count and int(capacity.get("mesh", 0)) >= materialized.mesh_count


def _native_mesh_cache_conflicts(
    cached: Mapping[str, str] | None,
    materialized: CuroboWorldMaterialization,
) -> bool:
    """Detect a same-name mesh replacement unsafe for CuRobo's Warp cache."""

    if cached is None:
        return False
    return any(
        cached.get(collision_id, signature) != signature
        for collision_id, signature in materialized.native_mesh_signatures
    )


def _native_mesh_cache_exhausted(
    cached: Mapping[str, str] | None,
    capacity: Mapping[str, int] | None,
    materialized: CuroboWorldMaterialization,
) -> bool:
    """Bound name-keyed Warp meshes accumulated over one solver lifetime."""

    if cached is None or capacity is None:
        return False
    admitted = {collision_id for collision_id, _ in materialized.native_mesh_signatures}
    return len(set(cached) | admitted) > int(capacity.get("mesh", 0))


def _release_solver(solver: object | None) -> None:
    if solver is None:
        return
    reset_error: BaseException | None = None
    reset = getattr(solver, "reset", None)
    if callable(reset):
        try:
            reset()
        except BaseException as error:
            reset_error = error
    destroy = getattr(solver, "destroy", None)
    if callable(destroy):
        try:
            destroy()
        except BaseException as error:
            if reset_error is None:
                raise
            reset_error.add_note(f"cuRobo solver destroy also failed: {type(error).__name__}: {error}")
    if reset_error is not None:
        raise reset_error


def _release_solver_after_failure(
    solver: object | None,
    failure: BaseException,
) -> None:
    try:
        _release_solver(solver)
    except BaseException as cleanup_error:
        failure.add_note(f"cuRobo solver cleanup also failed: {type(cleanup_error).__name__}: {cleanup_error}")


class CuroboWorkspace:
    """Serialize resident solve profiles without discarding their native caches."""

    def __init__(self) -> None:
        self.lock = RLock()
        self.owner: CuroboBackend | None = None

    def activate(self, backend: CuroboBackend) -> None:
        if self.owner is backend:
            return
        if self.owner is not None and self.owner._active_mpc_session is not None:
            raise RuntimeError("cannot switch cuRobo profiles while an MPC session is active")
        self.owner = backend


class CuroboBackend:
    """Standalone cuRobo arm solver.

    The backend owns cuRobo and CUDA state only. The caller supplies framed
    robot state, goals and explicit collision-world updates, and remains
    responsible for robot I/O.
    """

    descriptor = SolverDescriptor(
        backend_id="curobo",
        backend_version="0.1",
        capabilities=frozenset(
            {
                Capability.ARM_IK,
                Capability.ARM_FK,
                Capability.ARM_MOTION_PLANNING,
                Capability.ARM_REALTIME_MPC,
                Capability.WORLD_COLLISION_CONTROL,
                Capability.WORLD_ATTACHMENT_CONTROL,
            }
        ),
        thread_safe=False,
    )

    def __init__(
        self,
        config: CuroboConfig,
        *,
        model_bindings_loader: Callable[[], CuroboBindings] = load_model_bindings,
        motion_bindings_loader: Callable[[], CuroboBindings] = load_motion_bindings,
        ik_bindings_loader: Callable[[], CuroboBindings] = load_ik_bindings,
        mpc_bindings_loader: Callable[[], CuroboBindings] = load_mpc_bindings,
    ) -> None:
        if not isinstance(config, CuroboConfig):
            raise TypeError("config must be a CuroboConfig")
        self.config = config
        self._physical_hold_positions = dict(config.physical_hold_positions)
        self._fixed_model = False
        self._motion_configuration: MotionConfiguration | None = None
        self._profiles: tuple[CuroboConfig, ...] = ()
        self._profile_locked_joints: dict[str, float] = {}
        self._profile_joint_names: tuple[str, ...] = ()
        self._profile_ee: str | None = None
        self._profile_locks_ready = True
        self._resident_velocity_limits = dict(config.joint_velocity_limits)
        self._resident_collision_cache = dict(config.collision_cache)
        self._runtime_limit_defaults: dict[str, Any] | None = None
        self._fixed_limit_defaults: dict[str, Any] | None = None
        self._fixed_limit_names: tuple[str, ...] = ()
        self._fixed_effective_bounds: dict[str, tuple[float, float]] | None = None
        self._motion_robot: dict[str, Any] | None = None
        self._motion_model_key: str | None = None
        self.robot_config = load_robot_config(config)
        self._solver_robot_config: object = self.robot_config
        self._model_bindings_loader = model_bindings_loader
        self._model_bindings: CuroboBindings | None = None
        self._native_robot_model: object | None = None
        self._closed = False
        self._locked_joint_update_failed = False
        self._workspace: CuroboWorkspace | None = None
        if config.publish_model_descriptor is True:
            _, native_model = self._ensure_native_model()
            model_descriptor = _native_model_descriptor(
                self.robot_config,
                native_model,
            )
            if model_descriptor is not None:
                self._arm_model_descriptor = model_descriptor
                self.__class__ = _DescribedCuroboBackend
                sphere_templates = _configured_collision_sphere_templates(self.robot_config)
                if sphere_templates:
                    self._robot_alignment_source = alignment_source_from_model_descriptor(
                        model_descriptor,
                        sphere_templates,
                        attachment_link=_configured_attachment_link(self.robot_config),
                        attachment_links=tuple(_attachment_slots(self.robot_config).values()),
                    )
                    self.__class__ = _AlignmentCuroboBackend
        self._motion_bindings_loader = motion_bindings_loader
        self._ik_bindings_loader = ik_bindings_loader
        self._legacy_ik_injected = ik_bindings_loader is not load_ik_bindings
        self._mpc_bindings_loader = mpc_bindings_loader
        self._motion_bindings: CuroboBindings | None = None
        self._ik_bindings: CuroboBindings | None = None
        self._mpc_bindings: CuroboBindings | None = None
        self._motion: Any | None = None
        self._prepare_requested = False
        self._motion_warmup_completed = False
        self._ik: Any | None = None
        self._mpc: Any | None = None
        self._motion_world_key: tuple[Any, ...] | None = None
        self._motion_collision_cache: dict[str, int] | None = None
        self._motion_native_mesh_signatures: dict[str, str] | None = None
        self._motion_native_mesh_scene_sha256: str | None = None
        self._motion_attachment_key: tuple[object, ...] | None = None
        self._attached_sphere_fit: _AttachedSphereFit | None = None
        self._payload_fits: dict[str, _AttachedSphereFit | _CompoundSphereFit] = {}
        self._payload_fit_cache: dict[str, _AttachedSphereFit] = {}
        self._payload_sync_keys: dict[str, tuple[object, ...]] = {}
        self._payload_attestations: tuple[AttachedCollisionSphereAttestation, ...] = ()
        self._attachment_fit_cache: _AttachedSphereFit | None = None
        self._attached_sphere_attestation: AttachedCollisionSphereAttestation | None = None
        self._ik_world_key: tuple[Any, ...] | None = None
        self._mpc_world_key: tuple[Any, ...] | None = None
        self._source_world: CollisionWorld | None = None
        self._robot_root: RobotRootState | None = None
        self._arm_planning_context: ArmPlanningContext | None = None
        self._active_mpc_session: Any | None = None
        self._materialization_cache: tuple[
            tuple[Any, ...], CuroboBindings, bool, CuroboWorldMaterialization,
        ] | None = None
        self._world_materializer: tuple[CuroboBindings, CuroboWorldMaterializer] | None = None
        self._motion_pose_materialization: tuple[int, CuroboWorldMaterialization] | None = None
        self._loaded_surface_cache = _OrientedSurfaceCache()
        self._readback_cache = CuroboReadbackCache()
        self._loaded_mesh_validation_cache = _LoadedMeshValidationCache()
        self._lock = RLock()

    @classmethod
    def from_model(cls, config: CuroboConfig, **kwargs: Any) -> CuroboBackend:
        """Allocate from one complete robot model; profiles do not define topology."""
        backend = cls(config, **kwargs)
        model = backend.robot_config["robot_cfg"]["kinematics"]
        backend._fixed_model = True
        backend._profiles = (config,)
        backend._profile_joint_names = tuple(model["cspace"]["joint_names"])
        backend._profile_locked_joints = dict(model.get("lock_joints", {}))
        backend._profile_locks_ready = not backend._profile_locked_joints
        tools = backend.tool_frames
        backend._profile_ee = tools[0] if len(tools) == 1 else None
        backend.descriptor = replace(backend.descriptor, capabilities=(
            backend.descriptor.capabilities - {Capability.ARM_REALTIME_MPC}
        ) | {Capability.ARM_MULTI_EE_IK, Capability.ARM_MULTI_EE_MOTION_PLANNING,
             Capability.MOTION_CONFIGURATION})
        return backend

    @property
    def tool_frames(self) -> tuple[str, ...]:
        model = self.robot_config["robot_cfg"]["kinematics"]
        return tuple(frame for frame in (model.get("tool_frames") or (model["ee_link"],))
                     if frame not in _attachment_slots(self.robot_config))

    def configure_motion(self, motion: MotionConfiguration) -> None:
        """Replace numeric constraints while preserving the complete public model."""
        with self._lock:
            self._assert_open()
            if not self._fixed_model or self._active_mpc_session is not None:
                raise RuntimeError("motion configuration requires an idle fixed cuRobo model")
            motion.validate_joints(self.joint_names)
            self.prepare()
            if self._fixed_limit_defaults is None and self._runtime_limit_defaults is not None:
                if self._motion is None:
                    raise ConfigurationError("fixed model limits have no native coordinate layout")
                self._remember_fixed_limits(tuple(self._motion.joint_names), self._runtime_limit_defaults)
            defaults = self._fixed_limit_defaults
            if defaults is None or (self._motion is None and not self.config.warmup_on_first_capture):
                raise ConfigurationError("fixed model limits were not initialized")
            names = self._fixed_limit_names
            effective_bounds = motion.intersect_position_bounds({
                name: (float(defaults["position"][0, i]), float(defaults["position"][1, i]))
                for i, name in enumerate(names)
            })
            rounded_positions = defaults["position"].clone()
            _set_inward_position_bounds(rounded_positions, names, effective_bounds)
            for quantity in ("velocity", "acceleration", "jerk"):
                supplied = getattr(motion, f"{quantity}_limits")
                for name, value in supplied.items():
                    index = names.index(name)
                    converted = _float32_value(value)
                    if (converted > float(defaults[quantity][1, index])
                            or -converted < float(defaults[quantity][0, index])):
                        raise ValueError(f"{quantity} limit exceeds construction limits: {name}")
            for name, value in motion.held_positions.items():
                index = names.index(name)
                lower, upper = (float(v) for v in rounded_positions[:, index])
                tolerance = (0.0 if name in motion.position_bounds
                             else motion.held_position_tolerances.get(name, 0.0))
                if max(lower - _float32_value(value), _float32_value(value) - upper, 0.0) > tolerance:
                    raise ValueError(f"held position exceeds representable position bounds: {name}")
            static = self.robot_config["robot_cfg"]["kinematics"].get("lock_joints", {})
            for name, value in static.items():
                if (name in effective_bounds
                        and not effective_bounds[name][0] <= value <= effective_bounds[name][1]):
                    raise ValueError(f"static lock exceeds effective position bounds: {name}")
                if name in effective_bounds:
                    index = names.index(name)
                    lower, upper = (float(v) for v in rounded_positions[:, index])
                    if not lower <= _float32_value(value) <= upper:
                        raise ValueError(f"static lock exceeds representable position bounds: {name}")
            captured = {**static, **motion.held_positions}
            candidate = copy.deepcopy(self.robot_config)
            candidate["robot_cfg"]["kinematics"]["lock_joints"] = captured
            active = tuple(name for name in names if name not in captured)
            if not active:
                # Preserve the existing stationary-query path when every coordinate is held.
                candidate = copy.deepcopy(self.robot_config)
            model_key = self._motion_robot_key(candidate, captured)
            if model_key != self._motion_model_key:
                self._retire_motion_model()
            self._profile_locked_joints = captured
            self._motion_configuration = motion
            self._fixed_effective_bounds = effective_bounds
            self._motion_robot = candidate
            self._apply_runtime_limits()
            self._refresh_profile_descriptor()
            self._arm_planning_context = None

    @classmethod
    def from_profiles(cls, configs: tuple[CuroboConfig, ...], **kwargs: Any) -> CuroboBackend:
        from .profiles import resident_config

        common = resident_config(configs)
        backend = cls(common, **kwargs)
        backend._profiles = configs
        backend.descriptor = replace(backend.descriptor, capabilities=(
            backend.descriptor.capabilities - {Capability.ARM_REALTIME_MPC}
        ))
        try:
            backend.activate_profile(configs[0])
        except BaseException:
            backend.close()
            raise
        return backend

    def activate_profile(self, config: object) -> None:
        """Select an admitted layout without constructing another native planner."""
        with self._lock:
            self._assert_open()
            if self._fixed_model:
                raise RuntimeError("a fixed model selects motion constraints, not structural profiles")
            if not isinstance(config, CuroboConfig):
                raise TypeError("cuRobo profiles require CuroboConfig")
            if not self._profiles:
                if config != self.config:
                    raise ValueError("cuRobo profile was not admitted at construction")
                return
            if config not in self._profiles:
                raise ValueError("cuRobo profile was not admitted at construction")
            if self._active_mpc_session is not None:
                raise RuntimeError("cannot switch cuRobo profiles during MPC")
            selected = load_robot_config(config)["robot_cfg"]["kinematics"]
            native = self.robot_config["robot_cfg"]["kinematics"]
            names = tuple(selected["cspace"]["joint_names"])
            defaults = dict(zip(native["cspace"]["joint_names"], native["cspace"].get(
                "retract_config", native["cspace"].get("default_joint_position")), strict=True))
            self._profile_joint_names = names
            self._profile_ee = selected.get("ee_link") or selected["tool_frames"][0]
            self._profile_locked_joints = {
                **native.get("lock_joints", {}),
                **{name: value for name, value in defaults.items() if name not in names},
            }
            self.config = config
            self._physical_hold_positions = dict(config.physical_hold_positions)
            self._profile_locks_ready = not self._profile_locked_joints
            self._arm_planning_context = None
            self._materialization_cache = None
            self._motion_world_key = None
            self._refresh_profile_descriptor()
            self._apply_runtime_limits()

    def _refresh_profile_descriptor(self) -> None:
        if not self.config.publish_model_descriptor:
            return
        logical = copy.deepcopy(self.robot_config)
        logical["robot_cfg"]["kinematics"]["lock_joints"] = self.locked_joints
        descriptor = _native_model_descriptor(logical, self._native_robot_model)
        if descriptor is None:
            raise ConfigurationError("runtime profile cannot publish its model descriptor")
        self._arm_model_descriptor = replace(descriptor, joint_names=self._profile_joint_names)
        templates = _configured_collision_sphere_templates(self.robot_config)
        if templates:
            self._robot_alignment_source = alignment_source_from_model_descriptor(
                self._arm_model_descriptor, templates, attachment_link=_configured_attachment_link(self.robot_config),
                attachment_links=tuple(_attachment_slots(self.robot_config).values()),
            )

    def _apply_runtime_limits(self) -> None:
        if not self._profiles or self._motion is None:
            return
        solver = self._motion
        update = getattr(solver, "update_joint_limits", None)
        if not callable(update):
            raise ConfigurationError("runtime profiles require cuRobo MotionPlanner.update_joint_limits")
        limits = solver.kinematics.get_joint_limits()
        if self._runtime_limit_defaults is None:
            self._runtime_limit_defaults = {
                name: getattr(limits, name).clone() for name in ("position", "velocity", "acceleration", "jerk")
            }
        values = {name: value.clone() for name, value in self._runtime_limit_defaults.items()}
        names = tuple(solver.joint_names)
        if self._motion_configuration is not None:
            if self._fixed_model:
                if self._fixed_effective_bounds is None:
                    raise ConfigurationError("complete model bounds were not validated")
                bounds = {name: self._fixed_effective_bounds[name] for name in names}
            else:
                bounds = self._motion_configuration.intersect_position_bounds({
                    name: (float(values["position"][0, i]), float(values["position"][1, i]))
                    for i, name in enumerate(names)
                })
            _set_inward_position_bounds(values["position"], names, bounds)
        acceleration, jerk = {}, {}
        if not self._fixed_model:
            selected = load_robot_config(self.config)["robot_cfg"]["kinematics"]["cspace"]
            acceleration = dict(zip(selected["joint_names"], selected["max_acceleration"], strict=True))
            jerk = dict(zip(selected["joint_names"], selected["max_jerk"], strict=True))
        for index, name in enumerate(names):
            if name in self._profile_locked_joints:
                values["position"][:, index] = self._profile_locked_joints[name]
            else:
                for quantity, mapping in (("velocity", self.config.joint_velocity_limits),
                                          ("acceleration", acceleration), ("jerk", jerk)):
                    if self._motion_configuration is not None:
                        mapping = getattr(self._motion_configuration, f"{quantity}_limits")
                    if name in mapping:
                        values[quantity][0, index] = -mapping[name]
                        values[quantity][1, index] = mapping[name]
        from curobo.types import ToolPoseCriteria

        try:
            update(**values)
            solver.update_tool_pose_criteria({
                name: ToolPoseCriteria() if name == self._profile_ee else ToolPoseCriteria.disabled()
                for name in solver.tool_frames
            })
        except BaseException:
            self._resident_failed = True
            raise

    def _apply_profile_locked_positions(self, positions: tuple[tuple[str, float], ...]) -> bool:
        values = dict(positions)
        if len(values) != len(positions) or set(values) != set(self._profile_locked_joints):
            raise ValueError("captured locks must exactly cover the selected profile's locked joints")
        if any(not math.isfinite(value) for value in values.values()):
            raise ValueError("captured locks must be finite")
        if self._active_mpc_session is not None:
            raise RuntimeError("locked joints cannot change during MPC")
        changed = values != self._profile_locked_joints
        native_locks = self.robot_config["robot_cfg"]["kinematics"].get("lock_joints", {})
        fixed = tuple(sorted((name, values[name]) for name in native_locks))
        if dict(fixed) != native_locks:
            candidate = robot_config_with_locked_joint_positions(self.robot_config, fixed)
            bindings, model = self._ensure_native_model()
            config, _ = _load_native_robot_model(candidate, bindings, _native_device_name(self.config.device),
                                                 self._resident_velocity_limits)
            model_update = getattr(model, "update_kinematics_config", None)
            kinematics_config = getattr(config, "kinematics_config", None)
            if kinematics_config is None or not callable(model_update):
                raise ConfigurationError("native kinematics parameter update is unavailable")
            self._update_motion_locked_joints(candidate)
            model_update(kinematics_config)
            self.robot_config = candidate
            self._motion_attachment_key = None
            self._payload_sync_keys.clear()
            self._payload_attestations = ()
            self._attached_sphere_fit = None
            self._attached_sphere_attestation = None
        self._profile_locked_joints = values
        self._apply_runtime_limits()
        self._refresh_profile_descriptor()
        self._profile_locks_ready = True
        if changed:
            self._arm_planning_context = None
        return changed

    @property
    def joint_names(self) -> tuple[str, ...]:
        self._assert_valid_model()
        if self._profiles:
            return self._profile_joint_names
        descriptor = getattr(self, "_arm_model_descriptor", None)
        if descriptor is not None:
            return tuple(descriptor.joint_names)
        try:
            names = self.robot_config["robot_cfg"]["kinematics"]["cspace"]["joint_names"]
        except (KeyError, TypeError) as exc:
            raise ConfigurationError("robot config requires robot_cfg.kinematics.cspace.joint_names") from exc
        return tuple(str(name) for name in names)

    @property
    def locked_joints(self) -> dict[str, float]:
        self._assert_valid_model()
        if self._profiles:
            return dict(self._profile_locked_joints)
        values = self.robot_config["robot_cfg"]["kinematics"].get("lock_joints", {})
        return {str(name): float(value) for name, value in values.items()}

    @property
    def locked_joint_positions(self) -> tuple[tuple[str, float], ...]:
        """Return the currently loaded fixed-joint state in canonical order."""

        return tuple(sorted({**self._physical_hold_positions, **self.locked_joints}.items()))

    @property
    def joint_hold_layout(self) -> JointHoldLayout:
        """Keep physical capture coverage separate from reduced model locks."""
        modeled = self.locked_joints
        return JointHoldLayout(
            tuple(name for name in self.joint_names if name not in modeled),
            tuple(name for name, _ in self.locked_joint_positions),
            tuple(sorted(modeled)),
        )

    def apply_locked_joint_positions(
        self,
        positions: tuple[tuple[str, float], ...],
    ) -> bool:
        """Update the cuRobo model with captured values for declared locks.

        The configured lock name set defines which joints are not optimization
        variables.  Values are a separate runtime state layer because cuRobo
        bakes them into fixed transforms when it loads a robot model.
        """

        with self._lock:
            self._assert_open()
            layout = self.joint_hold_layout
            if {name for name, _ in positions} != set(layout.held_joint_names):
                raise ConfigurationError("runtime held joints must preserve the configured name set")
            modeled = layout.project(positions)
            physical_changed = positions != self.locked_joint_positions
            if physical_changed and self._active_mpc_session is not None:
                raise RuntimeError("locked-joint state cannot change while an MPC session is active")
            changed = self._apply_modeled_locked_joint_positions(modeled)
            self._physical_hold_positions = {
                name: value for name, value in positions if name in self.config.physical_hold_positions
            }
            if physical_changed:
                self._arm_planning_context = None
            return changed or physical_changed

    def _apply_modeled_locked_joint_positions(self, positions: tuple[tuple[str, float], ...]) -> bool:
        with self._lock:
            self._assert_open()
            if self._profiles:
                return self._apply_profile_locked_positions(positions)
            candidate_robot_config = robot_config_with_locked_joint_positions(
                self.robot_config,
                positions,
            )
            if positions == tuple(sorted(self.locked_joints.items())):
                return False
            if self._active_mpc_session is not None:
                raise RuntimeError("locked-joint state cannot change while an MPC session is active")

            bindings = self._model_bindings
            if bindings is None:
                bindings = self._model_bindings_loader()
            candidate_native_config, candidate_native_model = _load_native_robot_model(
                candidate_robot_config,
                bindings,
                _native_device_name(self.config.device),
                self._resident_velocity_limits,
            )
            if candidate_native_config is None or candidate_native_model is None:
                raise ConfigurationError("cuRobo model bindings do not expose the v2 Kinematics API")

            current_descriptor = getattr(self, "_arm_model_descriptor", None)
            candidate_descriptor: ArmSolverModelDescriptor | None = None
            if current_descriptor is not None or self.config.publish_model_descriptor:
                candidate_descriptor = _native_model_descriptor(
                    candidate_robot_config,
                    candidate_native_model,
                )
                if candidate_descriptor is None:
                    raise ConfigurationError("runtime locked-joint model cannot publish a valid descriptor")
                if current_descriptor is not None and (
                    candidate_descriptor.root_link != current_descriptor.root_link
                    or candidate_descriptor.joint_names != current_descriptor.joint_names
                    or tuple(item.link_id for item in candidate_descriptor.reference_links)
                    != tuple(item.link_id for item in current_descriptor.reference_links)
                    or candidate_descriptor.multi_robot_isolation != current_descriptor.multi_robot_isolation
                ):
                    raise ConfigurationError("runtime locked-joint state changed the solver model layout")

            current_alignment_source = getattr(self, "_robot_alignment_source", None)
            candidate_alignment_source: RobotAlignmentSource | None = None
            if current_alignment_source is not None:
                if candidate_descriptor is None:
                    raise ConfigurationError("runtime locked-joint model lost its descriptor")
                sphere_templates = _configured_collision_sphere_templates(candidate_robot_config)
                if not sphere_templates:
                    raise ConfigurationError("runtime locked-joint model lost authored collision spheres")
                candidate_alignment_source = alignment_source_from_model_descriptor(
                    candidate_descriptor,
                    sphere_templates,
                    attachment_link=_configured_attachment_link(candidate_robot_config),
                    attachment_links=tuple(_attachment_slots(candidate_robot_config).values()),
                )
                if (
                    candidate_alignment_source.root_link != current_alignment_source.root_link
                    or candidate_alignment_source.joint_ids != current_alignment_source.joint_ids
                    or candidate_alignment_source.joint_layout_sha256
                    != current_alignment_source.joint_layout_sha256
                    or tuple(item.sphere_id for item in candidate_alignment_source.sphere_templates)
                    != tuple(item.sphere_id for item in current_alignment_source.sphere_templates)
                ):
                    raise ConfigurationError("runtime locked-joint state changed the alignment layout")

            retained_motion = self._update_motion_locked_joints(candidate_robot_config)
            stale_solvers = (self._mpc, None if retained_motion else self._motion, self._ik)
            self._mpc = self._ik = None
            if not retained_motion:
                self._motion = None
                self._readback_cache.clear()
                self._loaded_mesh_validation_cache.clear()
                self._motion_world_key = None
                self._motion_collision_cache = None
                self._motion_native_mesh_signatures = None
                self._motion_native_mesh_scene_sha256 = None
            self._motion_attachment_key = None
            self._payload_sync_keys.clear()
            self._payload_attestations = ()
            # Native attachment state was reset. The independent CPU fit cache
            # is still keyed by geometry, anchor and capacity, not joint values.
            self._attached_sphere_fit = None
            self._attached_sphere_attestation = None
            self._ik_world_key = None
            self._mpc_world_key = None
            self._arm_planning_context = None
            release_error: BaseException | None = None
            for solver in stale_solvers:
                try:
                    _release_solver(solver)
                except BaseException as error:
                    if release_error is None:
                        release_error = error
                    else:
                        release_error.add_note(
                            f"additional cuRobo solver cleanup failure: {type(error).__name__}: {error}"
                        )
            if release_error is not None:
                self._invalidate_locked_joint_update(release_error)
                raise release_error

            self.robot_config = candidate_robot_config
            self._solver_robot_config = candidate_native_config
            self._model_bindings = bindings
            self._native_robot_model = candidate_native_model
            if candidate_descriptor is not None:
                self._arm_model_descriptor = candidate_descriptor
            if candidate_alignment_source is not None:
                self._robot_alignment_source = candidate_alignment_source
            return True

    def _update_motion_locked_joints(self, robot_config: Mapping[str, Any]) -> bool:
        """Keep v2 planner allocations when only fixed joint values change.

        The descriptor model includes all links; the planner can expose fewer
        tool frames. Build parameters for the planner's own layout, then use
        cuRobo's public in-place update. Attachments are reinstalled by the next
        captured context because this update restores authored sphere values.
        """
        solver = self._motion
        bindings = self._motion_bindings
        if solver is None or bindings is None or bindings.motion_planner_cls is None:
            return False
        kinematics = solver.kinematics
        config_cls = bindings.kinematics_config_cls
        if config_cls is None or bindings.device_config_cls is None:
            raise ConfigurationError("cuRobo v2 locked-joint updates require KinematicsCfg")
        config = config_cls.from_robot_yaml_file(
            _v2_robot_config(robot_config),
            tool_frames=list(kinematics.tool_frames),
            device_cfg=bindings.device_config_cls(device=_native_device_name(self.config.device)),
        )
        if self._resident_velocity_limits:
            _set_native_velocity_limits(config, self._resident_velocity_limits, bindings)
        current = kinematics.config.kinematics_config
        candidate = config.kinematics_config
        if (
            current.joint_names != candidate.joint_names
            or current.tool_frames != candidate.tool_frames
            or current.total_spheres != candidate.total_spheres
            or current.fixed_transforms.shape != candidate.fixed_transforms.shape
        ):
            raise ConfigurationError("runtime locked-joint state changed the native planner layout")
        try:
            kinematics.update_kinematics_config(candidate)
            # The graph search buffer depends on robot geometry even when the
            # obstacle world itself did not change.
            solver.reset_seed()
        except BaseException as failure:
            self._invalidate_locked_joint_update(failure)
            raise
        return True

    def _invalidate_locked_joint_update(self, failure: BaseException) -> None:
        """Retire a model whose native update or subsequent cleanup did not complete."""
        self._locked_joint_update_failed = True
        try:
            self.close()
        except BaseException as cleanup_error:
            failure.add_note(f"cuRobo solver cleanup also failed: {type(cleanup_error).__name__}: {cleanup_error}")

    @property
    def plannable_joint_names(self) -> tuple[str, ...]:
        locked = self.locked_joints
        return tuple(name for name in self.joint_names if name not in locked)

    def _remember_fixed_limits(self, native_names: tuple[str, ...], defaults: Mapping[str, Any]) -> None:
        static = self.robot_config["robot_cfg"]["kinematics"].get("lock_joints", {})
        limit_names = tuple(name for name in self.joint_names if name not in static)
        if len(native_names) != len(set(native_names)) or set(native_names) != set(limit_names):
            raise ConfigurationError(
                "fixed model limit coordinates differ from the public model: "
                f"expected={limit_names!r}; actual={native_names!r}"
            )
        self._fixed_limit_names = limit_names
        indices = [native_names.index(name) for name in limit_names]
        self._fixed_limit_defaults = {name: values[:, indices].clone() for name, values in defaults.items()}

    def supports(self, capability: Capability) -> bool:
        return Capability(capability) in self.descriptor.capabilities

    def prepare(self) -> None:
        """Create and warm the motion planner before admitting runtime requests.

        Preparation uses an empty world with the configured collision capacity.
        Every selected profile stays resident and warms once. The first captured
        context loads and attests actual obstacles before any trajectory is used.
        A prepared v2 planner rejects capacity overflow without rebuilding.
        """
        with self._lock:
            self._assert_open()
            if self._prepare_requested and self._motion is not None:
                return
            self._prepare_requested = True
            if self.config.warmup_on_first_capture:
                if not self._fixed_model:
                    raise ConfigurationError("captured warmup requires fixed-model motion configuration")
                if self._fixed_limit_defaults is None:
                    _, native_model = self._ensure_native_model()
                    model = cast("Any", native_model)
                    limits = model.get_joint_limits()
                    self._remember_fixed_limits(tuple(model.joint_names), {
                        name: getattr(limits, name) for name in ("position", "velocity", "acceleration", "jerk")
                    })
                # Synthetic motion warmup follows the first captured numerical
                # layout. Full native FK bounds remain authoritative before it.
                return
            if self._motion is None:
                root = RobotRootState.identity("curobo-prepare", FrameId.world())
                self._ensure_motion(None, root, CollisionPolicy())
            elif not self._motion_warmup_completed:
                try:
                    self._warmup_motion(self._motion)
                except BaseException as failure:
                    solver = self._motion
                    self._motion = None
                    self._readback_cache.clear()
                    self._loaded_mesh_validation_cache.clear()
                    _release_solver_after_failure(solver, failure)
                    raise

    def bind_workspace(self, workspace: CuroboWorkspace) -> None:
        """Bind a newly created profile before session preparation or use."""
        if self._workspace is not None or self._prepare_requested or self._motion is not None:
            raise RuntimeError("workspace binding must precede preparation")
        self._workspace = workspace
        self._lock = workspace.lock
        with self._lock:
            workspace.activate(self)

    def _suspend_native(self) -> None:
        if self._active_mpc_session is not None:
            raise RuntimeError("cannot switch cuRobo profiles while an MPC session is active")
        for solver in (self._mpc, self._motion, self._ik):
            _release_solver(solver)
        self._mpc = self._motion = self._ik = None
        self._native_robot_model = None
        self._solver_robot_config = self.robot_config
        self._motion_world_key = self._ik_world_key = self._mpc_world_key = None
        self._motion_collision_cache = None
        self._motion_native_mesh_signatures = None
        self._motion_native_mesh_scene_sha256 = None
        self._motion_attachment_key = None
        self._payload_sync_keys.clear()
        self._payload_attestations = ()
        self._attached_sphere_fit = None
        self._attached_sphere_attestation = None
        self._materialization_cache = None
        self._world_materializer = None
        self._motion_pose_materialization = None
        self._loaded_surface_cache.clear()
        self._readback_cache.clear()
        self._loaded_mesh_validation_cache.clear()

    def _warmup_motion(self, solver: Any) -> None:
        if self._motion_warmup_completed:
            return
        bindings = self._motion_bindings
        kwargs: dict[str, object] = {"enable_graph": self.config.warmup_graph}
        if bindings is not None and bindings.motion_planner_cls is None:
            kwargs["warmup_js_trajopt"] = self.config.warmup_js_trajopt
        elif bindings is not None:
            # One native pass covers the configured goalset shape; repeated passes
            # solve the same synthetic goals and reset their seeds each time.
            kwargs["num_warmup_iterations"] = 1
        if solver.warmup(**kwargs) is False:
            raise ConfigurationError("cuRobo motion planner warmup failed")
        self._motion_warmup_completed = True

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            # Detach and fence every resource before invoking fallible native cleanup.
            active_mpc = self._active_mpc_session
            solvers = (self._mpc, self._motion, self._ik)
            self._active_mpc_session = None
            self._mpc = self._motion = self._ik = None
            self._closed = True
            self._attachment_fit_cache = None
            self._loaded_surface_cache.clear()
            self._readback_cache.clear()
            self._loaded_mesh_validation_cache.clear()
            self._materialization_cache = None
            self._world_materializer = None
            self._motion_pose_materialization = None
            self._motion_warmup_completed = False
            self._motion_world_key = self._ik_world_key = self._mpc_world_key = None
            self._motion_collision_cache = None
            self._motion_native_mesh_signatures = None
            self._motion_native_mesh_scene_sha256 = None
            self._motion_attachment_key = None
            self._payload_sync_keys.clear()
            self._payload_attestations = ()
            self._attached_sphere_fit = None
            self._attached_sphere_attestation = None
            self._arm_planning_context = None
            self._native_robot_model = None
            self._solver_robot_config = self.robot_config
            if self._workspace is not None and self._workspace.owner is self:
                self._workspace.owner = None
            cleanup_failure: BaseException | None = None
            if active_mpc is not None:
                try:
                    active_mpc.close()
                except BaseException as error:
                    cleanup_failure = error
            for solver in solvers:
                try:
                    _release_solver(solver)
                except BaseException as error:
                    if cleanup_failure is None:
                        cleanup_failure = error
                    else:
                        cleanup_failure.add_note(f"additional cuRobo cleanup failure: {type(error).__name__}: {error}")
            if cleanup_failure is not None:
                raise cleanup_failure

    def __enter__(self) -> CuroboBackend:
        self._assert_open()
        return self

    def __exit__(self, *_args: object) -> None:
        self.close()

    def _assert_open(self) -> None:
        self._assert_valid_model()
        if self._closed:
            raise RuntimeError("cuRobo backend is closed")
        if self._workspace is not None:
            self._workspace.activate(self)

    def _assert_valid_model(self) -> None:
        if getattr(self, "_resident_failed", False):
            raise RuntimeError("resident cuRobo update failed; close the backend before further use")
        if self._locked_joint_update_failed:
            raise RuntimeError("cuRobo locked-joint update failed; recreate the backend before further use")

    def _reject_attachment_outside_motion_planner(self, operation: str) -> None:
        context = self._arm_planning_context
        if context is not None and context.attachments.attachments:
            raise UnsupportedCapabilityError(
                "cuRobo attached payload collision is synchronized only through "
                f"MotionPlanner; {operation} is fail-closed while an attachment is active"
            )

    def _ensure_native_model(self) -> tuple[CuroboBindings, object]:
        self._assert_open()
        if self._native_robot_model is None:
            bindings = self._model_bindings_loader()
            native_config, native_model = _load_native_robot_model(
                (_active_payload_capacities(self.robot_config, ())
                 if self.config.attached_object_active_capacity_only else self.robot_config),
                bindings,
                _native_device_name(self.config.device),
                self._resident_velocity_limits,
            )
            if native_config is None or native_model is None:
                raise ConfigurationError("cuRobo model bindings do not expose the v2 Kinematics API")
            self._model_bindings = bindings
            self._solver_robot_config = native_config
            self._native_robot_model = native_model
        cached_bindings = self._model_bindings
        if cached_bindings is None:
            raise ConfigurationError("cuRobo model bindings were lost")
        return cached_bindings, self._native_robot_model

    @property
    def collision_world(self) -> CollisionWorld | None:
        """The complete source world most recently accepted explicitly."""

        return self._source_world

    @property
    def robot_root_state(self) -> RobotRootState | None:
        return self._robot_root

    @property
    def arm_planning_context(self) -> ArmPlanningContext | None:
        return self._arm_planning_context

    def apply_arm_planning_context(
        self,
        context: ArmPlanningContext,
    ) -> Result[None, ArmContextError]:
        """Atomically install a complete Task-pushed planning context."""

        if not isinstance(context, ArmPlanningContext):
            return Err(
                ArmContextError(
                    ArmContextErrorCode.INVALID_CONTEXT,
                    "context must be an ArmPlanningContext",
                )
            )
        with self._lock:
            self._assert_open()
            current_context = self._arm_planning_context
            if current_context is not None:
                if context.revision < current_context.revision:
                    return Err(
                        ArmContextError(
                            ArmContextErrorCode.STALE_REVISION,
                            "arm planning context revision regressed from "
                            f"{current_context.revision} to {context.revision}",
                        )
                    )
                if context.revision == current_context.revision:
                    if context == current_context:
                        return Ok(None)
                    return Err(
                        ArmContextError(
                            ArmContextErrorCode.REVISION_CONFLICT,
                            f"arm planning context revision {context.revision} has conflicting contents",
                        )
                    )
            attachments = context.attachments.attachments
            geometry_digests: dict[str, str] = {}
            used_slots: set[str] = set()
            for attachment in attachments:
                config_error = _attachment_config_error(
                    self.robot_config,
                    attachment,
                )
                if config_error is not None:
                    return Err(config_error)
                slot = _attachment_slot(self.robot_config, attachment)
                if slot in used_slots and not self.config.compound_payloads:
                    return Err(ArmContextError(ArmContextErrorCode.UNSUPPORTED_ATTACHMENTS,
                                               "independent payloads require distinct robot collision slots"))
                used_slots.add(slot)
                payload = next(
                    (item for item in context.collision_world.objects if item.object_id == attachment.object_id),
                    None,
                )
                if payload is None or not any(link.collisions for link in payload.links):
                    return Err(
                        ArmContextError(
                            ArmContextErrorCode.ATTACHMENT_GEOMETRY_INVALID,
                            "attached payload must retain its complete Mission collision geometry",
                        )
                    )
                try:
                    attached_geometry_sha256 = attached_object_geometry_sha256(
                        payload,
                        attachment,
                    )
                except (
                    TypeError,
                    ValueError,
                    UnsupportedCapabilityError,
                ) as geometry_error:
                    return Err(
                        ArmContextError(
                            ArmContextErrorCode.ATTACHMENT_GEOMETRY_INVALID,
                            f"attached payload collision geometry is invalid: {geometry_error}",
                        )
                    )
                geometry_digests[attachment.object_id] = attached_geometry_sha256
            world_result = replace_collision_world(
                self._source_world,
                context.collision_world,
            )
            match world_result:
                case Err(world_error):
                    return Err(_arm_context_world_error(world_error))
                case Ok(world):
                    candidate_world = world
            root_error = _arm_context_root_error(
                self._robot_root,
                context.robot_root,
            )
            if root_error is not None:
                return Err(root_error)
            retain_attachment = (
                current_context is not None
                and current_context.attachments.attachments == attachments
                and {
                    member.object_id: member.geometry_sha256
                    for fit in self._payload_fits.values()
                    for member in (fit.members if isinstance(fit, _CompoundSphereFit) else (fit,))
                } == geometry_digests
            )
            if self._motion_attachment_state_may_be_active():
                if self._motion is None:
                    return Err(
                        ArmContextError(
                            ArmContextErrorCode.ATTACHMENT_GEOMETRY_INVALID,
                            "cuRobo attachment state exists without a live motion solver",
                        )
                    )
                if not retain_attachment:
                    try:
                        self._detach_motion_attachment(self._motion)
                    except Exception as error:
                        return Err(
                            ArmContextError(
                                ArmContextErrorCode.ATTACHMENT_GEOMETRY_INVALID,
                                f"cuRobo attached_object detach/readback failed: {type(error).__name__}: {error}",
                            )
                        )
            self._source_world = candidate_world
            self._robot_root = context.robot_root
            self._arm_planning_context = context
            if not retain_attachment:
                self._clear_motion_attachment_state()
            # Native environment identity depends on content, not capture clocks.
            # Keep loaded keys: changed poses/shapes/filters still miss _world_key.
            return Ok(None)

    def update_collision_world(
        self,
        world: CollisionWorld,
    ) -> Result[None, WorldUpdateError]:
        with self._lock:
            if self._robot_root is not None and world.frame_id != self._robot_root.frame_id:
                return Err(
                    WorldUpdateError(
                        WorldUpdateErrorCode.FRAME_MISMATCH,
                        "collision world and robot root must use the same frame",
                    )
                )
            result = replace_collision_world(self._source_world, world)
            match result:
                case Ok(value):
                    self._invalidate_attachment_context_for_direct_mutation()
                    self._source_world = value
                    self._invalidate_world_keys()
                    return Ok(None)
                case Err(error):
                    return Err(error)

    def upsert_collision_objects(
        self,
        objects: tuple[CollisionObject, ...],
        *,
        world_revision: int,
    ) -> Result[None, WorldUpdateError]:
        with self._lock:
            if self._source_world is None:
                return Err(_missing_world_error())
            result = apply_object_upserts(
                self._source_world,
                objects,
                world_revision=world_revision,
            )
            return self._accept_world_mutation(result)

    def update_object_poses(
        self,
        updates: tuple[ObjectPoseUpdate, ...],
        *,
        world_revision: int,
    ) -> Result[None, WorldUpdateError]:
        with self._lock:
            if self._source_world is None:
                return Err(_missing_world_error())
            result = apply_object_pose_updates(
                self._source_world,
                updates,
                world_revision=world_revision,
            )
            return self._accept_world_mutation(result)

    def update_link_poses(
        self,
        updates: tuple[LinkPoseUpdate, ...],
        *,
        world_revision: int,
    ) -> Result[None, WorldUpdateError]:
        with self._lock:
            if self._source_world is None:
                return Err(_missing_world_error())
            result = apply_link_pose_updates(
                self._source_world,
                updates,
                world_revision=world_revision,
            )
            return self._accept_world_mutation(result)

    def remove_collision_objects(
        self,
        object_ids: tuple[str, ...],
        *,
        world_revision: int,
    ) -> Result[None, WorldUpdateError]:
        with self._lock:
            if self._source_world is None:
                return Err(_missing_world_error())
            result = remove_world_objects(
                self._source_world,
                object_ids,
                world_revision=world_revision,
            )
            return self._accept_world_mutation(result)

    def update_robot_root(
        self,
        state: RobotRootState,
    ) -> Result[None, RobotStateUpdateError]:
        with self._lock:
            current = self._robot_root
            if current is not None:
                if state.robot_id != current.robot_id or state.frame_id != current.frame_id:
                    return Err(
                        RobotStateUpdateError(
                            RobotStateUpdateErrorCode.ROBOT_MISMATCH
                            if state.robot_id != current.robot_id
                            else RobotStateUpdateErrorCode.FRAME_MISMATCH,
                            "robot root identity or frame changed",
                        )
                    )
                if state.revision < current.revision:
                    return Err(
                        RobotStateUpdateError(
                            RobotStateUpdateErrorCode.STALE_REVISION,
                            f"robot root revision regressed from {current.revision} to {state.revision}",
                        )
                    )
                if state.revision == current.revision and state != current:
                    return Err(
                        RobotStateUpdateError(
                            RobotStateUpdateErrorCode.REVISION_CONFLICT,
                            f"robot root revision {state.revision} has conflicting contents",
                        )
                    )
            if self._source_world is not None and state.frame_id != self._source_world.frame_id:
                return Err(
                    RobotStateUpdateError(
                        RobotStateUpdateErrorCode.FRAME_MISMATCH,
                        "robot root and collision world must use the same frame",
                    )
                )
            self._invalidate_attachment_context_for_direct_mutation()
            self._robot_root = state
            self._invalidate_world_keys()
            return Ok(None)

    def _accept_world_mutation(
        self,
        result: Result[CollisionWorld, WorldUpdateError],
    ) -> Result[None, WorldUpdateError]:
        match result:
            case Ok(value):
                self._invalidate_attachment_context_for_direct_mutation()
                self._source_world = value
                self._invalidate_world_keys()
                return Ok(None)
            case Err(error):
                return Err(error)

    def _invalidate_world_keys(self) -> None:
        # Motion's content key describes the loaded state, not the incoming
        # source. Retain it so explicit mutations can use native local updates.
        self._ik_world_key = None
        self._mpc_world_key = None

    def _invalidate_attachment_context_for_direct_mutation(self) -> None:
        if self._motion_attachment_state_may_be_active():
            if self._motion is None:
                raise ConfigurationError("cuRobo attachment state was attested without a live motion solver")
            self._detach_motion_attachment(self._motion)
        self._arm_planning_context = None
        self._attached_sphere_fit = None
        self._attached_sphere_attestation = None
        self._motion_attachment_key = None
        self._payload_sync_keys.clear()
        self._payload_attestations = ()

    def _world_key(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy,
        *,
        radius_filter_root: RobotRootState | None = None,
    ) -> tuple[Any, ...]:
        floor_filter_root = self._floor_filter_root(world, robot_root)
        if radius_filter_root is None:
            radius_filter_root = robot_root
        moving = self._moving_object_ids(world, robot_root)
        objects = () if world is None else tuple(item for item in world.objects if item.object_id not in moving)
        content = tuple(
            (item.object_id, item.pose, tuple(
                (link.link_id, link.object_from_link, link.collisions) for link in item.links
            ))
            for item in objects
        )
        mesh_paths = {
            collision.geometry.file_path
            for item in objects for link in item.links for collision in link.collisions
            if isinstance(collision.geometry, TriangleMesh)
        }
        return (
            None if world is None else world.frame_id,
            content,
            tuple((path, _mesh_file_identity(path)) for path in sorted(mesh_paths)),
            robot_root.robot_id,
            robot_root.frame_id.value,
            robot_root.pose.position,
            robot_root.pose.quaternion,
            radius_filter_root.robot_id,
            radius_filter_root.frame_id.value,
            radius_filter_root.pose.position,
            radius_filter_root.pose.quaternion,
            floor_filter_root.robot_id,
            floor_filter_root.frame_id.value,
            floor_filter_root.pose.position,
            floor_filter_root.pose.quaternion,
            tuple(sorted(policy.disabled_collision_ids)),
            tuple(sorted(moving)),
        )

    def _floor_filter_root(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
    ) -> RobotRootState:
        context = self._arm_planning_context
        if (
            context is not None
            and context.native_filter_root is not None
            and world == context.collision_world
            and context.robot_root == robot_root
        ):
            return context.native_filter_root
        return robot_root

    def _moving_object_ids(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
    ) -> frozenset[str]:
        moving = {robot_root.robot_id}
        context = self._arm_planning_context
        if (
            context is not None
            and world == context.collision_world
            and context.robot_id == robot_root.robot_id
            and context.frame_id == robot_root.frame_id
        ):
            moving.update(item.object_id for item in context.attachments.attachments)
        return frozenset(moving)

    def _materialized_world(
        self,
        bindings: CuroboBindings,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy,
        *,
        radius_filter_root: RobotRootState | None = None,
        include_geometry_facts: bool = False,
    ) -> CuroboWorldMaterialization:
        key = self._world_key(world, robot_root, policy, radius_filter_root=radius_filter_root)
        cached = self._materialization_cache
        if cached is not None and cached[0] == key and cached[1] is bindings and (
            cached[2] or not include_geometry_facts
        ):
            return cached[3]
        world_config_factory = bindings.world_config_cls
        if bindings.scene_cls is not None:
            world_config_factory = _SceneConfigFactory(bindings.scene_cls)
        if world_config_factory is None:
            raise ConfigurationError("cuRobo bindings do not expose a scene API")
        current_materializer = self._world_materializer
        if current_materializer is None or current_materializer[0] is not bindings:
            current_materializer = (bindings, CuroboWorldMaterializer(world_config_factory))
            self._world_materializer = current_materializer
        materializer = current_materializer[1]
        materialize = (
            materializer.materialize_with_facts if include_geometry_facts else materializer.materialize_snapshot
        )
        result = materialize(
            world,
            robot_root,
            policy,
            floor_filter_root=self._floor_filter_root(world, robot_root),
            radius_filter_root=radius_filter_root,
            filter_radius=self.config.world_filter_radius,
            moving_object_ids=self._moving_object_ids(world, robot_root),
        )
        # One bounded detailed input context, never loaded-checker readback or FK evidence.
        retained_size = 2048 * len(result.geometries) + 512 * sum(
            len(item.vertices_geometry_m) + len(item.triangles) for item in result.geometries
        )
        self._materialization_cache = (
            (key, bindings, include_geometry_facts, result)
            if include_geometry_facts and retained_size <= 256 * 1024 * 1024 else None
        )
        return result

    @staticmethod
    def _trimesh_transform(
        bindings: CuroboBindings,
        transform: Transform,
    ) -> Any:
        trimesh_module = bindings.trimesh
        numpy = bindings.numpy
        if trimesh_module is None or numpy is None:
            raise ConfigurationError("cuRobo attachment fitting requires public trimesh and NumPy bindings")
        matrix = trimesh_module.transformations.quaternion_matrix(transform.quaternion)
        matrix[:3, 3] = numpy.asarray(transform.position, dtype=float)
        return matrix

    def _shape_trimesh(
        self,
        bindings: CuroboBindings,
        shape: Cuboid | Sphere | Cylinder | Capsule | TriangleMesh,
    ) -> Any:
        trimesh_module = bindings.trimesh
        numpy = bindings.numpy
        if trimesh_module is None or numpy is None:
            raise ConfigurationError("cuRobo attachment fitting requires public trimesh and NumPy bindings")
        if isinstance(shape, Cuboid):
            return trimesh_module.creation.box(extents=shape.size)
        if isinstance(shape, Sphere):
            return trimesh_module.creation.icosphere(
                subdivisions=3,
                radius=shape.radius,
            )
        if isinstance(shape, Cylinder):
            return trimesh_module.creation.cylinder(
                radius=shape.radius,
                height=shape.height,
                sections=32,
            )
        if isinstance(shape, Capsule):
            axis = numpy.asarray(shape.tip, dtype=float) - numpy.asarray(
                shape.base,
                dtype=float,
            )
            length = float(numpy.linalg.norm(axis))
            if not math.isfinite(length) or length <= 0.0:
                raise ConfigurationError("attached capsule axis is invalid")
            mesh = trimesh_module.creation.capsule(
                radius=shape.radius,
                height=length,
                count=(16, 32),
            )
            align = trimesh_module.geometry.align_vectors(
                (0.0, 0.0, 1.0),
                axis / length,
            )
            if align is None:
                raise ConfigurationError("attached capsule axis cannot be aligned")
            align[:3, 3] = (numpy.asarray(shape.base, dtype=float) + numpy.asarray(shape.tip, dtype=float)) * 0.5
            mesh.apply_transform(align)
            return mesh
        if isinstance(shape, TriangleMesh):
            source = Path(shape.file_path)
            if len(source.stem) != 64 or any(character not in "0123456789abcdef" for character in source.stem):
                raise ConfigurationError("attached TriangleMesh must use a digest-named Mission artifact")
            try:
                mesh = trimesh_module.load_mesh(
                    str(source),
                    force="mesh",
                    process=False,
                )
            except (OSError, ValueError) as error:
                raise ConfigurationError(f"attached mesh {source.name!r} cannot be loaded") from error
            if not isinstance(mesh, trimesh_module.Trimesh):
                raise ConfigurationError("attached Mission mesh did not decode as one triangle mesh")
            mesh = mesh.copy()
            mesh.apply_scale(shape.scale)
            return mesh
        raise ConfigurationError(f"attached geometry {type(shape).__name__} is unsupported")

    def _attachment_trimesh(
        self,
        bindings: CuroboBindings,
        payload: CollisionObject,
        attachment: AttachedObject,
    ) -> tuple[Any, str]:
        trimesh_module = bindings.trimesh
        if trimesh_module is None:
            raise ConfigurationError("cuRobo attachment fitting requires public trimesh bindings")
        parts: list[tuple[bytes, Any]] = []
        for link in payload.links:
            for collision in link.collisions:
                mesh = self._shape_trimesh(bindings, collision.geometry)
                link_from_geometry = link.object_from_link.compose(collision.local_pose)
                mesh.apply_transform(self._trimesh_transform(bindings, link_from_geometry))
                parts.append((self._attachment_mesh_content(mesh), mesh))
        if not parts:
            raise ConfigurationError("attached payload has no collision geometry to fit")
        # Input ordering affects seeded fitting. Logical capture IDs are not geometry.
        # Equal content retains duplicate parts without changing their internal topology.
        meshes = [mesh for _, mesh in sorted(parts, key=lambda part: part[0])]
        combined = meshes[0] if len(meshes) == 1 else trimesh_module.util.concatenate(meshes)
        digest = sha256(b"fastsim-curobo-attached-fit-mesh-v1\0")
        digest.update(self._attachment_mesh_content(combined))
        return combined, digest.hexdigest()

    @staticmethod
    def _attachment_mesh_content(mesh: Any) -> bytes:
        vertices = _tolist(getattr(mesh, "vertices", None))
        faces = _tolist(getattr(mesh, "faces", None))
        if not vertices or not faces:
            raise ConfigurationError("attached payload mesh is empty")
        content = bytearray(struct.pack(">QQ", len(vertices), len(faces)))
        try:
            for vertex in vertices:
                values = tuple(float(value) for value in vertex)
                if len(values) != 3 or any(not math.isfinite(value) for value in values):
                    raise ValueError
                content.extend(struct.pack(">3d", *values))
            for face in faces:
                indices = tuple(int(value) for value in face)
                if len(indices) != 3 or any(value < 0 for value in indices):
                    raise ValueError
                content.extend(struct.pack(">3Q", *indices))
        except (OverflowError, TypeError, ValueError) as error:
            raise ConfigurationError("attached payload mesh contains invalid vertices or faces") from error
        return bytes(content)

    def _attachment_fit_policy_key(self, object_id: str) -> tuple[Any, ...]:
        return (
            self.config.attached_object_sphere_fit_overrides.get(
                object_id, self.config.attached_object_sphere_fit_type,
            ),
            self.config.attached_object_sphere_budget_overrides.get(
                object_id, self.config.attached_object_sphere_budget,
            ),
            self.config.seed,
            self.config.attached_object_max_protrusion_overrides.get(
                object_id, self.config.attached_object_max_bottom_protrusion_m),
            self.config.attached_object_max_protrusion_overrides.get(
                object_id, self.config.attached_object_max_protrusion_m),
            self.config.attached_object_sphere_clip_planes.get(object_id),
        )

    @staticmethod
    def _rim_coverage_certificate(
        certificate: Any,
        actual_count: int,
        spheres: tuple[tuple[float, float, float, float], ...],
    ) -> _RimCoverageWitness:
        if (
            not isinstance(certificate, Mapping)
            or certificate.get("schema") != "curobo-rim-fit/1"
            or certificate.get("frame") != "mesh_local"
            or certificate.get("contour_kind") != "outer_convex_projected_contour"
            or certificate.get("concavity_handling") != "outer_convex_projection_bridges_concavities"
            or certificate.get("full_volume_covered") is not False
            or certificate.get("whole_plate_volume_covered") is not False
            or certificate.get("outer_contour_height_band_covered") is not True
            or certificate.get("boundary_vertices_covered") is not True
            or type(certificate.get("sphere_count")) is not int
            or certificate.get("sphere_count") != actual_count
            or not 4 <= actual_count <= 50
            or type(certificate.get("uncovered_boundary_vertices")) is not int
            or certificate.get("uncovered_boundary_vertices") != 0
        ):
            raise ConfigurationError("cuRobo rim attachment fit returned an invalid outer-contour certificate")
        for name in ("maximum_assigned_outer_contour_gap_m", "maximum_boundary_vertex_gap_m"):
            value = certificate.get(name)
            if type(value) not in (int, float) or value != 0.0:
                raise ConfigurationError("cuRobo rim attachment certificate declares uncovered contour geometry")
        margin_names = (
            "containment_margin_m", "minimum_boundary_vertex_margin_m",
            "minimum_assigned_outer_contour_margin_m",
        )
        margin_values = []
        for name in margin_names:
            value = certificate.get(name)
            if value is None or type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ConfigurationError("cuRobo rim attachment certificate has invalid positive coverage margins")
            margin_values.append(float(value))
        margins = tuple(margin_values)
        if not math.isclose(margins[0], min(margins[1:]), rel_tol=0, abs_tol=1e-12):
            raise ConfigurationError("cuRobo rim attachment certificate has inconsistent coverage margins")

        def points(value: Any, minimum: int) -> tuple[tuple[float, float, float], ...]:
            if not isinstance(value, (tuple, list)) or len(value) < minimum:
                raise ConfigurationError("cuRobo rim attachment certificate has empty coverage witnesses")
            result = []
            for point in value:
                if (not isinstance(point, (tuple, list)) or len(point) != 3
                        or any(type(v) not in (int, float) or not math.isfinite(v) for v in point)):
                    raise ConfigurationError("cuRobo rim attachment certificate has invalid coverage points")
                result.append((float(point[0]), float(point[1]), float(point[2])))
            if len(set(result)) < minimum:
                raise ConfigurationError("cuRobo rim attachment certificate has degenerate coverage points")
            return tuple(result)

        sections = certificate.get("section_corners_m")
        if not isinstance(sections, (tuple, list)) or len(sections) != actual_count:
            raise ConfigurationError("cuRobo rim attachment certificate sections differ from the sphere count")
        witness = _RimCoverageWitness(
            tuple(points(section, 4) for section in sections),
            points(certificate.get("boundary_vertices_m"), 3),
        )
        assigned_margin, boundary_margin = witness.coverage_margins(spheres)
        if (margins[0] > min(assigned_margin, boundary_margin) + 1e-12
                or margins[1] > boundary_margin + 1e-12 or margins[2] > assigned_margin + 1e-12):
            raise ConfigurationError("cuRobo rim attachment certificate overstates its actual coverage margin")
        return witness

    def _fit_attachment_spheres(
        self,
        bindings: CuroboBindings,
        payload: CollisionObject,
        attachment: AttachedObject,
        configured_capacity: int,
        slot: str = _ATTACHED_SPHERE_LINK,
    ) -> _AttachedSphereFit:
        fit_spheres = bindings.fit_spheres_to_mesh
        fit_types = bindings.sphere_fit_type_cls
        device_config_cls = bindings.device_config_cls
        numpy = bindings.numpy
        torch = bindings.torch
        if not callable(fit_spheres) or fit_types is None or not callable(device_config_cls) or numpy is None:
            raise ConfigurationError("cuRobo public sphere_fit bindings are incomplete")
        requested_budget = self.config.attached_object_sphere_budget_overrides.get(
            payload.object_id, self.config.attached_object_sphere_budget,
        )
        expected_capacity = self.config.attached_object_sphere_capacity_overrides.get(
            attachment.robot_link, self.config.attached_object_sphere_budget,
        )
        if configured_capacity != expected_capacity or requested_budget > configured_capacity:
            raise ConfigurationError(
                "cuRobo attached_object native capacity differs from the public sphere budget: "
                f"budget={requested_budget}, capacity={configured_capacity}"
            )
        mesh, fit_mesh_sha256 = self._attachment_trimesh(
            bindings,
            payload,
            attachment,
        )
        fit_policy_key = self._attachment_fit_policy_key(payload.object_id)
        expected_fit_type = fit_policy_key[0]
        max_bottom_protrusion = fit_policy_key[3]
        native_fit_type = getattr(fit_types, expected_fit_type.upper(), None)
        if native_fit_type is None:
            raise ConfigurationError(
                f"cuRobo public sphere fit type {expected_fit_type!r} is unavailable"
            )
        fit_arguments: dict[str, Any] = {
            "num_spheres": requested_budget,
            "fit_type": native_fit_type,
            "compute_metrics": True,
            "max_bottom_protrusion_m": max_bottom_protrusion,
            "device_cfg": device_config_cls(device=_native_device_name(self.config.device)),
        }
        if expected_fit_type == "bounded":
            fit_arguments["max_protrusion_m"] = fit_policy_key[4]
        clip_plane = self.config.attached_object_sphere_clip_planes.get(attachment.object_id)
        if clip_plane is not None:
            fit_arguments["clip_plane"] = clip_plane
        with _ATTACHED_FIT_LOCK:
            numpy_state = numpy.random.get_state()
            torch_state = torch.random.get_rng_state()
            cuda_states = None
            cuda = getattr(torch, "cuda", None)
            if cuda is not None and callable(getattr(cuda, "is_available", None)) and cuda.is_available():
                cuda_states = cuda.get_rng_state_all()
            try:
                numpy.random.seed(self.config.seed)
                torch.manual_seed(self.config.seed)
                if cuda_states is not None:
                    torch.cuda.manual_seed_all(self.config.seed)
                result = fit_spheres(
                    mesh,
                    **fit_arguments,
                )
            finally:
                numpy.random.set_state(numpy_state)
                torch.random.set_rng_state(torch_state)
                if cuda_states is not None:
                    torch.cuda.set_rng_state_all(cuda_states)
        debug = getattr(result, "debug_info", None)
        if not isinstance(debug, Mapping):
            raise ConfigurationError("cuRobo sphere fit returned no algorithm attestation")
        fallback_used = debug.get("fallback_used")
        used_convex_hull = debug.get("used_convex_hull")
        fit_type = debug.get("fit_type")
        debug_requested = debug.get("requested_n_spheres")
        debug_resolved = debug.get("resolved_n_spheres")
        if (
            fallback_used is not False
            or type(used_convex_hull) is not bool
            or debug.get("auto_n_spheres") is not False
            or type(debug_requested) is not int
            or debug_requested != requested_budget
            or type(debug_resolved) is not int
            or debug_resolved != requested_budget
            or fit_type != expected_fit_type
        ):
            raise ConfigurationError(
                "cuRobo attached-object fit returned inconsistent public explicit-budget algorithm attestation"
            )
        full_volume_covered = False
        verified_max_protrusion = None
        containment_margin = None
        if expected_fit_type == "bounded":
            certificate = debug.get("bounded")
            requested_outward = fit_policy_key[4]
            if requested_outward is None:
                raise ConfigurationError("bounded attachment fitting has no requested outward bound")
            effective_outward = min(requested_outward, max_bottom_protrusion)
            verified_outward = (
                certificate.get("verified_max_protrusion_m") if isinstance(certificate, Mapping) else None
            )
            margin = certificate.get("containment_margin_m") if isinstance(certificate, Mapping) else None
            if (
                not isinstance(certificate, Mapping)
                or certificate.get("full_volume_covered") is not True
                or certificate.get("max_protrusion_m") != effective_outward
                or verified_outward is None
                or type(verified_outward) not in (int, float)
                or not math.isfinite(verified_outward)
                or not 0.0 <= verified_outward <= effective_outward
                or margin is None
                or type(margin) not in (int, float)
                or not math.isfinite(margin)
                or margin <= 0
                or used_convex_hull is not False
            ):
                raise ConfigurationError(
                    "cuRobo bounded attachment fit returned no valid full-volume/outward certificate"
                )
            full_volume_covered = True
            verified_max_protrusion = float(verified_outward)
            containment_margin = float(margin)
        centers = _tolist(getattr(result, "centers", None))
        radii = _tolist(getattr(result, "radii", None))
        actual_count = getattr(result, "num_spheres", None)
        if (
            type(actual_count) is not int
            or actual_count < 1
            or not isinstance(centers, list)
            or not isinstance(radii, list)
            or len(centers) != actual_count
            or len(radii) != actual_count
        ):
            raise ConfigurationError(
                "cuRobo attached-object fit returned an invalid actual sphere count; "
                f"requested_budget={requested_budget}, actual={actual_count!r}"
            )
        if actual_count > configured_capacity:
            raise ConfigurationError(
                "cuRobo public explicit-budget sphere fit exceeds the configured "
                "attached_object capacity: "
                f"required={actual_count}, current={configured_capacity}. Increase "
                "CuroboConfig.attached_object_sphere_budget to "
                f"at least {actual_count} for this payload and seed"
            )
        rim_witness = None
        if expected_fit_type == "rim":
            if used_convex_hull is not False or actual_count != requested_budget:
                raise ConfigurationError("cuRobo rim attachment fit returned inconsistent contour/budget evidence")
            try:
                mesh_spheres = tuple(
                    (float(center[0]), float(center[1]), float(center[2]), float(radius))
                    for center, radius in zip(centers, radii, strict=True)
                )
            except (IndexError, TypeError, ValueError) as error:
                raise ConfigurationError("cuRobo rim attachment fit returned invalid centers or radii") from error
            rim_witness = self._rim_coverage_certificate(debug.get("rim"), actual_count, mesh_spheres)
        minimum_z = (
            float(numpy.asarray(mesh.vertices)[:, 2].min())
            - max_bottom_protrusion
        )
        spheres: list[tuple[float, float, float, float]] = []
        maximum_conversion_error = 0.0
        try:
            for center, radius_value in zip(centers, radii, strict=True):
                center_values = tuple(float(value) for value in center)
                radius = float(radius_value)
                if (
                    len(center_values) != 3
                    or any(not math.isfinite(value) for value in center_values)
                    or not math.isfinite(radius)
                    or radius <= 0.0
                ):
                    raise ValueError
                if center_values[2] - radius < minimum_z:
                    raise ValueError("attached sphere exceeds the mesh-local bottom bound")
                center_link = attachment.link_from_object.compose(Transform(center_values)).position
                converted = (
                        _float32_value(center_link[0]),
                        _float32_value(center_link[1]),
                        _float32_value(center_link[2]),
                        _float32_value(radius),
                )
                if containment_margin is not None:
                    center_error = math.dist(center_link, converted[:3])
                    conversion_error = center_error + abs(radius - converted[3])
                    if conversion_error >= containment_margin:
                        raise ValueError("attachment frame conversion consumes the full-volume containment margin")
                    maximum_conversion_error = max(maximum_conversion_error, conversion_error)
                spheres.append(converted)
        except (TypeError, ValueError) as error:
            raise ConfigurationError("cuRobo attached-object fit returned invalid centers or radii") from error
        if verified_max_protrusion is not None:
            verified_max_protrusion += maximum_conversion_error
            if verified_max_protrusion > effective_outward:
                raise ConfigurationError("attachment frame conversion exceeds the verified outward bound")
        rim_witness_link = None if rim_witness is None else rim_witness.transformed(attachment.link_from_object)
        rim_verified_margin = (
            None if rim_witness_link is None else rim_witness_link.coverage_margin(tuple(spheres))
        )
        metrics = getattr(result, "metrics", None)
        metric_names = (
            "coverage",
            "protrusion",
            "protrusion_dist_mean",
            "protrusion_dist_p95",
            "surface_gap_mean",
            "surface_gap_p95",
            "max_uncovered_gap",
            "volume_ratio",
        )
        try:
            metric_values = {name: float(getattr(metrics, name)) for name in metric_names}
        except (AttributeError, TypeError, ValueError) as error:
            raise ConfigurationError("cuRobo attached-object fit returned incomplete quality metrics") from error
        if any(not math.isfinite(value) or value < 0.0 for value in metric_values.values()) or any(
            metric_values[name] > 1.0 for name in ("coverage", "protrusion")
        ):
            raise ConfigurationError("cuRobo attached-object fit returned invalid quality metrics")
        templates = tuple(
            CollisionSphereTemplate(
                f"attached:{attachment.object_id}:sphere_{index:02d}",
                slot,
                (sphere[0], sphere[1], sphere[2]),
                sphere[3],
            )
            for index, sphere in enumerate(spheres)
        )
        return _AttachedSphereFit(
            object_id=attachment.object_id,
            geometry_sha256=attached_object_geometry_sha256(
                payload,
                attachment,
            ),
            fit_mesh_sha256=fit_mesh_sha256,
            anchor_link_id=attachment.robot_link,
            requested_mode="explicit_budget",
            requested_budget=requested_budget,
            actual_count=actual_count,
            configured_capacity=configured_capacity,
            fallback_used=fallback_used,
            used_convex_hull=used_convex_hull,
            fit_type=fit_type,
            full_volume_covered=full_volume_covered,
            verified_max_protrusion_m=verified_max_protrusion,
            fit_policy_key=fit_policy_key,
            rim_witness_link=rim_witness_link,
            rim_verified_margin_m=rim_verified_margin,
            seed=self.config.seed,
            spheres_link=tuple(spheres),
            sphere_set_sha256=collision_sphere_set_sha256(templates),
            coverage=metric_values["coverage"],
            protrusion=metric_values["protrusion"],
            protrusion_mean_m=metric_values["protrusion_dist_mean"],
            protrusion_p95_m=metric_values["protrusion_dist_p95"],
            surface_gap_mean_m=metric_values["surface_gap_mean"],
            surface_gap_p95_m=metric_values["surface_gap_p95"],
            max_uncovered_gap_m=metric_values["max_uncovered_gap"],
            volume_ratio=metric_values["volume_ratio"],
        )

    @staticmethod
    def _attachment_manager(solver: Any) -> Any:
        manager = getattr(solver, "attachment_manager", None)
        if manager is None:
            raise ConfigurationError("cuRobo MotionPlanner has no public attachment_manager")
        if not callable(getattr(manager, "update", None)) or not callable(getattr(manager, "detach", None)):
            raise ConfigurationError("cuRobo attachment_manager public update/detach API is unavailable")
        return manager

    @staticmethod
    def _attachment_local_values(kinematics_params: Any, slot: str = _ATTACHED_SPHERE_LINK) -> list[list[float]]:
        get_link_spheres = getattr(kinematics_params, "get_link_spheres", None)
        if not callable(get_link_spheres):
            raise ConfigurationError("cuRobo KinematicsParams.get_link_spheres is unavailable")
        values = _tolist(get_link_spheres(slot))
        if not isinstance(values, list) or any(not isinstance(item, list) or len(item) != 4 for item in values):
            raise ConfigurationError("cuRobo attached_object link-local sphere readback is invalid")
        return values

    def _attachment_native_capacity(self, kinematics_params: Any, slot: str = _ATTACHED_SPHERE_LINK) -> int:
        get_number_of_spheres = getattr(
            kinematics_params,
            "get_number_of_spheres",
            None,
        )
        if not callable(get_number_of_spheres):
            raise ConfigurationError("cuRobo KinematicsParams.get_number_of_spheres is unavailable")
        native_capacity = get_number_of_spheres(slot)
        local_capacity = len(self._attachment_local_values(kinematics_params, slot))
        robot_cfg = self.robot_config.get("robot_cfg")
        kinematics_cfg = robot_cfg.get("kinematics") if isinstance(robot_cfg, Mapping) else None
        allocations = kinematics_cfg.get("extra_collision_spheres") if isinstance(kinematics_cfg, Mapping) else None
        configured_capacity = allocations.get(slot) if isinstance(allocations, Mapping) else None
        if (self._fixed_model and self.config.attached_object_active_capacity_only
                and type(configured_capacity) is int and configured_capacity > 0):
            context = self._arm_planning_context
            anchors = set() if context is None else {a.robot_link for a in context.attachments.attachments}
            if _attachment_slots(self.robot_config).get(slot) not in anchors:
                configured_capacity = 1
        if (
            type(native_capacity) is not int
            or native_capacity <= 0
            or type(configured_capacity) is not int
            or configured_capacity <= 0
            or native_capacity != local_capacity
            or native_capacity != configured_capacity
        ):
            raise ConfigurationError(
                "cuRobo attached_object capacity does not close across the robot "
                "config and public KinematicsParams readback: "
                f"configured={configured_capacity!r}, "
                f"get_number_of_spheres={native_capacity!r}, "
                f"get_link_spheres={local_capacity}"
            )
        return native_capacity

    def _verify_attachment_link_state(
        self,
        kinematics_params: Any,
        expected: _AttachedSphereFit | _CompoundSphereFit | None,
        slot: str = _ATTACHED_SPHERE_LINK,
        *, verify_total: bool = True,
    ) -> tuple[tuple[float, float, float, float], ...]:
        local = self._attachment_local_values(kinematics_params, slot)
        capacity = self._attachment_native_capacity(kinematics_params, slot)
        active_local_values: list[tuple[float, float, float, float]] = []
        for sphere in local:
            if float(sphere[3]) > 0.0:
                active_local_values.append(
                    (
                        float(sphere[0]),
                        float(sphere[1]),
                        float(sphere[2]),
                        float(sphere[3]),
                    )
                )
        active_local = tuple(active_local_values)
        inactive = tuple(sphere for sphere in local if float(sphere[3]) <= 0.0)
        if expected is None:
            if active_local or len(inactive) != len(local):
                raise ConfigurationError("cuRobo detach did not restore every attached_object radius negative")
        else:
            if expected.configured_capacity != capacity:
                raise ConfigurationError(
                    "cuRobo attached sphere fit was attested for a different native "
                    f"capacity: fitted={expected.configured_capacity}, current={capacity}"
                )
            if len(active_local) != len(expected.spheres_link):
                raise ConfigurationError(
                    "cuRobo attached sphere readback count differs from fitted actual count: "
                    f"readback={len(active_local)}, fitted={len(expected.spheres_link)}"
                )
            for observed, fitted in zip(
                active_local,
                expected.spheres_link,
                strict=True,
            ):
                if (
                    math.dist(observed[:3], fitted[:3]) > _ATTACHED_FK_CENTER_TOLERANCE_M
                    or abs(observed[3] - fitted[3]) > _ATTACHED_RADIUS_TOLERANCE_M
                ):
                    raise ConfigurationError("cuRobo attached link-local sphere readback differs from fitted values")
        if not verify_total:
            return active_local
        link_spheres = _tolist(getattr(kinematics_params, "link_spheres", None))
        while (
            isinstance(link_spheres, list)
            and len(link_spheres) == 1
            and link_spheres
            and isinstance(link_spheres[0], list)
            and link_spheres[0]
            and isinstance(link_spheres[0][0], list)
        ):
            link_spheres = link_spheres[0]
        if not isinstance(link_spheres, list):
            raise ConfigurationError("cuRobo KinematicsParams.link_spheres readback is invalid")
        active_total = sum(
            1 for sphere in link_spheres if isinstance(sphere, list) and len(sphere) == 4 and float(sphere[3]) > 0.0
        )
        base_count = len(_configured_collision_sphere_templates(self.robot_config))
        expected_total = base_count + sum(len(fit.spheres_link) for fit in self._payload_fits.values())
        if active_total != expected_total:
            raise ConfigurationError(
                "cuRobo active collision-sphere count does not close against the "
                f"authored baseline and attached readback: active={active_total}, "
                f"baseline={base_count}, attached={expected_total - base_count}"
            )
        return active_local

    def _motion_attachment_state_may_be_active(self) -> bool:
        return (
            bool(self._payload_fits) or self._motion_attachment_key is not None
            or self._attached_sphere_fit is not None
            or self._attached_sphere_attestation is not None
        )

    def _clear_motion_attachment_state(self) -> None:
        self._payload_fits.clear()
        self._payload_sync_keys.clear()
        self._payload_attestations = ()
        self._motion_attachment_key = None
        self._attached_sphere_fit = None
        self._attached_sphere_attestation = None

    def _detach_motion_attachment(self, solver: Any) -> None:
        try:
            manager = self._attachment_manager(solver)
            for slot in _attachment_slots(self.robot_config):
                manager.detach(link_name=slot)
                self._verify_attachment_link_state(manager.kinematics_params, None, slot, verify_total=False)
            self._payload_fits.clear()
            for slot in _attachment_slots(self.robot_config):
                self._verify_attachment_link_state(manager.kinematics_params, None, slot)
            clear_filters = getattr(solver, "set_collision_pair_filters", None)
            if self.config.preserve_authored_payload_collision_filters and callable(clear_filters):
                clear_filters({})
        except Exception as failure:
            failure.add_note("cuRobo attached_object detach/readback failed; motion solver was poisoned")
            self._poison_motion_after_attachment_rollback(solver, failure)
            raise
        self._clear_motion_attachment_state()

    @staticmethod
    def _first_sphere_configuration(value: object) -> list[list[float]]:
        values = _tolist(value)
        while (
            isinstance(values, list)
            and len(values) == 1
            and values
            and isinstance(values[0], list)
            and values[0]
            and isinstance(values[0][0], list)
        ):
            values = values[0]
        if not isinstance(values, list) or any(not isinstance(item, list) or len(item) != 4 for item in values):
            raise ConfigurationError("cuRobo public FK sphere readback is invalid")
        return values

    def _sync_motion_attachment(
        self,
        bindings: CuroboBindings,
        solver: Any,
        task_state: JointState,
        native_state: Any,
        robot_root: RobotRootState,
    ) -> AttachedCollisionSphereAttestation | None:
        attachment_state_before_sync = self._motion_attachment_state_may_be_active()
        try:
            result = self._sync_motion_attachment_unchecked(
                bindings,
                solver,
                task_state,
                native_state,
                robot_root,
            )
            self._sync_motion_collision_filters(solver)
            return result
        except Exception as failure:
            context = self._arm_planning_context
            context_has_attachment = context is not None and bool(context.attachments.attachments)
            if context_has_attachment and (
                attachment_state_before_sync or self._motion_attachment_state_may_be_active()
            ):
                try:
                    self._detach_motion_attachment(solver)
                except Exception as cleanup_error:
                    failure.add_note(
                        f"cuRobo attachment rollback also failed: {type(cleanup_error).__name__}: {cleanup_error}"
                    )
            raise

    def _sync_motion_collision_filters(self, solver: Any) -> None:
        """Preserve authored payload/world exclusions without removing obstacles."""
        if not self.config.preserve_authored_payload_collision_filters:
            return
        context = self._arm_planning_context
        pairs: dict[str, set[int]] = {}
        if context is not None and context.attachments.attachments:
            objects = {obj.object_id: obj for obj in context.collision_world.objects}
            for attachment in context.attachments.attachments:
                payload = objects[attachment.object_id]
                if not any(source.collision_filter is not None
                           for link in payload.links for source in link.collisions):
                    continue
                manager = self._attachment_manager(solver)
                loaded = set(solver.scene_collision_checker.get_obstacle_names())
                slot = _attachment_slot(self.robot_config, attachment)
                indices = tuple(int(value) for value in _tolist(
                    manager.kinematics_params.get_sphere_index_from_link_name(slot)
                ))
                slot_fit = self._payload_fits.get(slot)
                members = slot_fit.members if isinstance(slot_fit, _CompoundSphereFit) else ()
                if members:
                    offset = 0
                    for fit in members:
                        if fit.object_id == payload.object_id:
                            indices = indices[offset:offset + len(fit.spheres_link)]
                            break
                        offset += len(fit.spheres_link)
                    else:
                        raise ConfigurationError("compound collision filter has no fitted payload member")
                for obstacle in context.collision_world.objects:
                    for collision in (item for link in obstacle.links for item in link.collisions):
                        if collision.collision_id not in loaded:
                            continue
                        interactions = {
                            source.collision_filter is None
                            or source.collision_filter.interacts(collision.collision_filter)
                            for link in payload.links for source in link.collisions
                        }
                        if len(interactions) > 1:
                            raise ConfigurationError(
                                "Payload geometries have different authored collision filters; "
                                "a combined sphere fit cannot safely preserve these exclusions"
                            )
                        if interactions == {False}:
                            pairs.setdefault(collision.collision_id, set()).update(indices)
        setter = getattr(solver, "set_collision_pair_filters", None)
        if not callable(setter):
            if pairs:
                raise ConfigurationError(
                    "Authored payload collision filters require cuRobo public "
                    "MotionPlanner.set_collision_pair_filters"
                )
            return
        setter({name: tuple(sorted(indices)) for name, indices in pairs.items()})

    def _poison_motion_after_attachment_rollback(
        self,
        contaminated_solver: object,
        failure: BaseException,
    ) -> None:
        owned_solver = self._motion
        self._motion = None
        self._readback_cache.clear()
        self._loaded_mesh_validation_cache.clear()
        self._motion_world_key = None
        self._motion_collision_cache = None
        self._motion_native_mesh_signatures = None
        self._motion_native_mesh_scene_sha256 = None
        self._clear_motion_attachment_state()
        _release_solver_after_failure(contaminated_solver, failure)
        if owned_solver is not None and owned_solver is not contaminated_solver:
            _release_solver_after_failure(owned_solver, failure)

    def _sync_motion_attachment_unchecked(
        self, bindings: CuroboBindings, solver: Any, task_state: JointState,
        native_state: Any, robot_root: RobotRootState,
    ) -> AttachedCollisionSphereAttestation | None:
        context = self._arm_planning_context
        if context is None:
            return None
        attachments = context.attachments.attachments
        if not attachments:
            if self._motion_attachment_state_may_be_active():
                self._detach_motion_attachment(solver)
            self._payload_attestations = ()
            return None
        payloads = {item.object_id: item for item in context.collision_world.objects}
        attestations: list[AttachedCollisionSphereAttestation] = []
        groups: dict[str, list[AttachedObject]] = {}
        for attachment in attachments:
            groups.setdefault(_attachment_slot(self.robot_config, attachment), []).append(attachment)
        for slot, members in groups.items():
            if len(members) > 1:
                attestations.extend(self._sync_compound_motion_attachment(
                    bindings, solver, task_state, native_state, robot_root, context,
                    tuple(sorted(members, key=lambda member: member.object_id)), payloads, slot,
                ))
                continue
            attachment = members[0]
            payload = payloads.get(attachment.object_id)
            if payload is None:
                raise ConfigurationError("Mission payload is absent from the collision world")
            attestations.append(self._sync_one_motion_attachment(
                bindings, solver, task_state, native_state, robot_root, context, attachment, payload, slot,
            ))
        manager = self._attachment_manager(solver)
        for slot, fit in self._payload_fits.items():
            self._verify_attachment_link_state(manager.kinematics_params, fit, slot)
        self._payload_attestations = tuple(attestations)
        single_fit = next(iter(self._payload_fits.values())) if len(attachments) == 1 else None
        self._attached_sphere_fit = single_fit if isinstance(single_fit, _AttachedSphereFit) else None
        self._attached_sphere_attestation = attestations[0] if len(attestations) == 1 else None
        self._motion_attachment_key = tuple(self._payload_sync_keys.items())
        return self._attached_sphere_attestation

    def _sync_compound_motion_attachment(
        self, bindings: CuroboBindings, solver: Any, task_state: JointState,
        native_state: Any, robot_root: RobotRootState, context: ArmPlanningContext,
        attachments: tuple[AttachedObject, ...], payloads: Mapping[str, CollisionObject], slot: str,
    ) -> tuple[AttachedCollisionSphereAttestation, ...]:
        """Concatenate certified co-moving geometry without dropping member collisions."""
        manager = self._attachment_manager(solver)
        capacity = self._attachment_native_capacity(manager.kinematics_params, slot)
        fits = []
        for attachment in attachments:
            payload = payloads.get(attachment.object_id)
            if payload is None:
                raise ConfigurationError("compound payload member is absent from the collision world")
            error = _attachment_config_error(self.robot_config, attachment)
            if error is not None:
                raise ConfigurationError(error.message)
            fits.append(self._fit_attachment_spheres(bindings, payload, attachment, capacity, slot))
        spheres = tuple(sphere for fit in fits for sphere in fit.spheres_link)
        if len(spheres) > capacity:
            raise ConfigurationError("compound payload capacity cannot retain all certified member spheres")
        combined = _CompoundSphereFit(tuple(fits), spheres)
        key = (id(solver), tuple((fit.object_id, fit.geometry_sha256, fit.sphere_set_sha256) for fit in fits),
               task_state.joint_names, task_state.position)
        self._payload_fits[slot] = combined
        if self._payload_sync_keys.get(slot) != key:
            manager.update(bindings.torch.as_tensor(spheres, device=self.config.device, dtype=bindings.torch.float32),
                           native_state, link_name=slot, world_objects_pose_offset=None)
        local = self._verify_attachment_link_state(manager.kinematics_params, combined, slot, verify_total=False)
        result = []
        offset = 0
        for attachment, fit in zip(attachments, fits, strict=True):
            end = offset + len(fit.spheres_link)
            result.append(self._sync_one_motion_attachment(
                bindings, solver, task_state, native_state, robot_root, context,
                attachment, payloads[attachment.object_id], slot,
                preloaded_fit=fit, preloaded_local=local[offset:end], preloaded_offset=offset,
            ))
            offset = end
        self._payload_sync_keys[slot] = key
        return tuple(result)

    def _sync_one_motion_attachment(
        self, bindings: CuroboBindings, solver: Any, task_state: JointState,
        native_state: Any, robot_root: RobotRootState, context: ArmPlanningContext,
        attachment: AttachedObject, payload: CollisionObject, slot: str,
        *, preloaded_fit: _AttachedSphereFit | None = None,
        preloaded_local: tuple[tuple[float, float, float, float], ...] | None = None,
        preloaded_offset: int = 0,
    ) -> AttachedCollisionSphereAttestation:
        manager = self._attachment_manager(solver)
        if preloaded_fit is None:
            configured_capacity = self._attachment_native_capacity(manager.kinematics_params, slot)
            config_error = _attachment_config_error(self.robot_config, attachment)
            if config_error is not None:
                raise ConfigurationError(config_error.message)
            geometry_sha256 = attached_object_geometry_sha256(payload, attachment)
            fit = self._payload_fits.get(slot)
            if not isinstance(fit, _AttachedSphereFit):
                fit = None
            fit = fit or self._payload_fit_cache.get(slot)
            if (
                fit is None
                or fit.object_id != attachment.object_id
                or fit.anchor_link_id != attachment.robot_link
                or fit.geometry_sha256 != geometry_sha256
                or fit.configured_capacity != configured_capacity
                or fit.fit_policy_key != self._attachment_fit_policy_key(payload.object_id)
            ):
                fit = self._fit_attachment_spheres(
                    bindings,
                    payload,
                    attachment,
                    configured_capacity,
                    slot,
                )
            self._payload_fit_cache[slot] = fit
            self._payload_fits[slot] = fit
            attachment_key = (
                id(solver), fit.geometry_sha256, fit.sphere_set_sha256, task_state.joint_names, task_state.position,
            )
            if self._payload_sync_keys.get(slot) != attachment_key:
                sphere_tensor = bindings.torch.as_tensor(
                    fit.spheres_link,
                    device=self.config.device,
                    dtype=bindings.torch.float32,
                )
                manager.update(
                    sphere_tensor,
                    native_state,
                    link_name=slot,
                    world_objects_pose_offset=None,
                )
            local_values = self._verify_attachment_link_state(
                manager.kinematics_params,
                fit, slot, verify_total=False,
            )
        else:
            if preloaded_local is None:
                raise ConfigurationError("compound member lacks certified native readback")
            fit = preloaded_fit
            local_values = preloaded_local
        kinematics = getattr(solver, "kinematics", None)
        get_link_poses = getattr(kinematics, "get_link_poses", None)
        native_position = getattr(native_state, "position", None)
        if not callable(get_link_poses) or native_position is None:
            raise ConfigurationError(
                "cuRobo public Kinematics.get_link_poses is unavailable for attachment attestation"
            )
        link_names = (attachment.robot_link, slot)
        poses = get_link_poses(native_position, list(link_names))
        root_link_poses = tuple(
            Transform(
                (
                    _vector(poses.position[:, index, :], 3)[0],
                    _vector(poses.position[:, index, :], 3)[1],
                    _vector(poses.position[:, index, :], 3)[2],
                ),
                (
                    _vector(poses.quaternion[:, index, :], 4)[0],
                    _vector(poses.quaternion[:, index, :], 4)[1],
                    _vector(poses.quaternion[:, index, :], 4)[2],
                    _vector(poses.quaternion[:, index, :], 4)[3],
                ),
            )
            for index in range(2)
        )
        anchor_root, sphere_link_root = root_link_poses
        if math.dist(anchor_root.position, sphere_link_root.position) > _ATTACHED_FK_CENTER_TOLERANCE_M:
            raise ConfigurationError("cuRobo attached_object FK position does not close against its authored anchor")
        anchor_dot = abs(
            sum(
                left * right
                for left, right in zip(
                    anchor_root.quaternion,
                    sphere_link_root.quaternion,
                    strict=True,
                )
            )
        )
        anchor_angle = 2.0 * math.acos(min(1.0, max(0.0, anchor_dot)))
        if anchor_angle > _ATTACHED_ANCHOR_ANGLE_TOLERANCE_RAD:
            raise ConfigurationError("cuRobo attached_object FK orientation does not close against its authored anchor")
        compute_kinematics = getattr(solver, "compute_kinematics", None)
        if not callable(compute_kinematics):
            compute_kinematics = getattr(kinematics, "compute_kinematics", None)
        if not callable(compute_kinematics):
            raise ConfigurationError("cuRobo public compute_kinematics is unavailable for attached spheres")
        fk_result = compute_kinematics(native_state)
        fk_spheres = self._first_sphere_configuration(getattr(fk_result, "robot_spheres", None))
        sphere_indices = _tolist(manager.kinematics_params.get_sphere_index_from_link_name(slot))
        if not isinstance(sphere_indices, list) or any(type(index) is not int for index in sphere_indices):
            raise ConfigurationError("cuRobo attached_object sphere index readback is invalid")
        active_indices = tuple(index for index in sphere_indices if float(fk_spheres[index][3]) > 0.0)
        if preloaded_fit is not None:
            active_indices = active_indices[preloaded_offset:preloaded_offset + len(local_values)]
        if len(active_indices) != len(local_values):
            raise ConfigurationError("cuRobo public FK attached sphere count differs from link-local readback")
        local_templates = tuple(
            CollisionSphereTemplate(
                f"attached:{attachment.object_id}:sphere_{index:02d}",
                slot,
                (sphere[0], sphere[1], sphere[2]),
                sphere[3],
            )
            for index, sphere in enumerate(local_values)
        )
        if collision_sphere_set_sha256(local_templates) != fit.sphere_set_sha256:
            raise ConfigurationError("cuRobo attached link-local sphere digest differs from the fitted set")
        world_spheres = tuple(
            WorldCollisionSphere(
                local_templates[index].sphere_id,
                slot,
                robot_root.pose.compose(
                    Transform(
                        (
                            float(fk_spheres[sphere_index][0]),
                            float(fk_spheres[sphere_index][1]),
                            float(fk_spheres[sphere_index][2]),
                        )
                    )
                ).position,
                float(fk_spheres[sphere_index][3]),
            )
            for index, sphere_index in enumerate(active_indices)
        )
        anchor_world = robot_root.pose.compose(anchor_root)
        sphere_link_world = robot_root.pose.compose(sphere_link_root)
        rim_verified_margin = fit.rim_verified_margin_m
        if fit.rim_witness_link is not None:
            observed_spheres = tuple((*sphere.center_world_m, sphere.radius_m) for sphere in world_spheres)
            rim_verified_margin = min(
                fit.rim_witness_link.coverage_margin(local_values),
                fit.rim_witness_link.transformed(
                    Transform(sphere_link_world.position, sphere_link_world.quaternion),
                ).coverage_margin(observed_spheres),
            )
        attestation = AttachedCollisionSphereAttestation(
            object_id=attachment.object_id,
            geometry_sha256=fit.geometry_sha256,
            fit_mesh_sha256=fit.fit_mesh_sha256,
            attachment_revision=context.attachments.revision,
            world_frame_id=context.frame_id.value,
            anchor_link_id=attachment.robot_link,
            sphere_link_id=slot,
            link_from_object=WorldPose(
                attachment.link_from_object.position,
                attachment.link_from_object.quaternion,
            ),
            anchor_world_pose=WorldPose(
                anchor_world.position,
                anchor_world.quaternion,
            ),
            sphere_link_world_pose=WorldPose(
                sphere_link_world.position,
                sphere_link_world.quaternion,
            ),
            requested_mode=fit.requested_mode,
            requested_budget=fit.requested_budget,
            actual_count=fit.actual_count,
            configured_capacity=fit.configured_capacity,
            fallback_used=fit.fallback_used,
            used_convex_hull=fit.used_convex_hull,
            fit_type=fit.fit_type,
            full_volume_covered=fit.full_volume_covered,
            verified_max_protrusion_m=fit.verified_max_protrusion_m,
            rim_contour_covered=fit.rim_witness_link is not None,
            rim_verified_margin_m=rim_verified_margin,
            seed=fit.seed,
            local_spheres=local_templates,
            world_spheres=world_spheres,
            sphere_set_sha256=fit.sphere_set_sha256,
            coverage=fit.coverage,
            protrusion=fit.protrusion,
            protrusion_mean_m=fit.protrusion_mean_m,
            protrusion_p95_m=fit.protrusion_p95_m,
            surface_gap_mean_m=fit.surface_gap_mean_m,
            surface_gap_p95_m=fit.surface_gap_p95_m,
            max_uncovered_gap_m=fit.max_uncovered_gap_m,
            volume_ratio=fit.volume_ratio,
        )
        if preloaded_fit is None:
            self._payload_sync_keys[slot] = attachment_key
        return attestation

    def _world(
        self,
        bindings: CuroboBindings,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy,
        *,
        radius_filter_root: RobotRootState | None = None,
    ) -> Any:
        return self._materialized_world(
            bindings,
            world,
            robot_root,
            policy,
            radius_filter_root=radius_filter_root,
        ).native_world

    @staticmethod
    def _attest_loaded_world(
        kind: str,
        bindings: CuroboBindings,
        solver: Any,
        materialized: CuroboWorldMaterialization,
    ) -> None:
        checker = getattr(solver, "scene_collision_checker", None)
        get_names = getattr(checker, "get_obstacle_names", None)
        if not callable(get_names):
            if bindings.scene_cls is not None:
                raise ConfigurationError(f"cuRobo {kind} solver cannot attest its loaded obstacle names")
            return
        raw_names = get_names()
        if not isinstance(raw_names, (list, tuple)) or any(not isinstance(name, str) or not name for name in raw_names):
            raise ConfigurationError(f"cuRobo {kind} solver returned invalid loaded obstacle names")
        loaded = tuple(sorted(raw_names))
        expected = materialized.obstacle_ids
        if len(loaded) != len(set(loaded)) or loaded != expected:
            missing = tuple(sorted(set(expected) - set(loaded)))
            unexpected = tuple(sorted(set(loaded) - set(expected)))
            raise ConfigurationError(
                f"cuRobo {kind} world attestation failed: missing={missing!r}, unexpected={unexpected!r}"
            )

    def _loaded_alignment_obstacles(
        self,
        bindings: CuroboBindings,
        solver: Any,
        materialized: CuroboWorldMaterialization,
        robot_root: RobotRootState,
    ) -> tuple[
        tuple[WorldMeshProjection, ...],
        LoadedObstaclePoseAttestation | None,
    ]:
        checker = getattr(solver, "scene_collision_checker", None)
        if checker is None:
            raise ConfigurationError("cuRobo motion solver has no scene collision checker")
        if bindings.warp is None:
            raise ConfigurationError("cuRobo motion bindings do not expose the public Warp module")
        try:
            snapshot = read_collision_checker_snapshot(
                checker,
                torch_module=bindings.torch,
                warp_module=bindings.warp,
                env_idx=0,
                cache=self._readback_cache,
            )
        except CuroboReadbackError as error:
            raise ConfigurationError(f"cuRobo collision checker readback failed: {error}") from error
        if type(snapshot) is not CuroboSceneReadback:
            raise ConfigurationError("cuRobo collision checker readback is invalid")
        if type(snapshot.env_idx) is not int or snapshot.env_idx != 0:
            raise ConfigurationError("cuRobo collision checker returned the wrong loaded environment")
        if type(snapshot.cuboids) is not tuple or type(snapshot.meshes) is not tuple:
            raise ConfigurationError("cuRobo loaded scene snapshot containers must be immutable tuples")
        if any(type(item) is not CuroboCuboidReadback for item in snapshot.cuboids):
            raise ConfigurationError("cuRobo loaded scene snapshot contains an invalid cuboid")
        if any(type(item) is not CuroboMeshReadback for item in snapshot.meshes):
            raise ConfigurationError("cuRobo loaded scene snapshot contains an invalid mesh")

        materialized_by_id = {item.collision_id: item for item in materialized.geometries}
        if len(materialized_by_id) != len(materialized.geometries):
            raise ConfigurationError("cuRobo materialization produced duplicate collision IDs")
        expected_ids = set(materialized.obstacle_ids)
        if set(materialized_by_id) != expected_ids:
            raise ConfigurationError("cuRobo materialized obstacle facts do not cover its native world")
        cuboids_by_id: dict[str, object] = {}
        meshes_by_id: dict[str, object] = {}
        for item, target, label in (
            *((item, cuboids_by_id, "cuboid") for item in snapshot.cuboids),
            *((item, meshes_by_id, "mesh") for item in snapshot.meshes),
        ):
            name = getattr(item, "name", None)
            if (
                type(name) is not str
                or not name
                or name != name.strip()
                or name in cuboids_by_id
                or name in meshes_by_id
            ):
                raise ConfigurationError(f"cuRobo loaded scene contains an invalid or duplicate {label} name")
            target[name] = item
        loaded_ids = set(cuboids_by_id) | set(meshes_by_id)
        if loaded_ids != expected_ids:
            missing = tuple(sorted(expected_ids - loaded_ids))
            unexpected = tuple(sorted(loaded_ids - expected_ids))
            raise ConfigurationError(
                "cuRobo loaded scene snapshot differs from materialization: "
                f"missing={missing!r}, unexpected={unexpected!r}"
            )
        expected_cuboids = {
            geometry_id for geometry_id, item in materialized_by_id.items() if isinstance(item.geometry, Cuboid)
        }
        if set(cuboids_by_id) != expected_cuboids:
            mismatched = tuple(sorted(set(cuboids_by_id) ^ expected_cuboids))
            raise ConfigurationError(f"cuRobo loaded obstacle types differ from materialization: ids={mismatched!r}")
        expected_meshes = expected_ids - expected_cuboids
        native_signatures = dict(materialized.native_mesh_signatures)
        if (
            len(native_signatures) != len(materialized.native_mesh_signatures)
            or set(native_signatures) != expected_meshes
            or any(
                type(value) is not str
                or len(value) != 64
                or any(character not in "0123456789abcdef" for character in value)
                for value in native_signatures.values()
            )
        ):
            raise ConfigurationError("cuRobo materialized mesh signatures do not close over loaded meshes")

        mesh_ids: set[int] = set()
        root_world = robot_root.pose.transform
        projections: list[WorldMeshProjection] = []
        pose_diagnostics: list[_LoadedPoseDiagnostic] = []
        pose_violations: list[_LoadedPoseDiagnostic] = []
        for geometry_id in sorted(expected_ids):
            expected = materialized_by_id[geometry_id]
            if geometry_id in cuboids_by_id:
                loaded = cuboids_by_id[geometry_id]
                dims_value = _loaded_vector(
                    getattr(loaded, "dims", None),
                    3,
                    f"cuboid {geometry_id!r} dims",
                )
                dims = (dims_value[0], dims_value[1], dims_value[2])
                vertices, triangles = _loaded_cuboid_mesh(dims)
                mesh_sha256 = expected.mesh_sha256
            else:
                loaded = meshes_by_id[geometry_id]
                mesh_id = getattr(loaded, "mesh_id", None)
                if type(mesh_id) is not int or mesh_id < 0 or mesh_id in mesh_ids:
                    raise ConfigurationError("cuRobo loaded mesh IDs must be unique non-negative integers")
                mesh_ids.add(mesh_id)
                if getattr(loaded, "scale_baked", None) is not True:
                    raise ConfigurationError(f"cuRobo loaded mesh {geometry_id!r} has unbaked scale")
                vertices, triangles = self._loaded_mesh_validation_cache.validate(
                    getattr(loaded, "vertices", None),
                    getattr(loaded, "faces", None),
                    f"mesh {geometry_id!r}",
                )
                mesh_sha256 = expected.mesh_sha256
            expected_vertices = tuple((vertex[0], vertex[1], vertex[2]) for vertex in expected.vertices_geometry_m)
            try:
                surface_matches = self._loaded_surface_cache.matches(
                    geometry_id,
                    expected_vertices,
                    expected.triangles,
                    vertices,
                    triangles,
                    tolerance_m=_LOADED_SURFACE_TOLERANCE_M,
                )
            except ValueError as error:
                raise ConfigurationError(f"cuRobo loaded obstacle {geometry_id!r} has an invalid surface") from error
            if not surface_matches:
                raise ConfigurationError(
                    f"cuRobo loaded obstacle {geometry_id!r} oriented surface "
                    "differs from the materialized native geometry"
                )
            scene_from_geometry = _loaded_pose(
                getattr(loaded, "pose", None),
                geometry_id,
            )
            position_delta, position_error, angle_error = _loaded_pose_errors(
                expected.robot_root_from_geometry,
                scene_from_geometry,
            )
            axis_error = max(abs(value) for value in position_delta)
            try:
                position_scale, position_ulp, position_limit = _loaded_pose_position_limit(
                    expected.robot_root_from_geometry
                )
            except (OverflowError, ValueError) as error:
                raise ConfigurationError(
                    f"cuRobo loaded obstacle {geometry_id!r} expected pose "
                    "cannot define a finite float32 ULP position bound"
                ) from error
            pose_diagnostic = _LoadedPoseDiagnostic(
                geometry_id=geometry_id,
                expected=expected.robot_root_from_geometry,
                loaded=scene_from_geometry,
                position_delta_m=position_delta,
                position_linf_error_m=axis_error,
                position_euclidean_error_m=position_error,
                angle_error_rad=angle_error,
                position_scale_m=position_scale,
                position_float32_ulp_m=position_ulp,
                position_linf_limit_m=position_limit,
                expected_position_float32_ulp_m=(
                    _float32_ulp(expected.robot_root_from_geometry.position[0]),
                    _float32_ulp(expected.robot_root_from_geometry.position[1]),
                    _float32_ulp(expected.robot_root_from_geometry.position[2]),
                ),
            )
            pose_diagnostics.append(pose_diagnostic)
            if axis_error > position_limit or angle_error > _LOADED_POSE_ANGLE_TOLERANCE_RAD:
                pose_violations.append(pose_diagnostic)
            world_from_geometry = root_world.compose(scene_from_geometry)
            # The frozen readback already validated every coordinate. Transform
            # positions directly; per-vertex Transform objects would also
            # validate and compose an identity quaternion that is never used.
            vertices_world = _loaded_world_vertices(vertices, world_from_geometry)
            try:
                projections.append(
                    WorldMeshProjection(
                        geometry_id,
                        mesh_sha256,
                        vertices_world,
                        triangles,
                    )
                )
            except (TypeError, ValueError) as error:
                raise ConfigurationError(f"cuRobo loaded obstacle {geometry_id!r} is invalid") from error
        axis_errors = [item.position_linf_error_m for item in pose_diagnostics]
        euclidean_errors = [item.position_euclidean_error_m for item in pose_diagnostics]
        angle_errors = [item.angle_error_rad for item in pose_diagnostics]
        position_limits = [item.position_linf_limit_m for item in pose_diagnostics]
        axis_maxima = tuple(
            max(
                (abs(item.position_delta_m[axis]) for item in pose_diagnostics),
                default=0.0,
            )
            for axis in range(3)
        )
        max_axis_by_coordinate = (
            axis_maxima[0],
            axis_maxima[1],
            axis_maxima[2],
        )
        pose_attestation: LoadedObstaclePoseAttestation | None = None
        if pose_diagnostics:
            worst_observed = max(
                pose_diagnostics,
                key=lambda item: item.position_linf_error_m,
            )
            pose_attestation = LoadedObstaclePoseAttestation(
                obstacle_count=len(pose_diagnostics),
                position_float32_ulp_multiplier=(_LOADED_POSE_FLOAT32_ULP_MULTIPLIER),
                position_linf_error_p50_m=_nearest_rank(axis_errors, 0.50),
                position_linf_error_p95_m=_nearest_rank(axis_errors, 0.95),
                position_linf_error_p99_m=_nearest_rank(axis_errors, 0.99),
                position_linf_error_max_m=max(axis_errors),
                position_axis_abs_max_m=max_axis_by_coordinate,
                position_euclidean_error_max_m=max(euclidean_errors),
                angle_error_max_rad=max(angle_errors),
                position_limit_min_m=min(position_limits),
                position_limit_max_m=max(position_limits),
                worst_geometry_id=worst_observed.geometry_id,
                worst_position_delta_m=worst_observed.position_delta_m,
                worst_position_scale_m=worst_observed.position_scale_m,
                worst_position_float32_ulp_m=(worst_observed.position_float32_ulp_m),
                worst_position_limit_m=worst_observed.position_linf_limit_m,
            )
        statistics = (
            f"count={len(pose_diagnostics)}, "
            f"position_linf_p50_m={_nearest_rank(axis_errors, 0.50):.9g}, "
            f"position_linf_p95_m={_nearest_rank(axis_errors, 0.95):.9g}, "
            f"position_linf_p99_m={_nearest_rank(axis_errors, 0.99):.9g}, "
            f"position_linf_max_m={max(axis_errors, default=0.0):.9g}, "
            f"position_axis_abs_max_m={max_axis_by_coordinate!r}, "
            f"position_euclidean_max_m={max(euclidean_errors, default=0.0):.9g}, "
            f"angle_max_rad={max(angle_errors, default=0.0):.9g}, "
            f"position_limit_min_m={min(position_limits, default=0.0):.9g}, "
            f"position_limit_max_m={max(position_limits, default=0.0):.9g}, "
            "position_limit_float32_ulp_multiplier="
            f"{_LOADED_POSE_FLOAT32_ULP_MULTIPLIER}"
        )
        _LOG.info("loaded cuRobo obstacle pose diagnostics: %s", statistics)
        if pose_violations:
            worst = tuple(
                sorted(
                    pose_violations,
                    key=lambda item: max(
                        item.position_linf_error_m / item.position_linf_limit_m,
                        item.angle_error_rad / _LOADED_POSE_ANGLE_TOLERANCE_RAD,
                    ),
                    reverse=True,
                )[:4]
            )
            raise ConfigurationError(
                "cuRobo loaded obstacle pose differs from the materialized "
                f"native geometry: violation_count={len(pose_violations)}, "
                f"{statistics}, worst={worst!r}"
            )
        return tuple(projections), pose_attestation

    def _request_root(
        self,
        state: JointState,
        robot_root: RobotRootState | None,
    ) -> RobotRootState:
        root = robot_root or self._robot_root
        if root is None:
            return RobotRootState.identity(state.robot_id, state.frame_id)
        if root.robot_id != state.robot_id:
            raise ValueError("robot root belongs to another robot")
        if root.frame_id != state.frame_id:
            raise FrameMismatchError("robot root and joint state use different frames")
        return root

    @staticmethod
    def _world_pose_in_robot_frame(
        pose: Pose,
        robot_root: RobotRootState,
    ) -> Transform:
        return pose.relative_to(robot_root.pose)

    @staticmethod
    def _robot_pose_in_world(
        position: tuple[float, ...],
        quaternion: tuple[float, ...],
        robot_root: RobotRootState,
    ) -> Pose:
        return robot_root.pose.compose(
            Transform(
                tuple(position),  # type: ignore[arg-type]
                tuple(quaternion),  # type: ignore[arg-type]
            )
        )

    def _world_filter_root(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
    ) -> RobotRootState:
        context = self._arm_planning_context
        if context is None:
            return robot_root
        if world != context.collision_world or robot_root != context.robot_root:
            raise ConfigurationError("world-filter pose requires its matching planning context")
        return robot_root if context.world_filter_root is None else context.world_filter_root

    @staticmethod
    def _motion_robot_key(robot: Mapping[str, Any], holds: Mapping[str, float] | None = None) -> str:
        canonical = _canonical_model_value({"robot": robot, "captured_holds": dict(holds or {})})
        if canonical is None:
            raise ConfigurationError("native motion model is not an exact finite model document")
        return sha256(canonical.encode()).hexdigest()

    def _retire_motion_model(self, *, preserve_context: bool = False) -> None:
        """Retire the sole numerical planner before installing different fixed transforms."""
        stale = self._motion
        self._motion = None
        self._motion_model_key = None
        self._runtime_limit_defaults = None
        if self.config.warmup_on_model_rebuild:
            self._motion_warmup_completed = False
        self._readback_cache.clear()
        self._loaded_mesh_validation_cache.clear()
        self._motion_world_key = None
        self._motion_collision_cache = None
        self._motion_native_mesh_signatures = None
        self._motion_native_mesh_scene_sha256 = None
        self._motion_pose_materialization = None
        self._clear_motion_attachment_state()
        if not preserve_context:
            self._arm_planning_context = None
        if stale is not None:
            _release_solver(stale)
            del stale
            # Native solver cycles can retain device tensors after destroy().
            # Reclaim them before allocating the replacement planner.
            gc.collect()

    def _complete_motion_state(self, state: Any) -> Any:
        if not self._fixed_model or not self._profile_locked_joints:
            return state
        if self._motion is None:
            raise ConfigurationError("reduced motion result has no owning planner")
        self._validate_motion_result_holds(state)
        native = self._motion.kinematics.get_active_js(state)
        full_state = self._motion.kinematics.get_full_js(native)
        names = tuple(full_state.joint_names)
        public = set(self.joint_names)
        if (len(names) != len(set(names)) or not public <= set(names)
                or set(names) - (public | set(self.locked_joints))):
            raise ConfigurationError("reduced motion result did not restore the complete joint layout")
        self._validate_motion_result_holds(full_state)
        return full_state

    def _validate_motion_result_holds(self, state: Any) -> None:
        names = tuple(state.joint_names)
        if len(names) != len(set(names)) or set(names) - (set(self.joint_names) | set(self.locked_joints)):
            raise ConfigurationError("reduced motion result contains duplicate or unknown coordinates")
        positions = _matrix(state.position)
        if positions is None:
            raise ConfigurationError("reduced motion result has no complete positions")
        if any(len(row) != len(names) for row in positions):
            raise ConfigurationError("reduced motion result position width differs from its names")
        for name, expected in self._profile_locked_joints.items():
            if name not in names:
                continue
            index = names.index(name)
            if any(not math.isfinite(row[index]) or
                   abs(row[index] - expected) > _NATIVE_TRAJECTORY_PROJECTION_TOLERANCE for row in positions):
                raise ConfigurationError("reduced motion result violated a captured hold")
            for quantity in ("velocity", "acceleration", "jerk"):
                values = _matrix(getattr(state, quantity, None))
                if values is not None and any(len(row) != len(names) for row in values):
                    raise ConfigurationError("reduced motion result derivative width differs from its names")
                if values is not None and any(not math.isfinite(row[index]) or
                                             abs(row[index]) > _NATIVE_TRAJECTORY_PROJECTION_TOLERANCE
                                             for row in values):
                    raise ConfigurationError("reduced motion result moved a captured hold")

    def _native_robot_input(
        self, bindings: CuroboBindings, robot_config: Mapping[str, Any] | None = None,
    ) -> dict[str, Any]:
        if robot_config is None:
            robot_config = self.robot_config if self._motion_robot is None else self._motion_robot
        robot = _v2_robot_config(robot_config)
        if not self._resident_velocity_limits:
            return robot
        config_cls = bindings.kinematics_config_cls
        if config_cls is None or not callable(bindings.device_config_cls):
            raise ConfigurationError("absolute velocity limits require cuRobo v2 KinematicsCfg")
        config = config_cls.from_robot_yaml_file(
            robot, device_cfg=bindings.device_config_cls(device=_native_device_name(self.config.device)),
        )
        velocities = self._resident_velocity_limits
        if self._fixed_model and self._motion_robot is not None:
            names = tuple(config.kinematics_config.joint_names)
            velocities = {name: velocities[name] for name in names}
        _set_native_velocity_limits(config, velocities, bindings)
        return {"robot_cfg": {"kinematics": config}}

    def _ensure_motion(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy,
        *,
        radius_filter_root: RobotRootState | None = None,
        materialized: CuroboWorldMaterialization | None = None,
        complete_joint_space: bool = False,
    ) -> tuple[CuroboBindings, Any]:
        self._assert_open()
        if self.config.attached_object_active_capacity_only and not self._fixed_model:
            raise ConfigurationError("active payload capacity requires fixed-model motion configuration")
        native_robot = self.robot_config if self._motion_robot is None else self._motion_robot
        if self._fixed_model:
            if complete_joint_space:
                native_robot = self.robot_config
            if self.config.attached_object_active_capacity_only:
                context = self._arm_planning_context
                anchors = (() if context is None else
                           tuple(a.robot_link for a in context.attachments.attachments))
                native_robot = _active_payload_capacities(native_robot, anchors)
            requested_key = self._motion_robot_key(native_robot, self._profile_locked_joints)
            if self._motion is not None and requested_key != self._motion_model_key:
                # Only the numerical coordinates change. The capture and physical
                # model remain identical; world/payload readbacks must be rebuilt.
                self._retire_motion_model(preserve_context=True)
        bindings = self._motion_bindings
        if bindings is None:
            bindings = self._motion_bindings_loader()
            self._motion_bindings = bindings
        if (
            self._motion is not None
            and materialized is None
            and self._motion_world_key
            == self._world_key(
                world,
                robot_root,
                policy,
                radius_filter_root=radius_filter_root,
            )
        ):
            return bindings, self._motion
        if materialized is None:
            materialized = self._materialized_world(
                bindings,
                world,
                robot_root,
                policy,
                radius_filter_root=radius_filter_root,
            )
        elif not isinstance(materialized, CuroboWorldMaterialization):
            raise TypeError("materialized must be a CuroboWorldMaterialization")
        if self._motion is not None and (
            not _collision_cache_covers(
                self._motion_collision_cache,
                materialized,
            )
            or (bindings.scene_cls is None and _native_mesh_cache_conflicts(
                self._motion_native_mesh_signatures,
                materialized,
            ))
            or (bindings.scene_cls is None and _native_mesh_cache_exhausted(
                self._motion_native_mesh_signatures,
                self._motion_collision_cache,
                materialized,
            ))
        ):
            if self._profiles or (bindings.scene_cls is not None and self._prepare_requested):
                raise ConfigurationError("collision world exceeds the prepared collision_cache capacity")
            stale_solver = self._motion
            self._motion = None
            self._readback_cache.clear()
            self._loaded_mesh_validation_cache.clear()
            self._motion_world_key = None
            self._motion_collision_cache = None
            self._motion_native_mesh_signatures = None
            self._motion_native_mesh_scene_sha256 = None
            _release_solver(stale_solver)
        if self._motion is None:
            native_world = materialized.native_world
            collision_cache = _collision_cache_for(
                self._resident_collision_cache,
                materialized,
            )
            planner_cls = bindings.motion_planner_cls
            planner_config_cls = bindings.motion_planner_config_cls
            if callable(planner_cls) and planner_config_cls is not None:
                create = getattr(planner_config_cls, "create", None)
                if not callable(create) or not callable(bindings.device_config_cls):
                    raise ConfigurationError("cuRobo v2 MotionPlanner bindings are incomplete")
                planner_options: dict[str, object] = {}
                for name in (
                    "trajopt_finetune_attempts", "trajopt_optimizer_configs",
                    "position_tolerance", "orientation_tolerance",
                ):
                    value = getattr(self.config, name)
                    if value is None:
                        continue
                    try:
                        parameter = inspect.signature(create).parameters.get(name)
                    except (TypeError, ValueError) as error:
                        raise ConfigurationError(
                            f"{name} requires an inspectable cuRobo MotionPlannerCfg.create API"
                        ) from error
                    if parameter is None or parameter.kind not in (
                        inspect.Parameter.POSITIONAL_OR_KEYWORD, inspect.Parameter.KEYWORD_ONLY,
                    ):
                        raise ConfigurationError(f"{name} requires cuRobo MotionPlannerCfg.create support")
                    planner_options[name] = list(value) if name == "trajopt_optimizer_configs" else value
                planner_config = create(
                    robot=self._native_robot_input(bindings, native_robot),
                    device_cfg=bindings.device_config_cls(device=_native_device_name(self.config.device)),
                    self_collision_check=True,
                    num_ik_seeds=self.config.ik_num_seeds,
                    max_goalset=self.config.max_goalset,
                    interpolation_dt=self.config.interpolation_dt,
                    num_trajopt_seeds=max(1, min(4, self.config.ik_num_seeds)),
                    use_cuda_graph=self.config.use_cuda_graph,
                    random_seed=self.config.seed,
                    optimizer_collision_activation_distance=(self.config.collision_activation_distance),
                    collision_cache=collision_cache,
                    **planner_options,
                )
                planner_config = trajectory_time_config(planner_config, self.config.maximum_trajectory_dt)
                solver = planner_cls(planner_config)
                if self._fixed_model:
                    native_locks = native_robot["robot_cfg"]["kinematics"].get("lock_joints", {})
                    expected = tuple(name for name in self.joint_names if name not in native_locks)
                    actual = tuple(solver.kinematics.joint_names)
                    if len(actual) != len(set(actual)) or set(actual) != set(expected):
                        failure = ConfigurationError(
                            "native motion coordinates differ from the captured active set: "
                            f"expected={expected!r}; actual={actual!r}"
                        )
                        _release_solver_after_failure(solver, failure)
                        raise failure
                try:
                    # Warmup uses synthetic goals, not this scene's task goals.
                    # Allocate its kernels at the required capacity before real
                    # obstacles can make that initialization query infeasible.
                    if (self.config.warmup or self._prepare_requested) and not self._motion_warmup_completed:
                        self._warmup_motion(solver)
                    if world is not None:
                        solver.update_world(native_world)
                        self._attest_loaded_world(
                            "motion",
                            bindings,
                            solver,
                            materialized,
                        )
                except BaseException as failure:
                    _release_solver_after_failure(solver, failure)
                    raise
                self._motion = solver
                self._motion_model_key = self._motion_robot_key(native_robot, self._profile_locked_joints)
                self._apply_runtime_limits()
                self._motion_collision_cache = collision_cache
                self._motion_native_mesh_signatures = dict(materialized.native_mesh_signatures)
                self._motion_native_mesh_scene_sha256 = materialized.native_mesh_scene_sha256
                self._motion_world_key = self._world_key(
                    world,
                    robot_root,
                    policy,
                    radius_filter_root=radius_filter_root,
                )
                self._remember_motion_materialization(solver, materialized)
                return bindings, solver
            for name in ("trajopt_finetune_attempts", "trajopt_optimizer_configs", "maximum_trajectory_dt",
                         "position_tolerance", "orientation_tolerance"):
                if getattr(self.config, name) is not None:
                    raise ConfigurationError(f"{name} is unsupported by legacy cuRobo MotionGen")
            tensor_args = self._tensor_args(bindings)
            config_cls = bindings.motion_gen_config_cls
            solver_cls = bindings.motion_gen_cls
            if config_cls is None or solver_cls is None:
                raise ConfigurationError("cuRobo motion bindings are incomplete")
            config = config_cls.load_from_robot_config(
                self._solver_robot_config,
                native_world,
                self_collision_check=True,
                self_collision_opt=True,
                interpolation_dt=self.config.interpolation_dt,
                collision_checker_type=bindings.collision_checker_mesh,
                collision_activation_distance=self.config.collision_activation_distance,
                use_cuda_graph=self.config.use_cuda_graph,
                collision_cache=collision_cache,
                ik_seed=self.config.seed,
                graph_seed=self.config.seed,
                **({"tensor_args": tensor_args} if tensor_args is not None else {}),
            )
            solver = solver_cls(config)
            try:
                if (self.config.warmup or self._prepare_requested) and not self._motion_warmup_completed:
                    self._warmup_motion(solver)
            except BaseException as failure:
                _release_solver_after_failure(solver, failure)
                raise
            self._motion = solver
            self._motion_collision_cache = collision_cache
            self._motion_native_mesh_signatures = dict(materialized.native_mesh_signatures)
            self._motion_native_mesh_scene_sha256 = materialized.native_mesh_scene_sha256
            self._motion_world_key = self._world_key(
                world,
                robot_root,
                policy,
                radius_filter_root=radius_filter_root,
            )
            self._remember_motion_materialization(solver, materialized)
        else:
            try:
                self._sync_world(
                    "motion",
                    bindings,
                    self._motion,
                    world,
                    robot_root,
                    policy,
                    radius_filter_root=radius_filter_root,
                    materialized=materialized,
                )
            except BaseException as failure:
                failed_solver = self._motion
                if self._profiles:
                    self._resident_failed = True
                self._motion = None
                self._readback_cache.clear()
                self._loaded_mesh_validation_cache.clear()
                self._motion_world_key = None
                self._motion_collision_cache = None
                self._motion_native_mesh_signatures = None
                self._motion_native_mesh_scene_sha256 = None
                _release_solver_after_failure(failed_solver, failure)
                raise
            if self._motion_native_mesh_signatures is None:
                self._motion_native_mesh_signatures = {}
            if bindings.scene_cls is not None:
                self._motion_native_mesh_signatures = dict(materialized.native_mesh_signatures)
            else:
                self._motion_native_mesh_signatures.update(materialized.native_mesh_signatures)
            self._motion_native_mesh_scene_sha256 = materialized.native_mesh_scene_sha256
        return bindings, self._motion

    def _ensure_ik(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy,
        *,
        radius_filter_root: RobotRootState | None = None,
    ) -> tuple[CuroboBindings, Any]:
        self._assert_open()
        if self._ik is None:
            bindings = self._ik_bindings_loader()
            self._ik_bindings = bindings
            native_world = self._world(
                bindings,
                world,
                robot_root,
                policy,
                radius_filter_root=radius_filter_root,
            )
            tensor_args = self._tensor_args(bindings)
            config_cls = bindings.ik_solver_config_cls
            solver_cls = bindings.ik_solver_cls
            if config_cls is None or solver_cls is None:
                raise ConfigurationError("cuRobo IK bindings are incomplete")
            config = config_cls.load_from_robot_config(
                self._solver_robot_config,
                native_world,
                self_collision_check=True,
                self_collision_opt=True,
                collision_checker_type=bindings.collision_checker_mesh,
                collision_activation_distance=self.config.collision_activation_distance,
                use_cuda_graph=False,
                num_seeds=self.config.ik_num_seeds,
                collision_cache=dict(self.config.collision_cache),
                seed=self.config.seed,
                **({"tensor_args": tensor_args} if tensor_args is not None else {}),
            )
            self._ik = solver_cls(config)
            self._ik_world_key = self._world_key(
                world,
                robot_root,
                policy,
                radius_filter_root=radius_filter_root,
            )
        else:
            cached_bindings = self._ik_bindings
            if cached_bindings is None:
                raise ConfigurationError("cuRobo IK bindings were lost")
            bindings = cached_bindings
            self._sync_world(
                "ik",
                bindings,
                self._ik,
                world,
                robot_root,
                policy,
                radius_filter_root=radius_filter_root,
            )
        return bindings, self._ik

    def _ensure_mpc(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy,
        *,
        radius_filter_root: RobotRootState | None = None,
    ) -> tuple[CuroboBindings, Any]:
        self._assert_open()
        if self._mpc is None:
            bindings = self._mpc_bindings_loader()
            self._mpc_bindings = bindings
            native_world = self._world(
                bindings,
                world,
                robot_root,
                policy,
                radius_filter_root=radius_filter_root,
            )
            tensor_args = self._tensor_args(bindings)
            config_cls = bindings.mpc_solver_config_cls
            solver_cls = bindings.mpc_solver_cls
            if config_cls is None or solver_cls is None:
                raise ConfigurationError("cuRobo MPC bindings are incomplete")
            if bindings.scene_cls is not None:
                if self.config.mpc_use_mppi or not self.config.mpc_use_lbfgs or self.config.mpc_step_max_attempts != 2:
                    raise ConfigurationError("cuRobo V2 MPC requires L-BFGS and does not accept V1 retry overrides")
                materialized = self._materialized_world(
                    bindings, world, robot_root, policy, radius_filter_root=radius_filter_root,
                )
                config = config_cls.create(
                    robot=self._native_robot_input(bindings),
                    scene_model=materialized.native_world,
                    device_cfg=bindings.device_config_cls(device=_native_device_name(self.config.device)),
                    optimization_dt=self.config.interpolation_dt,
                    interpolation_steps=4,
                    self_collision_check=True,
                    use_cuda_graph=self.config.use_cuda_graph,
                    random_seed=self.config.seed,
                    optimizer_collision_activation_distance=self.config.mpc_collision_activation_distance,
                    collision_cache=_collision_cache_for(self.config.collision_cache, materialized),
                )
                solver = solver_cls(config)
                try:
                    solver.scene_collision_checker.load_collision_model(materialized.native_world)
                    self._attest_loaded_world("mpc", bindings, solver, materialized)
                except BaseException as failure:
                    _release_solver_after_failure(solver, failure)
                    raise
                self._mpc = solver
                self._mpc_world_key = self._world_key(
                    world, robot_root, policy, radius_filter_root=radius_filter_root,
                )
                return bindings, solver
            config = config_cls.load_from_robot_config(
                self._solver_robot_config,
                native_world,
                use_mppi=self.config.mpc_use_mppi,
                use_lbfgs=self.config.mpc_use_lbfgs,
                use_cuda_graph=False,
                self_collision_check=True,
                collision_checker_type=bindings.collision_checker_mesh,
                collision_activation_distance=(self.config.mpc_collision_activation_distance),
                step_dt=self.config.interpolation_dt,
                **({"tensor_args": tensor_args} if tensor_args is not None else {}),
            )
            self._mpc = solver_cls(config)
            self._mpc_world_key = self._world_key(
                world,
                robot_root,
                policy,
                radius_filter_root=radius_filter_root,
            )
        else:
            cached_bindings = self._mpc_bindings
            if cached_bindings is None:
                raise ConfigurationError("cuRobo MPC bindings were lost")
            bindings = cached_bindings
            self._sync_world(
                "mpc",
                bindings,
                self._mpc,
                world,
                robot_root,
                policy,
                radius_filter_root=radius_filter_root,
            )
        return bindings, self._mpc

    def _tensor_args(self, bindings: CuroboBindings) -> Any | None:
        if bindings.tensor_device_cls is None:
            return None
        return bindings.tensor_device_cls(device=_native_device_name(self.config.device))

    def _sync_world(
        self,
        kind: str,
        bindings: CuroboBindings,
        solver: Any,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy,
        *,
        radius_filter_root: RobotRootState | None = None,
        materialized: CuroboWorldMaterialization | None = None,
    ) -> None:
        key_name = f"_{kind}_world_key"
        key = self._world_key(
            world,
            robot_root,
            policy,
            radius_filter_root=radius_filter_root,
        )
        if getattr(self, key_name) == key:
            return
        if materialized is None:
            materialized = self._materialized_world(
                bindings, world, robot_root, policy, radius_filter_root=radius_filter_root,
            )
        if kind == "motion" and self._update_motion_poses(bindings, solver, materialized, key):
            self._attest_loaded_world(kind, bindings, solver, materialized)
            setattr(self, key_name, key)
            self._remember_motion_materialization(solver, materialized)
            return
        update = getattr(solver, "update_world", None)
        if kind == "mpc" and bindings.scene_cls is not None:
            update = solver.scene_collision_checker.load_collision_model
        if not callable(update):
            raise RuntimeError(f"cuRobo {kind} solver cannot update its world")
        clear = getattr(solver, "clear_world_cache", None)
        if not callable(clear):
            clear = getattr(solver, "clear_scene_cache", None)
        if not callable(clear):
            checker = getattr(solver, "world_coll_checker", None)
            clear = getattr(checker, "clear_cache", None)
        if kind == "mpc" and bindings.scene_cls is not None:
            clear = solver.scene_collision_checker.clear_cache
        if callable(clear):
            clear()
        update(materialized.native_world)
        self._attest_loaded_world(kind, bindings, solver, materialized)
        setattr(self, key_name, key)
        if kind == "motion":
            self._remember_motion_materialization(solver, materialized)

    def _remember_motion_materialization(self, solver: Any, materialized: CuroboWorldMaterialization) -> None:
        size = 2048 * len(materialized.geometries) + 512 * sum(
            len(item.vertices_geometry_m) + len(item.triangles) for item in materialized.geometries
        )
        self._motion_pose_materialization = (
            (id(solver), materialized)
            if size <= 256 * 1024 * 1024 else None
        )

    def _update_motion_poses(
        self, bindings: CuroboBindings, solver: Any, materialized: CuroboWorldMaterialization, key: tuple[Any, ...],
    ) -> bool:
        """Apply only changed v2 obstacles, preserving unmentioned native shapes.

        No error fallback: partial native updates poison the solver through the
        caller's existing failure cleanup. Mission still reads loaded alignment
        facts before planning and preserves its authority handoff checks.
        """

        previous = self._motion_pose_materialization
        loaded_key = self._motion_world_key
        checker = getattr(solver, "scene_collision_checker", None)
        if bindings.scene_cls is None:
            return False
        update_poses = getattr(checker, "update_obstacle_poses", None)
        if not callable(update_poses):
            raise ConfigurationError("cuRobo v2 world updates require SceneCollision.update_obstacle_poses")
        if (
            previous is None or previous[0] != id(solver) or loaded_key is None
            or len(loaded_key) != len(key)
        ):
            return False
        old = previous[1]
        before = {item.collision_id: item for item in old.geometries}
        after = {item.collision_id: item for item in materialized.geometries}
        if set(before) != set(old.obstacle_ids) or set(after) != set(materialized.obstacle_ids):
            return False
        common = before.keys() & after.keys()
        old_signatures = dict(old.native_mesh_signatures)
        new_signatures = dict(materialized.native_mesh_signatures)
        old_files, new_files = dict(loaded_key[2]), dict(key[2])
        replaced = set()
        for name in common:
            shape = after[name].geometry
            if (
                before[name].geometry != shape
                or old_signatures.get(name) != new_signatures.get(name)
                or (isinstance(shape, TriangleMesh)
                    and old_files.get(shape.file_path) != new_files.get(shape.file_path))
            ):
                replaced.add(name)
        upserted = (after.keys() - before.keys()) | replaced
        removed = before.keys() - after.keys()
        update_objects = getattr(checker, "apply_obstacle_updates", None)
        if (upserted or removed) and not callable(update_objects):
            return False
        graph = getattr(solver, "graph_planner", None)
        reset_graph = getattr(graph, "reset_buffer", None)
        if graph is not None and not callable(reset_graph):
            return False
        changed = tuple(sorted(name for name in common - replaced if (
            before[name].robot_root_from_geometry != after[name].robot_root_from_geometry
        )))
        if upserted or removed:
            assert callable(update_objects)
            native = materialized.native_world
            objects = {item.name: item for item in (*(native.mesh or []), *(native.cuboid or []))}
            update_objects([objects[name] for name in sorted(upserted)], sorted(removed), env_idx=0)
        if changed:
            poses = tuple(after[name].robot_root_from_geometry for name in changed)
            native_poses = bindings.pose_cls(
                position=bindings.torch.as_tensor(
                    tuple(pose.position for pose in poses), device=self.config.device, dtype=bindings.torch.float32,
                ),
                quaternion=bindings.torch.as_tensor(
                    tuple(pose.quaternion for pose in poses), device=self.config.device, dtype=bindings.torch.float32,
                ),
            )
            update_poses(changed, native_poses, env_idx=0)
        if (changed or upserted or removed) and callable(reset_graph):
            reset_graph()
        return True

    def _joint_state(
        self,
        state: JointState,
        bindings: CuroboBindings,
        *,
        realtime: bool = False,
        expected_names: tuple[str, ...] | None = None,
    ) -> Any:
        torch = bindings.torch
        names = expected_names or self.plannable_joint_names
        positions = dict(zip(state.joint_names, state.position, strict=True))
        locks = self.locked_joints
        if self._profiles:
            if not self._profile_locks_ready:
                raise ConfigurationError("captured locks must be bound after selecting a cuRobo profile")
            if any(name in positions and abs(positions[name] - value) > _NATIVE_TRAJECTORY_PROJECTION_TOLERANCE
                   for name, value in locks.items()):
                raise ValueError("joint state conflicts with the selected profile's held coordinates")
        positions.update({name: value for name, value in locks.items() if name not in positions})
        missing = set(names) - positions.keys()
        if missing:
            raise ValueError(f"joint state is missing native coordinates: {sorted(missing)}")
        ordered = tuple(positions[name] for name in names) if names else state.position
        position = torch.as_tensor(ordered, device=self.config.device, dtype=torch.float32).unsqueeze(0)
        if realtime:
            velocity = (
                torch.zeros_like(position)
                if state.velocity is None
                else torch.as_tensor(
                    [dict(zip(state.joint_names, state.velocity, strict=True)).get(name, 0.0) for name in names],
                    device=self.config.device, dtype=torch.float32,
                ).unsqueeze(0)
            )
            result = bindings.joint_state_cls(
                position=position,
                velocity=velocity,
                acceleration=torch.zeros_like(position),
                jerk=torch.zeros_like(position),
                joint_names=list(names or state.joint_names),
            )
        else:
            result = bindings.joint_state_cls.from_position(
                position=position,
                joint_names=list(names or state.joint_names),
            )
        reorder = getattr(result, "get_ordered_joint_state", None)
        if not callable(reorder):
            reorder = getattr(result, "reorder", None)
        return reorder(list(names)) if callable(reorder) and names else result

    def _pose(
        self,
        goals: tuple[Pose | EndEffectorGoal, ...],
        bindings: CuroboBindings,
        robot_root: RobotRootState,
        *,
        goalset: bool,
    ) -> Any:
        if any(isinstance(goal, EndEffectorGoal) for goal in goals):
            raise ConfigurationError("named EE goals require the cuRobo v2 fixed model path")
        goals = cast(tuple[Pose, ...], goals)
        torch = bindings.torch
        relative_goals = tuple(self._world_pose_in_robot_frame(goal, robot_root) for goal in goals)
        if goalset:
            position = torch.as_tensor(
                [goal.position for goal in relative_goals],
                device=self.config.device,
                dtype=torch.float32,
            ).unsqueeze(0)
            quaternion = torch.as_tensor(
                [goal.quaternion for goal in relative_goals],
                device=self.config.device,
                dtype=torch.float32,
            ).unsqueeze(0)
        else:
            position = torch.as_tensor(
                relative_goals[0].position,
                device=self.config.device,
                dtype=torch.float32,
            )
            quaternion = torch.as_tensor(
                relative_goals[0].quaternion,
                device=self.config.device,
                dtype=torch.float32,
            )
        return bindings.pose_cls(position=position, quaternion=quaternion)

    def _batch_pose(
        self,
        goals: tuple[Pose | EndEffectorGoal, ...],
        bindings: CuroboBindings,
        robot_root: RobotRootState,
    ) -> Any:
        if any(isinstance(goal, EndEffectorGoal) for goal in goals):
            raise ConfigurationError("named EE goals require the cuRobo v2 fixed model path")
        goals = cast(tuple[Pose, ...], goals)
        torch = bindings.torch
        relative_goals = tuple(self._world_pose_in_robot_frame(goal, robot_root) for goal in goals)
        return bindings.pose_cls(
            position=torch.as_tensor(
                [goal.position for goal in relative_goals],
                device=self.config.device,
                dtype=torch.float32,
            ),
            quaternion=torch.as_tensor(
                [goal.quaternion for goal in relative_goals],
                device=self.config.device,
                dtype=torch.float32,
            ),
        )

    def _goal_tool_pose(
        self,
        goals: tuple[Pose | EndEffectorGoal, ...],
        bindings: CuroboBindings,
        robot_root: RobotRootState,
        tool_frames: tuple[str, ...],
    ) -> object:
        ordered_tool_frames = tool_frames
        tools = self.tool_frames
        default = self._profile_ee or (tools[0] if len(tools) == 1 else None)
        if default is None and any(isinstance(goal, Pose) for goal in goals):
            raise ConfigurationError("unnamed cuRobo goals require exactly one configured tool frame")
        resolved = resolve_pose_goals(goals, default, tools)
        from_poses = getattr(bindings.goal_tool_pose_cls, "from_poses", None)
        if not callable(from_poses):
            raise ConfigurationError("cuRobo v2 GoalToolPose.from_poses is unavailable")
        native_poses = {}
        pose_cache: dict[str, Any] = {}
        for frame in ordered_tool_frames:
            # Disabled slots retain the same shape. Their placeholder pose has
            # no Cartesian cost; collision checks still include those bodies.
            source = frame if frame in resolved[0] else next(iter(resolved[0]))
            if source in pose_cache:
                native_poses[frame] = pose_cache[source]
                continue
            relative = [self._world_pose_in_robot_frame(poses[source], robot_root) for poses in resolved]
            pose_cache[source] = native_poses[frame] = bindings.pose_cls(
                position=bindings.torch.as_tensor([goal.position for goal in relative],
                                                  device=self.config.device, dtype=bindings.torch.float32),
                quaternion=bindings.torch.as_tensor([goal.quaternion for goal in relative],
                                                    device=self.config.device, dtype=bindings.torch.float32),
            )
        if self._profiles or any(isinstance(goal, EndEffectorGoal) for goal in goals):
            from curobo.types import ToolPoseCriteria

            update = getattr(self._motion, "update_tool_pose_criteria", None)
            if not callable(update):
                raise ConfigurationError("named EE goals require native tool-pose criteria updates")
            try:
                update({frame: ToolPoseCriteria() if frame in resolved[0] else ToolPoseCriteria.disabled()
                        for frame in ordered_tool_frames})
            except BaseException:
                self._resident_failed = True
                raise
        return from_poses(
            native_poses,
            ordered_tool_frames=list(ordered_tool_frames),
            num_goalset=len(goals),
        )

    def _pose_goal_index(self, result: Any, goals: tuple[Pose | EndEffectorGoal, ...], tools: tuple[str, ...]) -> int:
        if len(goals) == 1:
            return 0
        default = self._profile_ee or (self.tool_frames[0] if len(self.tool_frames) == 1 else None)
        active = resolve_pose_goals(goals, default, self.tool_frames)[0]
        indices = _tolist(getattr(result, "goalset_index", None))
        while isinstance(indices, list) and indices and isinstance(indices[0], list):
            indices = indices[0]
        if not isinstance(indices, list) or len(indices) != len(tools):
            raise RuntimeError("native cuRobo omitted per-tool goalset indices")
        selected = {int(indices[tools.index(frame)]) for frame in active}
        if len(selected) != 1 or not 0 <= next(iter(selected)) < len(goals):
            raise RuntimeError("native cuRobo returned inconsistent goalset indices")
        return next(iter(selected))

    def _solve_profile_ik(self, request: IkRequest) -> IkResult:
        # The standalone multi-tool API defines alternatives as complete bundles.
        # Native cuRobo goalsets select independently per tool. Preserve that API's
        # existing ordered bundle search; Mission PoseMotion has one explicit EE
        # and sends its whole candidate set to one native goalset call below.
        if len(request.goals) > 1 and isinstance(request.goals[0], EndEffectorGoal) and len(request.goals[0].poses) > 1:
            resolve_pose_goals(request.goals, self._profile_ee, self.tool_frames)
            for index, goal in enumerate(request.goals):
                outcome = self._solve_profile_ik(replace(request, goals=(goal,)))
                if outcome.solution is not None:
                    return replace(outcome, solution=replace(outcome.solution, goal_index=index))
            return outcome
        self._reject_attachment_outside_motion_planner("inverse kinematics")
        root = self._request_root(request.current_state, request.robot_root)
        bindings, planner = self._ensure_motion(
            self._source_world, root, request.collision_policy,
            radius_filter_root=self._world_filter_root(self._source_world, root),
        )
        current = self._joint_state(request.current_state, bindings, expected_names=tuple(planner.joint_names))
        seed = None
        if request.retract_position is not None:
            seed_state = replace(request.current_state, position=request.retract_position)
            native_seed = self._joint_state(seed_state, bindings, expected_names=tuple(planner.joint_names))
            seed = native_seed.position.unsqueeze(1)
        started = time.perf_counter()
        result = planner.ik_solver.solve_pose(
            self._goal_tool_pose(request.goals, bindings, root, tuple(planner.tool_frames)),
            current_state=current, seed_config=seed,
        )
        status = _status_from_result(result)
        if status is not PlanStatus.SUCCESS:
            return IkResult(status, solve_time_s=time.perf_counter() - started)
        joint_state = self._complete_motion_state(result.js_solution)
        row = _vector(joint_state.position, len(joint_state.joint_names))
        values = dict(zip(joint_state.joint_names, row, strict=True))
        if any(name in values and abs(values[name] - value) > _NATIVE_TRAJECTORY_PROJECTION_TOLERANCE
               for name, value in self.locked_joints.items()):
            raise ConfigurationError("native IK violated a held coordinate")
        return IkResult(
            status,
            solution=IkSolution(
                self.joint_names,
                tuple(values[name] for name in self.joint_names),
                position_error=_float_or_none(getattr(result, "position_error", None)),
                rotation_error=_float_or_none(getattr(result, "rotation_error", None)),
                goal_index=self._pose_goal_index(result, request.goals, tuple(planner.kinematics.tool_frames)),
            ),
            solve_time_s=time.perf_counter() - started,
        )

    def solve_ik(self, request: IkRequest) -> IkResult:
        with self._lock:
            if self._profiles or any(isinstance(goal, EndEffectorGoal) for goal in request.goals):
                return self._solve_profile_ik(request)
            self._reject_attachment_outside_motion_planner("inverse kinematics")
            robot_root = self._request_root(request.current_state, request.robot_root)
            world = self._source_world
            radius_filter_root = self._world_filter_root(world, robot_root)
            bindings, solver = self._ensure_ik(
                world,
                robot_root,
                request.collision_policy,
                radius_filter_root=radius_filter_root,
            )
            retract = None
            if request.retract_position is not None:
                retract = bindings.torch.as_tensor(
                    request.retract_position,
                    device=self.config.device,
                    dtype=bindings.torch.float32,
                ).unsqueeze(0)
            started = time.perf_counter()
            result = solver.solve_single(
                goal_pose=self._pose(
                    request.goals,
                    bindings,
                    robot_root,
                    goalset=len(request.goals) > 1,
                ),
                seed_config=None,
                retract_config=retract,
            )
            elapsed = time.perf_counter() - started
            status = _status_from_result(result)
            if status is not PlanStatus.SUCCESS:
                return IkResult(
                    status=status,
                    solve_time_s=elapsed,
                    diagnostics={"backend_status": str(getattr(result, "status", ""))},
                )
            joint_names = tuple(str(name) for name in result.js_solution.joint_names)
            solution = IkSolution(
                joint_names=joint_names,
                position=_vector(result.js_solution.position[0], len(joint_names)),
                position_error=_float_or_none(getattr(result, "position_error", None)),
                rotation_error=_float_or_none(getattr(result, "rotation_error", None)),
                goal_index=_int_or_none(getattr(result, "goalset_index", None)),
            )
            return IkResult(
                status=status,
                solution=solution,
                solve_time_s=_float_or_none(getattr(result, "solve_time", None)) or elapsed,
            )

    def solve_batch_ik(self, request: BatchIkRequest) -> BatchIkResult:
        with self._lock:
            if self._profiles or any(isinstance(goal, EndEffectorGoal) for goal in request.goals):
                profile_results = []
                for index, goal in enumerate(request.goals):
                    profile_result = self._solve_profile_ik(IkRequest(
                        (goal,), request.current_state, request.retract_position,
                        request.collision_policy, request.robot_root,
                    ))
                    if profile_result.solution is not None:
                        profile_result = replace(profile_result, solution=replace(
                            profile_result.solution, goal_index=index,
                        ))
                    profile_results.append(profile_result)
                return BatchIkResult(tuple(profile_results))
            self._reject_attachment_outside_motion_planner("batch inverse kinematics")
            robot_root = self._request_root(request.current_state, request.robot_root)
            world = self._source_world
            radius_filter_root = self._world_filter_root(world, robot_root)
            bindings, solver = self._ensure_ik(
                world,
                robot_root,
                request.collision_policy,
                radius_filter_root=radius_filter_root,
            )
            retract = None
            if request.retract_position is not None:
                retract = (
                    bindings.torch.as_tensor(
                        request.retract_position,
                        device=self.config.device,
                        dtype=bindings.torch.float32,
                    )
                    .unsqueeze(0)
                    .expand(len(request.goals), -1)
                    .contiguous()
                )
            result = solver.solve_batch(
                goal_pose=self._batch_pose(request.goals, bindings, robot_root),
                seed_config=None,
                retract_config=retract,
            )
            successes = _tolist(result.success)
            positions = _tolist(result.js_solution.position)
            position_errors = _tolist(getattr(result, "position_error", None))
            rotation_errors = _tolist(getattr(result, "rotation_error", None))
            joint_names = tuple(str(name) for name in result.js_solution.joint_names)
            results = []
            for index in range(len(request.goals)):
                success = _any_truthy(successes[index])
                solution = None
                if success:
                    solution = IkSolution(
                        joint_names=joint_names,
                        position=tuple(float(value) for value in positions[index]),
                        position_error=_indexed_float(position_errors, index),
                        rotation_error=_indexed_float(rotation_errors, index),
                        goal_index=index,
                    )
                results.append(
                    IkResult(
                        status=PlanStatus.SUCCESS if success else PlanStatus.INFEASIBLE,
                        solution=solution,
                        solve_time_s=_float_or_none(getattr(result, "solve_time", None)),
                    )
                )
            return BatchIkResult(tuple(results))

    def solve_fk(self, request: FkRequest) -> FkResult:
        with self._lock:
            robot_root = self._request_root(request.state, request.robot_root)
            if self._legacy_ik_injected and self._ik is None:
                self._ensure_ik(
                    self._source_world,
                    robot_root,
                    CollisionPolicy(),
                    radius_filter_root=self._world_filter_root(
                        self._source_world,
                        robot_root,
                    ),
                )
            if self._ik is not None and callable(getattr(self._ik, "fk", None)):
                return self._solve_legacy_fk(request, robot_root)
            _, native_model, result, native_state = self._compute_native_kinematics(request.state)
            tool_poses = getattr(result, "tool_poses", None)
            tool_frames = tuple(str(name) for name in getattr(result, "tool_frames", ()))
            if tool_poses is None or not tool_frames:
                raise RuntimeError("cuRobo v2 FK returned no tool poses")
            ee_name = self._profile_ee or str(getattr(native_model, "tool_frames", tool_frames)[0])
            if self._fixed_model:
                ee_name = self.tool_frames[0]
            ee_pose = tool_poses.get_link_pose(ee_name)
            ee = self._robot_pose_in_world(
                _vector(ee_pose.position, 3),
                _vector(ee_pose.quaternion, 4),
                robot_root,
            )
            selected = tool_frames if not request.link_names else request.link_names
            get_link_poses = getattr(native_model, "get_link_poses", None)
            if not callable(get_link_poses):
                raise ConfigurationError("cuRobo v2 Kinematics.get_link_poses is unavailable")
            native_position = getattr(native_state, "position", None)
            if native_position is None:
                raise ConfigurationError("cuRobo v2 JointState returned no position tensor")
            selected_poses = get_link_poses(
                native_position,
                list(selected),
            )
            links = {}
            for index, name in enumerate(selected):
                links[name] = self._robot_pose_in_world(
                    _vector(selected_poses.position[:, index, :], 3),
                    _vector(selected_poses.quaternion[:, index, :], 4),
                    robot_root,
                )
            return FkResult(end_effector_pose=ee, link_poses=links)

    def compute_collision_spheres(
        self,
        request: FkRequest,
    ) -> tuple[RobotCollisionSphere, ...]:
        """Compute valid robot spheres in the request's stable world frame."""

        with self._lock:
            robot_root = self._request_root(request.state, request.robot_root)
            _, native_model, result, native_state = self._compute_native_kinematics(request.state)
            values = _tolist(getattr(result, "robot_spheres", None))
            if values is None:
                raise RuntimeError("cuRobo v2 kinematics returned no collision spheres")
            while (
                isinstance(values, list)
                and len(values) == 1
                and values
                and isinstance(values[0], list)
                and values[0]
                and isinstance(values[0][0], list)
            ):
                values = values[0]
            valid_values = [(index, value) for index, value in enumerate(values) if float(value[3]) > 0.0]
            templates = _configured_collision_sphere_templates(self.robot_config)
            if len(templates) != len(valid_values):
                raise ConfigurationError("native cuRobo spheres do not close against authored collision_spheres")
            template_links = tuple(dict.fromkeys(item.link_id for item in templates))
            get_link_poses = getattr(native_model, "get_link_poses", None)
            native_position = getattr(native_state, "position", None)
            if not callable(get_link_poses) or native_position is None:
                raise ConfigurationError("cuRobo v2 cannot map authored collision spheres to links")
            link_poses = get_link_poses(native_position, list(template_links))
            world_link_poses = {
                link_id: self._robot_pose_in_world(
                    _vector(link_poses.position[:, index, :], 3),
                    _vector(link_poses.quaternion[:, index, :], 4),
                    robot_root,
                )
                for index, link_id in enumerate(template_links)
            }
            expected_centers = {
                template.sphere_id: world_link_poses[template.link_id]
                .compose(Transform(template.center_link_m))
                .position
                for template in templates
            }
            params = cast(Any, native_model).config.kinematics_config
            link_indices = {
                link_id: _tolist(params.get_sphere_index_from_link_name(link_id))
                for link_id in template_links
            }
            unmatched = dict(valid_values)
            spheres: list[RobotCollisionSphere] = []
            for template in templates:
                local_index = int(template.sphere_id.rsplit("_", 1)[1])
                indices = link_indices[template.link_id]
                if indices is None or local_index >= len(indices):
                    raise ConfigurationError("native cuRobo sphere indices do not cover authored spheres")
                value = unmatched.pop(int(indices[local_index]), None)
                if value is None:
                    raise ConfigurationError("native cuRobo sphere index is missing, disabled, or duplicated")
                center_x, center_y, center_z, radius = (float(component) for component in value)
                center = robot_root.pose.compose(Transform((center_x, center_y, center_z))).position
                if not (
                    abs(template.radius_m - radius) <= 1.0e-5
                    and math.dist(expected_centers[template.sphere_id], center) <= 1.0e-5
                ):
                    raise ConfigurationError(
                        f"native cuRobo sphere differs from authored sphere {template.sphere_id}: "
                        f"center={center}, radius={radius}, "
                        f"expected_center={expected_centers[template.sphere_id]}, "
                        f"expected_radius={template.radius_m}"
                    )
                spheres.append(
                    RobotCollisionSphere(
                        sphere_id=template.sphere_id,
                        link_id=template.link_id,
                        frame_id=robot_root.frame_id,
                        center=center,
                        radius=radius,
                    )
                )
            if unmatched:
                raise ConfigurationError("authored collision spheres were not produced by native cuRobo")
            return tuple(sorted(spheres, key=lambda item: item.sphere_id))

    def _compute_native_kinematics(
        self,
        state: JointState,
    ) -> tuple[CuroboBindings, object, object, object]:
        bindings, native_model = self._ensure_native_model()
        positions = dict(zip(state.joint_names, state.position, strict=True))
        if self._profiles:
            if not self._profile_locks_ready:
                raise ConfigurationError("captured locks must be bound after selecting a cuRobo profile")
            if any(name in positions and abs(positions[name] - value) > _NATIVE_TRAJECTORY_PROJECTION_TOLERANCE
                   for name, value in self.locked_joints.items()):
                raise ValueError("FK state conflicts with the selected profile's held coordinates")
        positions.update({name: value for name, value in self.locked_joints.items() if name not in positions})
        expected = tuple(str(name) for name in getattr(native_model, "joint_names", ()))
        if not expected:
            raise ConfigurationError("cuRobo v2 Kinematics reported no active joints")
        missing = [name for name in expected if name not in positions]
        if missing:
            raise ValueError(f"FK state is missing joints: {missing}")
        tensor = bindings.torch.as_tensor(
            [positions[name] for name in expected],
            device=self.config.device,
            dtype=bindings.torch.float32,
        ).unsqueeze(0)
        from_position = getattr(bindings.joint_state_cls, "from_position", None)
        if not callable(from_position):
            raise ConfigurationError("cuRobo v2 JointState.from_position is unavailable")
        native_state = from_position(tensor, joint_names=list(expected))
        compute_kinematics = getattr(native_model, "compute_kinematics", None)
        if not callable(compute_kinematics):
            raise ConfigurationError("cuRobo v2 Kinematics.compute_kinematics is unavailable")
        return (
            bindings,
            native_model,
            compute_kinematics(native_state),
            native_state,
        )

    def _capture_alignment_facts(
        self,
        request: FkRequest,
        simulation: SimulationAlignmentFacts,
        source: RobotAlignmentSource,
    ) -> CuroboAlignmentFacts:
        context = self._arm_planning_context
        if context is None:
            raise ConfigurationError("cuRobo alignment facts require an applied ArmPlanningContext")
        if not isinstance(simulation, SimulationAlignmentFacts):
            raise TypeError("simulation must be SimulationAlignmentFacts")
        expected_identity = AlignmentIdentity(
            context.frame_id.value,
            source.model_sha256,
            source.joint_layout_sha256,
        )
        if simulation.identity != expected_identity:
            raise ConfigurationError("simulation alignment identity differs from the loaded cuRobo model")
        if simulation.sphere_templates != source.sphere_templates:
            raise ConfigurationError("simulation sphere templates differ from the loaded cuRobo model")
        root_world_pose = _alignment_world_pose(context.robot_root.pose)
        if not _same_world_pose(
            simulation.solver_root_world_pose,
            root_world_pose,
        ):
            raise ConfigurationError("simulation solver root differs from the applied arm context")
        if (
            request.state.robot_id != context.robot_id
            or request.state.frame_id != context.frame_id
            or request.state.joint_names != source.joint_ids
        ):
            raise ConfigurationError("FK request robot, frame, or ordered joints differ from alignment facts")
        if request.robot_root is not None and request.robot_root != context.robot_root:
            raise ConfigurationError("FK request root differs from the applied arm context")
        request_joint_state_sha256 = solver_joint_state_sha256(
            request.state.robot_id,
            request.state.joint_names,
            request.state.position,
        )
        if simulation.joint_state_sha256 != request_joint_state_sha256:
            raise ConfigurationError("simulation joint state differs from the FK request")

        authored_links = tuple(fact.link_id for fact in simulation.link_world_poses)
        fk = self.solve_fk(
            FkRequest(
                request.state,
                authored_links,
                context.robot_root,
            )
        )
        if set(fk.link_poses) != set(authored_links):
            raise ConfigurationError("native cuRobo FK did not cover all simulation-authored links")
        link_facts = tuple(
            LinkPoseFact(link_id, _alignment_world_pose(fk.link_poses[link_id])) for link_id in authored_links
        )
        spheres = self.compute_collision_spheres(FkRequest(request.state, robot_root=context.robot_root))

        bindings = self._motion_bindings
        if bindings is None:
            bindings = self._motion_bindings_loader()
            self._motion_bindings = bindings
        if bindings.scene_cls is None:
            raise ConfigurationError("cuRobo alignment facts require the v2 Scene public API")
        flattened_context = flatten_collision_world(context.collision_world)
        moving_object_ids = self._moving_object_ids(
            context.collision_world,
            context.robot_root,
        )
        environment_collisions = tuple(item for item in flattened_context if item.object_id not in moving_object_ids)
        moving_collisions = tuple(item for item in flattened_context if item.object_id in moving_object_ids)
        if {item.collision_id for item in environment_collisions} & {
            item.collision_id for item in moving_collisions
        } or len(environment_collisions) + len(moving_collisions) != len(flattened_context):
            raise ConfigurationError(
                "Mission collision world does not partition cleanly into environment and robot/payload geometry"
            )
        context_obstacle_ids = tuple(sorted(item.collision_id for item in environment_collisions))
        if context_obstacle_ids != simulation.expected_obstacle_ids:
            raise ConfigurationError("captured simulation obstacle IDs differ from the applied arm context")
        radius_filter_root = self._world_filter_root(
            context.collision_world,
            context.robot_root,
        )
        materialized = self._materialized_world(
            bindings,
            context.collision_world,
            context.robot_root,
            request.collision_policy,
            radius_filter_root=radius_filter_root,
            include_geometry_facts=True,
        )
        loaded_bindings, solver = self._ensure_motion(
            context.collision_world,
            context.robot_root,
            request.collision_policy,
            radius_filter_root=radius_filter_root,
            materialized=materialized,
        )
        if loaded_bindings is not bindings:
            raise ConfigurationError("cuRobo motion bindings changed while capturing alignment facts")
        solver_kinematics = getattr(solver, "kinematics", None)
        expected_motion_joints = tuple(
            str(name)
            for name in getattr(
                solver_kinematics,
                "joint_names",
                request.state.joint_names,
            )
        )
        native_state = self._joint_state(
            request.state,
            bindings,
            expected_names=expected_motion_joints,
        )
        attached_spheres = self._sync_motion_attachment(
            bindings,
            solver,
            request.state,
            native_state,
            context.robot_root,
        )
        self._attest_loaded_world("motion", bindings, solver, materialized)
        obstacle_meshes, loaded_pose_attestation = self._loaded_alignment_obstacles(
            bindings,
            solver,
            materialized,
            context.robot_root,
        )
        admitted_ids = tuple(item.geometry_id for item in obstacle_meshes)
        simulation_meshes = {item.geometry_id: item for item in simulation.obstacle_meshes}
        expected_obstacle_ids = set(simulation.expected_obstacle_ids)
        if not set(admitted_ids) <= set(simulation_meshes) or not set(admitted_ids) <= expected_obstacle_ids:
            raise ConfigurationError("materialized cuRobo geometries lack captured simulation mesh facts")
        return CuroboAlignmentFacts(
            identity=expected_identity,
            joint_state_sha256=request_joint_state_sha256,
            solver_root_world_pose=root_world_pose,
            link_world_poses=link_facts,
            collision_spheres=tuple(
                WorldCollisionSphere(
                    item.sphere_id,
                    item.link_id,
                    item.center,
                    item.radius,
                )
                for item in spheres
            ),
            obstacle_meshes=obstacle_meshes,
            admitted_obstacle_ids=admitted_ids,
            excluded_obstacle_ids=tuple(sorted(expected_obstacle_ids - set(admitted_ids))),
            source=CUROBO_LOADED_COLLISION_SOURCE,
            scale_baked=True,
            loaded_pose_attestation=loaded_pose_attestation,
            attached_spheres=attached_spheres,
            attached_payload_spheres=self._payload_attestations if len(self._payload_attestations) > 1 else (),
            compound_payloads=self.config.compound_payloads,
        )

    def _solve_legacy_fk(
        self,
        request: FkRequest,
        robot_root: RobotRootState,
    ) -> FkResult:
        bindings = self._ik_bindings
        solver = self._ik
        if bindings is None or solver is None:
            raise ConfigurationError("cuRobo injected IK bindings were lost")
        positions = dict(zip(request.state.joint_names, request.state.position, strict=True))
        positions.update({name: value for name, value in self.locked_joints.items() if name not in positions})
        expected = tuple(str(name) for name in solver.joint_names)
        missing = [name for name in expected if name not in positions]
        if missing:
            raise ValueError(f"FK state is missing joints: {missing}")
        tensor = bindings.torch.as_tensor(
            [positions[name] for name in expected],
            device=self.config.device,
            dtype=bindings.torch.float32,
        )
        result = solver.fk(tensor)
        ee = self._robot_pose_in_world(
            _vector(result.ee_position, 3),
            _vector(result.ee_quaternion, 4),
            robot_root,
        )
        link_names = tuple(str(name) for name in getattr(result, "link_names", ()))
        link_positions = _tolist(getattr(result, "links_position", []))
        link_quaternions = _tolist(getattr(result, "links_quaternion", []))
        while link_positions and len(link_positions) == 1 and isinstance(link_positions[0][0], list):
            link_positions = link_positions[0]
            link_quaternions = link_quaternions[0]
        requested = set(request.link_names)
        links = {
            name: self._robot_pose_in_world(
                tuple(link_positions[index]),
                tuple(link_quaternions[index]),
                robot_root,
            )
            for index, name in enumerate(link_names)
            if not requested or name in requested
        }
        missing_links = sorted(requested - set(links))
        if missing_links:
            raise ValueError(f"cuRobo FK did not return links: {missing_links}")
        return FkResult(end_effector_pose=ee, link_poses=links)

    def _axis_hold_options(
        self, request: PosePlanRequest | JointPlanRequest, bindings: CuroboBindings, solver: Any,
    ) -> dict[str, Any]:
        if request.hold_axis is None:
            return {}
        if bindings.motion_planner_cls is None or bindings.axis_hold_cls is None:
            raise ConfigurationError("hold_axis requires the cuRobo v2 per-motion AxisHold API")
        frames = tuple(str(name) for name in solver.kinematics.tool_frames if name != _ATTACHED_SPHERE_LINK)
        if self._profile_ee is not None:
            frames = (self._profile_ee,)
        if isinstance(request, PosePlanRequest) and any(isinstance(goal, EndEffectorGoal) for goal in request.goals):
            frames = tuple(resolve_pose_goals(request.goals, self._profile_ee, self.tool_frames)[0])
        if request.hold_axis.ee is not None:
            if request.hold_axis.ee not in self.tool_frames:
                raise ConfigurationError("hold_axis EE is outside the fixed robot model")
            frames = (request.hold_axis.ee,)
        if len(frames) != 1:
            raise ConfigurationError("Mission hold_axis requires one explicit cuRobo tool frame")
        return {"hold_axis": {frames[0]: bindings.axis_hold_cls(
            axis=request.hold_axis.axis, tolerance_rad=request.hold_axis.tolerance_rad,
        )}}

    @staticmethod
    def _boundary_options(request: PosePlanRequest | JointPlanRequest, bindings: CuroboBindings) -> dict[str, str]:
        if request.allow_boundary_collision == "none":
            return {}
        if bindings.motion_planner_cls is None or not bindings.boundary_collision_supported:
            raise ConfigurationError("allow_boundary_collision requires the cuRobo per-motion boundary contact API")
        return {"allow_boundary_collision": request.allow_boundary_collision}

    def plan_to_pose(self, request: PosePlanRequest) -> MotionPlanResult:
        with self._lock:
            if (
                len(request.goals) > 1
                and isinstance(request.goals[0], EndEffectorGoal)
                and len(request.goals[0].poses) > 1
            ):
                resolve_pose_goals(request.goals, self._profile_ee, self.tool_frames)
                budget_started = time.perf_counter()
                for index, bundle in enumerate(request.goals):
                    remaining = request.options.timeout_s - (time.perf_counter() - budget_started)
                    if remaining <= 0:
                        return MotionPlanResult(
                            status=PlanStatus.TIMEOUT,
                            planning_time_s=time.perf_counter() - budget_started,
                            diagnostics={"backend_status": "planning_timeout"},
                        )
                    outcome = self.plan_to_pose(replace(
                        request, goals=(bundle,),
                        options=replace(request.options, timeout_s=remaining),
                    ))
                    if outcome.status is PlanStatus.TIMEOUT:
                        return outcome
                    if outcome.status is PlanStatus.SUCCESS:
                        return replace(outcome, selected_goal_index=index)
                return outcome
            robot_root = self._request_root(request.start_state, request.robot_root)
            world = self._source_world
            radius_filter_root = self._world_filter_root(world, robot_root)
            bindings, solver = self._ensure_motion(
                world,
                robot_root,
                request.collision_policy,
                radius_filter_root=radius_filter_root,
            )
            expected = tuple(str(name) for name in solver.kinematics.joint_names)
            start = self._joint_state(request.start_state, bindings, expected_names=expected)
            self._sync_motion_attachment(
                bindings,
                solver,
                request.start_state,
                start,
                robot_root,
            )
            axis_options = self._axis_hold_options(request, bindings, solver)
            boundary_options = self._boundary_options(request, bindings)
            stationary_options = {}
            if request.collision_policy is not None and request.collision_policy.stationary_contact_links:
                if (bindings.motion_planner_cls is None
                        or "stationary_contact_links" not in inspect.signature(solver.plan_pose).parameters):
                    raise ConfigurationError(
                        "stationary_contact_links requires the native CuRobo stationary contact API"
                    )
                stationary_options = {"stationary_contact_links": request.collision_policy.stationary_contact_links}
            options = request.options
            if bindings.motion_planner_cls is not None:
                tool_frames = tuple(str(name) for name in solver.kinematics.tool_frames)
                goal = self._goal_tool_pose(
                    request.goals,
                    bindings,
                    robot_root,
                    tool_frames,
                )
                started = time.perf_counter()
                try:
                    result = solver.plan_pose(
                        goal_tool_poses=goal,
                        current_state=start,
                        max_attempts=options.max_attempts,
                        timeout_s=options.timeout_s,
                        enable_graph_attempt=options.graph_attempt,
                        **axis_options,
                        **boundary_options,
                        **stationary_options,
                    )
                except TimeoutError as error:
                    return MotionPlanResult(
                        status=PlanStatus.TIMEOUT,
                        planning_time_s=time.perf_counter() - started,
                        diagnostics={"backend_status": "planning_timeout", "reason": str(error)},
                    )
                elapsed = time.perf_counter() - started
                outcome = self._motion_result(request.start_state, result, elapsed)
                if outcome.status is PlanStatus.SUCCESS and (
                    len(request.goals) > 1 or isinstance(request.goals[0], EndEffectorGoal)
                ):
                    return replace(
                        outcome, selected_goal_index=self._pose_goal_index(result, request.goals, tool_frames)
                    )
                return outcome
            goalset = len(request.goals) > 1
            goal = self._pose(request.goals, bindings, robot_root, goalset=goalset)
            plan_config_cls = bindings.motion_plan_config_cls
            if plan_config_cls is None:
                raise ConfigurationError("cuRobo motion-plan bindings are incomplete")
            plan_config = plan_config_cls(
                max_attempts=options.max_attempts,
                timeout=options.timeout_s,
                enable_graph=options.enable_graph,
                enable_graph_attempt=options.graph_attempt,
                finetune_dt_scale=options.finetune_dt_scale,
                check_start_validity=options.check_start_validity,
            )
            started = time.perf_counter()
            result = (
                solver.plan_goalset(start, goal, plan_config)
                if goalset
                else solver.plan_single(start, goal, plan_config)
            )
            elapsed = time.perf_counter() - started
            return self._motion_result(request.start_state, result, elapsed)

    def _posture_complete_joint_space(self, request: JointPlanRequest) -> bool:
        """Select the original parameterization when projection removes every target."""
        if not self._fixed_model or request.posture is None:
            return False
        names = self.joint_names
        free, held = request.posture.free_joints, request.posture.held_joints
        # Validate complete public names before removing fixed-transform columns.
        if len(set(free)) != len(free) or len(set(held)) != len(held):
            raise ValueError("posture joint declarations must be unique")
        if set(free) & set(held) or (set(free) | set(held)) - set(names):
            raise ValueError("posture free/held joints overlap or are unknown")
        if not set(names) - set(free):
            raise ValueError("posture must constrain at least one joint")
        active = set(names) - set(self._profile_locked_joints)
        return bool(active) and active <= set(free)

    def _validate_compiled_posture_holds(
        self, request: JointPlanRequest, bindings: CuroboBindings,
    ) -> None:
        """Keep native endpoint/limit checks before compiled columns disappear."""
        if not self._fixed_model or request.posture is None:
            return
        names = self.joint_names
        initial = self._joint_state(request.start_state, bindings, expected_names=names)
        states = [self._joint_state(g, bindings, expected_names=names) for g in request.posture.goals]
        held_indices = [names.index(name) for name in request.posture.held_joints]
        if held_indices:
            positions = bindings.torch.cat([state.position for state in states], dim=0)
            if ((positions[:, held_indices] - initial.position[:, held_indices]).abs() > 1.0e-5).any():
                raise ValueError("held joints cannot have different endpoint targets")
        # Native posture_scope checks declared-held starts against current native
        # position limits, including captured constant bounds, before solving.
        for name in request.posture.held_joints:
            if name not in self._profile_locked_joints:
                continue
            actual = initial.position[0, names.index(name)]
            bound = actual.new_tensor(self._profile_locked_joints[name])
            if actual != bound:
                raise ValueError("held joint start exceeds position limits")

    def plan_to_joints(self, request: JointPlanRequest) -> MotionPlanResult:
        with self._lock:
            if request.collision_policy is not None and request.collision_policy.stationary_contact_links:
                raise ConfigurationError("stationary_contact_links currently requires a pose motion")
            complete_joint_space = self._posture_complete_joint_space(request)
            robot_root = self._request_root(request.start_state, request.robot_root)
            world = self._source_world
            radius_filter_root = self._world_filter_root(world, robot_root)
            bindings, solver = self._ensure_motion(
                world,
                robot_root,
                request.collision_policy,
                radius_filter_root=radius_filter_root,
                complete_joint_space=complete_joint_space,
            )
            self._validate_compiled_posture_holds(request, bindings)
            expected = tuple(str(name) for name in solver.kinematics.joint_names)
            start = self._joint_state(request.start_state, bindings, expected_names=expected)
            self._sync_motion_attachment(
                bindings,
                solver,
                request.start_state,
                start,
                robot_root,
            )
            goal = self._joint_state(request.goal_state, bindings, expected_names=expected)
            axis_options = self._axis_hold_options(request, bindings, solver)
            boundary_options = self._boundary_options(request, bindings)
            options = request.options
            if request.posture is not None:
                if bindings.motion_planner_cls is None or not callable(getattr(solver, "plan_posture", None)):
                    raise ConfigurationError("posture requires the cuRobo plan_posture API")
                contact_links = None
                if request.allow_boundary_collision == "start" and request.posture.contact_scope == "attached_object":
                    if not self._payload_fits:
                        raise ConfigurationError("attached_object contact requires a live cuRobo attachment")
                    contact_links = tuple(self._payload_fits)
                states = [self._joint_state(g, bindings, expected_names=expected) for g in request.posture.goals]
                import torch

                goals = bindings.joint_state_cls.from_position(
                    torch.cat([g.position for g in states], dim=0),
                    joint_names=list(expected),
                )
                started = time.perf_counter()
                try:
                    result = solver.plan_posture(
                        goals,
                        start,
                        free_joints=(tuple(name for name in request.posture.free_joints if name in expected)
                                     if self._fixed_model else request.posture.free_joints),
                        max_initial_penetration=request.posture.max_initial_penetration,
                        contact_links=contact_links,
                        held_joints=(tuple(name for name in request.posture.held_joints if name in expected)
                                     if self._fixed_model else request.posture.held_joints),
                        tolerance=request.posture.tolerance,
                        max_attempts=options.max_attempts,
                        timeout_s=options.timeout_s,
                        **axis_options,
                        **boundary_options,
                    )
                except TimeoutError as error:
                    return MotionPlanResult(
                        status=PlanStatus.TIMEOUT,
                        planning_time_s=time.perf_counter() - started,
                        diagnostics={"backend_status": "planning_timeout", "reason": str(error)},
                    )
                return self._motion_result(request.start_state, result, time.perf_counter() - started)
            if bindings.motion_planner_cls is not None:
                started = time.perf_counter()
                try:
                    result = solver.plan_cspace(
                        goal_state=goal,
                        current_state=start,
                        max_attempts=options.max_attempts,
                        timeout_s=options.timeout_s,
                        enable_graph_attempt=options.graph_attempt,
                        **axis_options,
                        **boundary_options,
                    )
                except TimeoutError as error:
                    return MotionPlanResult(
                        status=PlanStatus.TIMEOUT,
                        planning_time_s=time.perf_counter() - started,
                        diagnostics={"backend_status": "planning_timeout", "reason": str(error)},
                    )
                elapsed = time.perf_counter() - started
                return self._motion_result(request.start_state, result, elapsed)
            plan_config_cls = bindings.motion_plan_config_cls
            if plan_config_cls is None:
                raise ConfigurationError("cuRobo motion-plan bindings are incomplete")
            plan_config = plan_config_cls(
                max_attempts=options.max_attempts,
                timeout=options.timeout_s,
                enable_graph=options.enable_graph,
                enable_graph_attempt=options.graph_attempt,
                finetune_dt_scale=options.finetune_dt_scale,
                check_start_validity=options.check_start_validity,
            )
            started = time.perf_counter()
            result = solver.plan_single_js(start, goal, plan_config)
            elapsed = time.perf_counter() - started
            return self._motion_result(request.start_state, result, elapsed)

    def _motion_result(
        self,
        state: JointState,
        result: Any,
        elapsed: float,
    ) -> MotionPlanResult:
        status = _status_from_result(result)
        if status is not PlanStatus.SUCCESS:
            return MotionPlanResult(
                status=status,
                planning_time_s=elapsed,
                position_error=_float_or_none(getattr(result, "position_error", None)),
                rotation_error=_float_or_none(getattr(result, "rotation_error", None)),
                diagnostics={
                    "backend_status": str(getattr(result, "status", "")),
                    "attempts": _scalar(getattr(result, "attempts", None)),
                    "debug_info": str(getattr(result, "debug_info", "")),
                    "success": _tolist(getattr(result, "success", None)),
                    "feasible": _tolist(getattr(result, "feasible", None)),
                    "constraint_bounds": _constraint_bounds(result),
                },
            )
        trajectory = self._complete_motion_state(result.get_interpolated_plan())
        native_names = tuple(str(name) for name in trajectory.joint_names)
        if not native_names or len(native_names) != len(set(native_names)):
            raise RuntimeError("cuRobo returned duplicate or empty trajectory joint names")
        requested_names = tuple(state.joint_names)
        missing_names = tuple(name for name in requested_names if name not in native_names)
        if missing_names:
            raise RuntimeError(f"cuRobo trajectory omitted requested joints: {missing_names}")
        positions = _matrix(trajectory.position)
        if positions is None:
            raise RuntimeError("cuRobo returned a successful plan without positions")
        for row in positions:
            if len(row) != len(native_names):
                raise RuntimeError(f"cuRobo returned trajectory width {len(row)}, expected {len(native_names)}")
        omitted_names = tuple(name for name in native_names if name not in requested_names)
        locked_joints = self.locked_joints
        uncontrolled_names = tuple(name for name in omitted_names if name not in locked_joints)
        if uncontrolled_names:
            raise RuntimeError(
                f"cuRobo trajectory contains uncontrolled joints outside the requested group: {uncontrolled_names}"
            )
        native_indices = {name: index for index, name in enumerate(native_names)}
        for name in omitted_names:
            index = native_indices[name]
            expected = locked_joints[name]
            if not math.isfinite(expected) or any(
                not math.isfinite(row[index]) or abs(row[index] - expected) > _NATIVE_TRAJECTORY_PROJECTION_TOLERANCE
                for row in positions
            ):
                raise RuntimeError(f"cuRobo trajectory moved uncontrolled joint {name!r} outside the captured group")
        derivative_matrices = {
            field_name: _matrix(getattr(trajectory, field_name, None))
            for field_name in ("velocity", "acceleration", "jerk")
        }
        for field_name, matrix in derivative_matrices.items():
            if matrix is None:
                continue
            for row in matrix:
                if len(row) != len(native_names):
                    raise RuntimeError(f"cuRobo returned {field_name} width {len(row)}, expected {len(native_names)}")
                if any(
                    not math.isfinite(row[native_indices[name]])
                    or abs(row[native_indices[name]]) > _NATIVE_TRAJECTORY_PROJECTION_TOLERANCE
                    for name in omitted_names
                ):
                    raise RuntimeError(f"cuRobo trajectory returned non-zero {field_name} for a locked joint")
        projected_positions = _project_trajectory_matrix(
            positions,
            native_names=native_names,
            requested_names=requested_names,
        )
        if projected_positions is None:
            raise RuntimeError("cuRobo returned a successful plan without projected positions")
        typed_trajectory = JointTrajectory(
            frame_id=state.frame_id,
            joint_names=requested_names,
            position=projected_positions,
            velocity=_project_trajectory_matrix(
                derivative_matrices["velocity"],
                native_names=native_names,
                requested_names=requested_names,
            ),
            acceleration=_project_trajectory_matrix(
                derivative_matrices["acceleration"],
                native_names=native_names,
                requested_names=requested_names,
            ),
            jerk=_project_trajectory_matrix(
                derivative_matrices["jerk"],
                native_names=native_names,
                requested_names=requested_names,
            ),
            dt=self.config.interpolation_dt,
        )
        return MotionPlanResult(
            status=status,
            trajectory=typed_trajectory,
            selected_goal_index=_int_or_none(getattr(result, "goalset_index", None)),
            planning_time_s=elapsed,
            position_error=_float_or_none(getattr(result, "position_error", None)),
            rotation_error=_float_or_none(getattr(result, "rotation_error", None)),
            diagnostics={"backend_status": str(getattr(result, "status", ""))},
        )

    def start_arm_mpc(self, request: ArmMpcStartRequest) -> ArmMpcSession:
        from fastsim_plugin_mission.task.unisolver.backends.curobo.mpc import CuroboArmMpcSession

        with self._lock:
            if self._profiles:
                raise UnsupportedCapabilityError("MPC does not support the resident runtime-profile contract")
            self._reject_attachment_outside_motion_planner("arm MPC")
            if self._active_mpc_session is not None:
                raise RuntimeError("cuRobo backend already owns an active MPC session")
            robot_root = self._request_root(request.current_state, request.robot_root)
            world = self._source_world
            radius_filter_root = self._world_filter_root(world, robot_root)
            bindings, solver = self._ensure_mpc(
                world,
                robot_root,
                request.collision_policy,
                radius_filter_root=radius_filter_root,
            )
            session = CuroboArmMpcSession(self, bindings, solver, request)
            self._active_mpc_session = session
            return session

    def _release_mpc_session(self, session: Any) -> None:
        with self._lock:
            if self._active_mpc_session is session:
                self._active_mpc_session = None

    def require(self, capability: Capability) -> CuroboBackend:
        capability = Capability(capability)
        if capability not in self.descriptor.capabilities:
            raise UnsupportedCapabilityError(f"cuRobo backend does not implement {capability.value}")
        return self


class _DescribedCuroboBackend(CuroboBackend):
    """A cuRobo instance whose native model attestation completed."""

    @property
    def arm_model_descriptor(self) -> ArmSolverModelDescriptor:
        self._assert_valid_model()
        return self._arm_model_descriptor


class _AlignmentCuroboBackend(_DescribedCuroboBackend):
    """A described cuRobo instance with authored alignment geometry."""

    @property
    def robot_alignment_source(self) -> RobotAlignmentSource:
        self._assert_valid_model()
        return self._robot_alignment_source

    def capture_alignment_facts(
        self,
        request: FkRequest,
        simulation: SimulationAlignmentFacts,
    ) -> CuroboAlignmentFacts:
        with self._lock:
            return self._capture_alignment_facts(
                request,
                simulation,
                self._robot_alignment_source,
            )


def _missing_world_error() -> WorldUpdateError:
    return WorldUpdateError(
        WorldUpdateErrorCode.WORLD_NOT_INITIALIZED,
        "update_collision_world() must be called before incremental updates",
    )


def _arm_context_world_error(error: WorldUpdateError) -> ArmContextError:
    code = (
        ArmContextErrorCode.STALE_REVISION
        if error.code is WorldUpdateErrorCode.STALE_REVISION
        else ArmContextErrorCode.REVISION_CONFLICT
        if error.code is WorldUpdateErrorCode.REVISION_CONFLICT
        else ArmContextErrorCode.FRAME_MISMATCH
        if error.code is WorldUpdateErrorCode.FRAME_MISMATCH
        else ArmContextErrorCode.INVALID_CONTEXT
    )
    return ArmContextError(code, error.message)


def _arm_context_root_error(
    current: RobotRootState | None,
    candidate: RobotRootState,
) -> ArmContextError | None:
    if current is None:
        return None
    if candidate.robot_id != current.robot_id:
        return ArmContextError(
            ArmContextErrorCode.ROBOT_MISMATCH,
            "arm planning context robot identity changed",
        )
    if candidate.frame_id != current.frame_id:
        return ArmContextError(
            ArmContextErrorCode.FRAME_MISMATCH,
            "arm planning context frame changed",
        )
    if candidate.revision < current.revision:
        return ArmContextError(
            ArmContextErrorCode.STALE_REVISION,
            f"robot root revision regressed from {current.revision} to {candidate.revision}",
        )
    if candidate.revision == current.revision and candidate != current:
        return ArmContextError(
            ArmContextErrorCode.REVISION_CONFLICT,
            f"robot root revision {candidate.revision} has conflicting contents",
        )
    return None


def _float_or_none(value: Any) -> float | None:
    value = _scalar(value)
    try:
        return None if value is None else float(value)
    except (TypeError, ValueError):
        return None


def _int_or_none(value: Any) -> int | None:
    value = _scalar(value)
    try:
        return None if value is None else int(value)
    except (TypeError, ValueError):
        return None


def _indexed_float(values: Any, index: int) -> float | None:
    if values is None:
        return None
    value = values[index]
    while isinstance(value, (list, tuple)):
        if not value:
            return None
        value = value[0]
    try:
        return float(value)
    except (TypeError, ValueError):
        return None
