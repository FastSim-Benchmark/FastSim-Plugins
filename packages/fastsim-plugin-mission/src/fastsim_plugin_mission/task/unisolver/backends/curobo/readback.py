from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any, cast

from fastsim_plugin_mission.task.unisolver.core.models import Transform

Vector3Readback = tuple[float, float, float]
TriangleReadback = tuple[int, int, int]
PoseReadback = tuple[float, float, float, float, float, float, float]


class CuroboReadbackError(RuntimeError):
    """Raised when live cuRobo collision data cannot be frozen safely."""


@dataclass(frozen=True, slots=True)
class CuroboCuboidReadback:
    name: str
    pose: PoseReadback
    dims: Vector3Readback


@dataclass(frozen=True, slots=True)
class CuroboMeshReadback:
    name: str
    pose: PoseReadback
    vertices: tuple[Vector3Readback, ...]
    faces: tuple[TriangleReadback, ...]
    mesh_id: int
    scale_baked: bool = True


@dataclass(frozen=True, slots=True)
class CuroboSceneReadback:
    env_idx: int
    cuboids: tuple[CuroboCuboidReadback, ...]
    meshes: tuple[CuroboMeshReadback, ...]


@dataclass(frozen=True, slots=True)
class _MeshContent:
    vertices: tuple[Vector3Readback, ...]
    faces: tuple[TriangleReadback, ...]
    dims: Vector3Readback


@dataclass(frozen=True, slots=True)
class _MeshBuffers:
    name: str
    mesh_id: int
    slot_idx: int
    points: Any
    indices: Any


class CuroboReadbackCache:
    """Own exact device copies and validated CPU geometry for one solver.

    Every lookup compares all current point/index values, including writes that
    bypass cuRobo's mutation APIs. Metadata, poses and dimensions are never cached.
    No live Warp storage is retained. Call ``clear`` when releasing the solver.
    """

    def __init__(self) -> None:
        self._key: tuple[object, ...] = ()
        self._packed: tuple[Any, ...] = ()
        self._contents: tuple[_MeshContent, ...] = ()
        self._pending: tuple[tuple[object, ...], tuple[Any, ...], tuple[_MeshContent, ...]] | None = None

    def clear(self) -> None:
        self._key = ()
        self._packed = ()
        self._contents = ()
        self._pending = None

    def freeze(self, buffers: list[_MeshBuffers], torch_module: Any, env_idx: int) -> tuple[_MeshContent, ...]:
        self._pending = None
        if not buffers:
            self.clear()
            return ()
        groups: dict[tuple[object, object], list[Any]] = {}
        locations: list[tuple[tuple[object, object], int, int, tuple[int, ...]]] = []
        offsets: dict[tuple[object, object], int] = {}
        key: list[object] = [env_idx]
        for item in buffers:
            key.append((item.name, item.mesh_id, item.slot_idx))
            for value in (item.points, item.indices):
                group = (value.dtype, value.device)
                shape = tuple(value.shape)
                count = int(value.numel())
                start = offsets.get(group, 0)
                offsets[group] = start + count
                groups.setdefault(group, []).append(value.detach().reshape(-1))
                locations.append((group, start, count, shape))
                key.append((group, shape))
        # cat always owns its output, even for a single input. These are exact
        # frozen copies, not aliases of tensors modified by collision producers.
        packed = tuple(torch_module.cat(values) for values in groups.values())
        frozen_key = tuple(key)
        if frozen_key == self._key and all(
            torch_module.equal(current, previous)
            for current, previous in zip(packed, self._packed, strict=True)
        ):
            return self._contents
        cpu_groups = {group: _clone_cpu(value) for group, value in zip(groups, packed, strict=True)}
        cpu_values = tuple(
            cpu_groups[group].narrow(0, start, count).reshape(shape)
            for group, start, count, shape in locations
        )
        contents = tuple(
            _freeze_mesh_content(item.name, cpu_values[2 * index], cpu_values[2 * index + 1])
            for index, item in enumerate(buffers)
        )
        # The reader commits only after all snapshot metadata also validates.
        self._pending = (frozen_key, packed, contents)
        return contents

    def _commit(self) -> None:
        if self._pending is not None:
            self._key, self._packed, self._contents = self._pending
            self._pending = None

    def _discard_pending(self) -> None:
        self._pending = None


@dataclass(frozen=True, slots=True)
class _CuboidLive:
    max_n: int
    num_envs: int
    count: Any
    enable: Any
    dims: Any
    inv_pose: Any
    names: object

    @property
    def tensors(self) -> tuple[Any, ...]:
        return (self.count, self.enable, self.dims, self.inv_pose)


@dataclass(frozen=True, slots=True)
class _MeshLive:
    max_n: int
    num_envs: int
    count: Any
    enable: Any
    mesh_ids: Any
    dims: Any
    inv_pose: Any
    names: object
    wp_cache: object

    @property
    def tensors(self) -> tuple[Any, ...]:
        return (self.count, self.enable, self.mesh_ids, self.dims, self.inv_pose)


@dataclass(frozen=True, slots=True)
class _VoxelLive:
    max_n: int
    num_envs: int
    count: Any
    enable: Any
    names: object

    @property
    def tensors(self) -> tuple[Any, ...]:
        return (self.count, self.enable)


@dataclass(frozen=True, slots=True)
class _CuboidCopy:
    max_n: int
    count: Any
    enable: Any
    dims: Any
    inv_pose: Any
    names: tuple[tuple[object, ...], ...]


@dataclass(frozen=True, slots=True)
class _MeshCopy:
    max_n: int
    count: Any
    enable: Any
    mesh_ids: Any
    dims: Any
    inv_pose: Any
    names: tuple[tuple[object, ...], ...]
    wp_cache: Mapping[object, object]
    device: object


@dataclass(frozen=True, slots=True)
class _VoxelCopy:
    max_n: int
    count: Any
    enable: Any
    names: tuple[tuple[object, ...], ...]


def _read_int(value: object, label: str, *, minimum: int = 0) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
        raise CuroboReadbackError(f"{label} must be an integer >= {minimum}")
    return value


def _attribute(value: object, name: str, label: str) -> object:
    try:
        return getattr(value, name)
    except AttributeError as error:
        raise CuroboReadbackError(f"{label} has no {name!r} field") from error


def _tensor(
    store: object,
    name: str,
    label: str,
    torch_module: Any,
    shape: tuple[int, ...],
    *,
    floating: bool,
) -> Any:
    value = _attribute(store, name, label)
    is_tensor = getattr(torch_module, "is_tensor", None)
    if not callable(is_tensor) or not bool(is_tensor(value)):
        raise CuroboReadbackError(f"{label}.{name} must be a torch tensor")
    tensor_value = cast(Any, value)
    actual_shape = tuple(int(item) for item in tensor_value.shape)
    if actual_shape != shape:
        raise CuroboReadbackError(f"{label}.{name} has shape {actual_shape!r}, expected {shape!r}")
    if bool(tensor_value.is_floating_point()) is not floating:
        kind = "floating-point" if floating else "integer"
        raise CuroboReadbackError(f"{label}.{name} must have a {kind} dtype")
    return tensor_value


def _store_header(
    store: object,
    label: str,
    num_envs: int,
) -> tuple[int, object]:
    max_n = _read_int(_attribute(store, "max_n", label), f"{label}.max_n")
    store_num_envs = _read_int(
        _attribute(store, "num_envs", label),
        f"{label}.num_envs",
        minimum=1,
    )
    if store_num_envs != num_envs:
        raise CuroboReadbackError(f"{label}.num_envs {store_num_envs} differs from scene num_envs {num_envs}")
    return max_n, _attribute(store, "names", label)


def _cuboid_live(store: object, num_envs: int, torch_module: Any) -> _CuboidLive:
    label = "cuRobo cuboid data"
    max_n, names = _store_header(store, label, num_envs)
    return _CuboidLive(
        max_n=max_n,
        num_envs=num_envs,
        count=_tensor(store, "count", label, torch_module, (num_envs,), floating=False),
        enable=_tensor(
            store,
            "enable",
            label,
            torch_module,
            (num_envs, max_n),
            floating=False,
        ),
        dims=_tensor(
            store,
            "dims",
            label,
            torch_module,
            (num_envs, max_n, 4),
            floating=True,
        ),
        inv_pose=_tensor(
            store,
            "inv_pose",
            label,
            torch_module,
            (num_envs, max_n, 8),
            floating=True,
        ),
        names=names,
    )


def _mesh_live(store: object, num_envs: int, torch_module: Any) -> _MeshLive:
    label = "cuRobo mesh data"
    max_n, names = _store_header(store, label, num_envs)
    return _MeshLive(
        max_n=max_n,
        num_envs=num_envs,
        count=_tensor(store, "count", label, torch_module, (num_envs,), floating=False),
        enable=_tensor(
            store,
            "enable",
            label,
            torch_module,
            (num_envs, max_n),
            floating=False,
        ),
        mesh_ids=_tensor(
            store,
            "mesh_ids",
            label,
            torch_module,
            (num_envs, max_n),
            floating=False,
        ),
        dims=_tensor(
            store,
            "dims",
            label,
            torch_module,
            (num_envs, max_n, 4),
            floating=True,
        ),
        inv_pose=_tensor(
            store,
            "inv_pose",
            label,
            torch_module,
            (num_envs, max_n, 8),
            floating=True,
        ),
        names=names,
        wp_cache=_attribute(store, "wp_cache", label),
    )


def _voxel_live(store: object, num_envs: int, torch_module: Any) -> _VoxelLive:
    label = "cuRobo voxel data"
    max_n, names = _store_header(store, label, num_envs)
    return _VoxelLive(
        max_n=max_n,
        num_envs=num_envs,
        count=_tensor(store, "count", label, torch_module, (num_envs,), floating=False),
        enable=_tensor(
            store,
            "enable",
            label,
            torch_module,
            (num_envs, max_n),
            floating=False,
        ),
        names=names,
    )


def _names_copy(value: object, num_envs: int, max_n: int, label: str) -> tuple[tuple[object, ...], ...]:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)) or len(value) != num_envs:
        raise CuroboReadbackError(f"{label}.names must contain one row per environment")
    rows: list[tuple[object, ...]] = []
    for env_idx, row in enumerate(value):
        if not isinstance(row, Sequence) or isinstance(row, (str, bytes)) or len(row) != max_n:
            raise CuroboReadbackError(f"{label}.names[{env_idx}] must contain exactly {max_n} slots")
        rows.append(tuple(row))
    return tuple(rows)


def _clone_cpu(value: Any) -> Any:
    return value.detach().cpu().clone()


def _synchronize_and_copy(
    torch_module: Any,
    cuboids: _CuboidLive | None,
    meshes: _MeshLive | None,
    voxels: _VoxelLive | None,
) -> tuple[_CuboidCopy | None, _MeshCopy | None, _VoxelCopy | None]:
    live_tensors = tuple(tensor for store in (cuboids, meshes, voxels) if store is not None for tensor in store.tensors)
    device: object | None = None
    if live_tensors:
        devices = {tensor.device for tensor in live_tensors}
        if len(devices) != 1:
            raise CuroboReadbackError("cuRobo collision metadata spans multiple devices")
        device = devices.pop()
        device_type = getattr(device, "type", None)
        if device_type not in ("cpu", "cuda"):
            raise CuroboReadbackError(f"cuRobo collision metadata uses unsupported device {device!r}")
        if device_type == "cuda":
            cuda = _attribute(torch_module, "cuda", "torch")
            synchronize = _attribute(cuda, "synchronize", "torch.cuda")
            if not callable(synchronize):
                raise CuroboReadbackError("torch.cuda.synchronize is unavailable")
            synchronize(device=device)

    cuboid_copy = None
    if cuboids is not None:
        cuboid_copy = _CuboidCopy(
            max_n=cuboids.max_n,
            count=_clone_cpu(cuboids.count),
            enable=_clone_cpu(cuboids.enable),
            dims=_clone_cpu(cuboids.dims),
            inv_pose=_clone_cpu(cuboids.inv_pose),
            names=_names_copy(
                cuboids.names,
                cuboids.num_envs,
                cuboids.max_n,
                "cuRobo cuboid data",
            ),
        )
    mesh_copy = None
    if meshes is not None:
        if not isinstance(meshes.wp_cache, Mapping):
            raise CuroboReadbackError("cuRobo mesh data.wp_cache must be a mapping")
        if device is None:
            raise CuroboReadbackError("cuRobo mesh data has no owning tensor device")
        mesh_copy = _MeshCopy(
            max_n=meshes.max_n,
            count=_clone_cpu(meshes.count),
            enable=_clone_cpu(meshes.enable),
            mesh_ids=_clone_cpu(meshes.mesh_ids),
            dims=_clone_cpu(meshes.dims),
            inv_pose=_clone_cpu(meshes.inv_pose),
            names=_names_copy(
                meshes.names,
                meshes.num_envs,
                meshes.max_n,
                "cuRobo mesh data",
            ),
            wp_cache=dict(meshes.wp_cache),
            device=device,
        )
    voxel_copy = None
    if voxels is not None:
        voxel_copy = _VoxelCopy(
            max_n=voxels.max_n,
            count=_clone_cpu(voxels.count),
            enable=_clone_cpu(voxels.enable),
            names=_names_copy(
                voxels.names,
                voxels.num_envs,
                voxels.max_n,
                "cuRobo voxel data",
            ),
        )
    return cuboid_copy, mesh_copy, voxel_copy


def _active_count(value: Any, max_n: int, label: str) -> int:
    result = int(value.item())
    if result < 0 or result > max_n:
        raise CuroboReadbackError(f"loaded {label} count {result} exceeds cache capacity {max_n}")
    return result


def _name(value: object, label: str, slot_idx: int) -> str:
    if not isinstance(value, str) or not value or value != value.strip():
        raise CuroboReadbackError(f"loaded {label} slot {slot_idx} has an invalid obstacle name")
    return value


def _enabled(value: Any, label: str, name: str) -> bool:
    result = int(value.item())
    if result not in (0, 1):
        raise CuroboReadbackError(f"loaded {label} {name!r} has invalid enable flag {result}")
    return bool(result)


def _finite_vector(value: Any, length: int, label: str) -> tuple[float, ...]:
    copied = value.reshape(-1)
    if int(copied.numel()) != length:
        raise CuroboReadbackError(f"{label} must contain {length} values")
    result = tuple(float(item) for item in copied.tolist())
    if any(not math.isfinite(item) for item in result):
        raise CuroboReadbackError(f"{label} must be finite")
    return result


def _forward_pose(value: Any, label: str) -> PoseReadback:
    inverse = _finite_vector(value, 7, label)
    try:
        forward = Transform(
            (inverse[0], inverse[1], inverse[2]),
            (inverse[3], inverse[4], inverse[5], inverse[6]),
        ).inverse()
    except (TypeError, ValueError) as error:
        raise CuroboReadbackError(f"{label} is not a valid rigid transform") from error
    return (*forward.position, *forward.quaternion)


def _cuboid_snapshots(store: _CuboidCopy | None, env_idx: int) -> tuple[CuroboCuboidReadback, ...]:
    if store is None:
        return ()
    count = _active_count(store.count[env_idx], store.max_n, "cuboid")
    result: list[CuroboCuboidReadback] = []
    for slot_idx in range(count):
        name = _name(store.names[env_idx][slot_idx], "cuboid", slot_idx)
        if not _enabled(store.enable[env_idx, slot_idx], "cuboid", name):
            continue
        dims_value = _finite_vector(
            store.dims[env_idx, slot_idx, :3],
            3,
            f"loaded cuboid {name!r} dimensions",
        )
        dims = (dims_value[0], dims_value[1], dims_value[2])
        if any(item <= 0.0 for item in dims):
            raise CuroboReadbackError(f"loaded cuboid {name!r} has non-positive dimensions")
        result.append(
            CuroboCuboidReadback(
                name=name,
                pose=_forward_pose(
                    store.inv_pose[env_idx, slot_idx, :7],
                    f"loaded cuboid {name!r} inverse pose",
                ),
                dims=dims,
            )
        )
    return tuple(result)


def _mesh_snapshots(
    store: _MeshCopy | None,
    env_idx: int,
    torch_module: Any,
    warp_module: Any,
    cache: CuroboReadbackCache | None = None,
) -> tuple[CuroboMeshReadback, ...]:
    if store is None:
        if cache is not None:
            cache.clear()
        return ()
    to_torch = _attribute(warp_module, "to_torch", "warp")
    if not callable(to_torch):
        raise CuroboReadbackError("warp.to_torch is unavailable")
    is_tensor = _attribute(torch_module, "is_tensor", "torch")
    if not callable(is_tensor):
        raise CuroboReadbackError("torch.is_tensor is unavailable")

    count = _active_count(store.count[env_idx], store.max_n, "mesh")
    buffers: list[_MeshBuffers] = []
    for slot_idx in range(count):
        name = _name(store.names[env_idx][slot_idx], "mesh", slot_idx)
        if not _enabled(store.enable[env_idx, slot_idx], "mesh", name):
            continue
        slot_mesh_id = int(store.mesh_ids[env_idx, slot_idx].item())
        cached = store.wp_cache.get(name)
        if cached is None:
            raise CuroboReadbackError(f"loaded mesh {name!r} has no matching Warp cache entry")
        cached_name = _attribute(cached, "name", f"loaded mesh {name!r} cache")
        cached_mesh_id = _attribute(cached, "mesh_id", f"loaded mesh {name!r} cache")
        mesh = _attribute(cached, "mesh", f"loaded mesh {name!r} cache")
        warp_mesh_id = _attribute(mesh, "id", f"loaded mesh {name!r} Warp BVH")
        if (
            cached_name != name
            or isinstance(cached_mesh_id, bool)
            or not isinstance(cached_mesh_id, int)
            or isinstance(warp_mesh_id, bool)
            or not isinstance(warp_mesh_id, int)
            or slot_mesh_id <= 0
            or slot_mesh_id != cached_mesh_id
            or slot_mesh_id != warp_mesh_id
        ):
            raise CuroboReadbackError(f"loaded mesh {name!r} slot ID does not match its Warp BVH cache")

        points_value = _attribute(mesh, "points", f"loaded mesh {name!r} Warp BVH")
        indices_value = _attribute(mesh, "indices", f"loaded mesh {name!r} Warp BVH")
        try:
            live_points = to_torch(points_value)
            live_indices = to_torch(indices_value)
        except (AttributeError, RuntimeError, TypeError, ValueError) as error:
            raise CuroboReadbackError(f"loaded mesh {name!r} Warp BVH buffers cannot be exposed to torch") from error
        if not bool(is_tensor(live_points)) or not bool(is_tensor(live_indices)):
            raise CuroboReadbackError(f"loaded mesh {name!r} Warp BVH buffers must convert to torch tensors")
        if live_points.device != store.device or live_indices.device != store.device:
            raise CuroboReadbackError(f"loaded mesh {name!r} Warp BVH buffers are on the wrong device")
        if not bool(live_points.is_floating_point()) or bool(live_indices.is_floating_point()):
            raise CuroboReadbackError(f"loaded mesh {name!r} Warp BVH buffers have invalid dtypes")

        if (
            live_points.ndim != 2
            or tuple(int(item) for item in live_points.shape[1:]) != (3,)
            or live_points.shape[0] == 0
        ):
            raise CuroboReadbackError(f"loaded mesh {name!r} has an invalid Warp points buffer")
        if live_indices.ndim != 1 or live_indices.numel() == 0 or live_indices.numel() % 3 != 0:
            raise CuroboReadbackError(f"loaded mesh {name!r} has an invalid Warp indices buffer")
        buffers.append(_MeshBuffers(name, slot_mesh_id, slot_idx, live_points, live_indices))

    contents = (
        cache.freeze(buffers, torch_module, env_idx)
        if cache is not None
        else tuple(
            _freeze_mesh_content(item.name, _clone_cpu(item.points), _clone_cpu(item.indices))
            for item in buffers
        )
    )
    result: list[CuroboMeshReadback] = []
    for item, content in zip(buffers, contents, strict=True):
        name, slot_idx = item.name, item.slot_idx
        loaded_dims_value = _finite_vector(
            store.dims[env_idx, slot_idx, :3],
            3,
            f"loaded mesh {name!r} dimensions",
        )
        loaded_dims = (
            loaded_dims_value[0],
            loaded_dims_value[1],
            loaded_dims_value[2],
        )
        if any(item < 0.0 for item in loaded_dims):
            raise CuroboReadbackError(f"loaded mesh {name!r} has negative dimensions")
        if any(
            abs(actual - expected) > 1.0e-6 + 1.0e-5 * abs(expected)
            for actual, expected in zip(content.dims, loaded_dims, strict=True)
        ):
            raise CuroboReadbackError(f"loaded mesh {name!r} Warp vertices disagree with its collision dimensions")

        result.append(
            CuroboMeshReadback(
                name=name,
                pose=_forward_pose(
                    store.inv_pose[env_idx, slot_idx, :7],
                    f"loaded mesh {name!r} inverse pose",
                ),
                vertices=content.vertices,
                faces=content.faces,
                mesh_id=item.mesh_id,
            )
        )
    return tuple(result)


def _freeze_mesh_content(name: str, points: Any, indices: Any) -> _MeshContent:
    vertices = tuple((float(row[0]), float(row[1]), float(row[2])) for row in points.tolist())
    if any(not all(math.isfinite(item) for item in vertex) for vertex in vertices):
        raise CuroboReadbackError(f"loaded mesh {name!r} contains non-finite vertices")
    flat_indices = tuple(int(item) for item in indices.tolist())
    if min(flat_indices) < 0 or max(flat_indices) >= len(vertices):
        raise CuroboReadbackError(f"loaded mesh {name!r} contains out-of-range triangle indices")
    faces = tuple(
        (flat_indices[index], flat_indices[index + 1], flat_indices[index + 2])
        for index in range(0, len(flat_indices), 3)
    )
    dims = tuple(
        max(vertex[axis] for vertex in vertices) - min(vertex[axis] for vertex in vertices)
        for axis in range(3)
    )
    return _MeshContent(vertices, faces, cast(Vector3Readback, dims))


def _reject_enabled_voxels(store: _VoxelCopy | None, env_idx: int) -> None:
    if store is None:
        return
    count = _active_count(store.count[env_idx], store.max_n, "voxel")
    for slot_idx in range(count):
        name = _name(store.names[env_idx][slot_idx], "voxel", slot_idx)
        if _enabled(store.enable[env_idx, slot_idx], "voxel", name):
            raise CuroboReadbackError(f"loaded collision readback cannot represent enabled voxel {name!r}")


def read_collision_checker_snapshot(
    checker: object,
    *,
    torch_module: Any,
    warp_module: Any,
    env_idx: int = 0,
    cache: CuroboReadbackCache | None = None,
) -> CuroboSceneReadback:
    """Freeze enabled collision geometry from an original cuRobo v2 checker.

    This private adapter deliberately relies on the long-lived ``SceneData``
    storage used by collision kernels, not on a CuRobo snapshot extension. It
    synchronizes the owning CUDA device once and returns only CPU scalar tuples.
    An optional owned cache still compares all current device mesh contents;
    unchanged contents reuse previously validated CPU tuples.
    """

    if isinstance(env_idx, bool) or not isinstance(env_idx, int):
        raise TypeError("env_idx must be an integer")
    data = _attribute(checker, "data", "cuRobo scene collision checker")
    num_envs = _read_int(
        _attribute(data, "num_envs", "cuRobo scene data"),
        "cuRobo scene data.num_envs",
        minimum=1,
    )
    if env_idx < 0 or env_idx >= num_envs:
        raise IndexError(f"env_idx {env_idx} is outside [0, {num_envs})")

    cuboid_store = _attribute(data, "cuboids", "cuRobo scene data")
    mesh_store = _attribute(data, "meshes", "cuRobo scene data")
    voxel_store = _attribute(data, "voxels", "cuRobo scene data")
    cuboids = None if cuboid_store is None else _cuboid_live(cuboid_store, num_envs, torch_module)
    meshes = None if mesh_store is None else _mesh_live(mesh_store, num_envs, torch_module)
    voxels = None if voxel_store is None else _voxel_live(voxel_store, num_envs, torch_module)
    cuboid_copy, mesh_copy, voxel_copy = _synchronize_and_copy(
        torch_module,
        cuboids,
        meshes,
        voxels,
    )
    _reject_enabled_voxels(voxel_copy, env_idx)
    try:
        result = CuroboSceneReadback(
            env_idx=env_idx,
            cuboids=_cuboid_snapshots(cuboid_copy, env_idx),
            meshes=_mesh_snapshots(
                mesh_copy,
                env_idx,
                torch_module,
                warp_module,
                cache,
            ),
        )
        if cache is not None:
            cache._commit()
        return result
    finally:
        if cache is not None:
            cache._discard_pending()
