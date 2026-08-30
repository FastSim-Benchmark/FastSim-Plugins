from __future__ import annotations

from dataclasses import FrozenInstanceError
from types import SimpleNamespace
from typing import ClassVar

import pytest
import torch

from fastsim_plugin_mission.task.unisolver.backends.curobo.readback import (
    CuroboReadbackError,
    read_collision_checker_snapshot,
)


class FakeWarp:
    calls: ClassVar[list[object]] = []

    @classmethod
    def to_torch(cls, value):
        cls.calls.append(value)
        return value


def _inverse_identity_pose(
    x: float,
    y: float,
    z: float,
    *,
    device: torch.device | str = "cpu",
) -> torch.Tensor:
    return torch.tensor(
        (-x, -y, -z, 1.0, 0.0, 0.0, 0.0, 0.0),
        dtype=torch.float32,
        device=device,
    )


def _mesh_cache(
    name: str,
    mesh_id: int,
    points: torch.Tensor,
    indices: torch.Tensor,
):
    return SimpleNamespace(
        name=name,
        mesh_id=mesh_id,
        mesh=SimpleNamespace(
            id=mesh_id,
            points=points,
            indices=indices,
        ),
    )


def _cpu_checker():
    cuboid_dims = torch.tensor([[[2.0, 4.0, 6.0, 0.0], [8.0, 8.0, 8.0, 0.0], [9.0, 9.0, 9.0, 0.0]]])
    cuboid_inv_pose = torch.stack(
        (
            _inverse_identity_pose(1.0, 2.0, 3.0),
            _inverse_identity_pose(4.0, 5.0, 6.0),
            _inverse_identity_pose(7.0, 8.0, 9.0),
        )
    ).unsqueeze(0)
    cuboids = SimpleNamespace(
        count=torch.tensor([2], dtype=torch.int32),
        enable=torch.tensor([[1, 0, 1]], dtype=torch.uint8),
        dims=cuboid_dims,
        inv_pose=cuboid_inv_pose,
        names=[["box", "disabled-box", "outside-count-box"]],
        max_n=3,
        num_envs=1,
    )

    points = torch.tensor(
        ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
        dtype=torch.float32,
    )
    indices = torch.tensor((0, 1, 2), dtype=torch.int32)
    disabled_points = points + 10.0
    disabled_indices = indices.clone()
    meshes = SimpleNamespace(
        count=torch.tensor([2], dtype=torch.int32),
        enable=torch.tensor([[1, 0, 1]], dtype=torch.uint8),
        mesh_ids=torch.tensor([[71, 72, 73]], dtype=torch.int64),
        dims=torch.tensor([[[1.0, 1.0, 0.0, 0.0], [1.0, 1.0, 0.0, 0.0], [5.0, 5.0, 5.0, 0.0]]]),
        inv_pose=torch.stack(
            (
                _inverse_identity_pose(-1.0, 0.5, 2.0),
                _inverse_identity_pose(3.0, 4.0, 5.0),
                _inverse_identity_pose(6.0, 7.0, 8.0),
            )
        ).unsqueeze(0),
        names=[["mesh", "disabled-mesh", "outside-count-mesh"]],
        wp_cache={
            "mesh": _mesh_cache("mesh", 71, points, indices),
            "disabled-mesh": _mesh_cache(
                "disabled-mesh",
                72,
                disabled_points,
                disabled_indices,
            ),
            "unreferenced": _mesh_cache(
                "unreferenced",
                99,
                points.clone(),
                indices.clone(),
            ),
        },
        max_n=3,
        num_envs=1,
    )
    data = SimpleNamespace(
        cuboids=cuboids,
        meshes=meshes,
        voxels=None,
        num_envs=1,
        scene_model={"mesh": {"wrong-source": object()}},
    )
    return SimpleNamespace(data=data), cuboids, meshes, points, indices


def test_readback_clones_original_cpu_buffers_and_filters_slots() -> None:
    FakeWarp.calls.clear()
    checker, cuboids, meshes, points, indices = _cpu_checker()
    assert not hasattr(checker, "get_loaded_scene_snapshot")

    snapshot = read_collision_checker_snapshot(
        checker,
        torch_module=torch,
        warp_module=FakeWarp,
    )

    assert snapshot.env_idx == 0
    assert tuple(item.name for item in snapshot.cuboids) == ("box",)
    assert snapshot.cuboids[0].pose == pytest.approx((1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0))
    assert snapshot.cuboids[0].dims == pytest.approx((2.0, 4.0, 6.0))
    assert tuple(item.name for item in snapshot.meshes) == ("mesh",)
    mesh = snapshot.meshes[0]
    assert mesh.pose == pytest.approx((-1.0, 0.5, 2.0, 1.0, 0.0, 0.0, 0.0))
    assert mesh.vertices == ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    assert mesh.faces == ((0, 1, 2),)
    assert mesh.mesh_id == 71
    assert mesh.scale_baked is True
    assert FakeWarp.calls == [points, indices]

    cuboids.dims.fill_(123.0)
    cuboids.names[0][0] = "mutated-box"
    meshes.inv_pose.fill_(123.0)
    meshes.names[0][0] = "mutated-mesh"
    points.fill_(123.0)
    indices.fill_(2)
    assert snapshot.cuboids[0].name == "box"
    assert snapshot.cuboids[0].dims == pytest.approx((2.0, 4.0, 6.0))
    assert snapshot.meshes[0].name == "mesh"
    assert snapshot.meshes[0].vertices[0] == (0.0, 0.0, 0.0)
    assert snapshot.meshes[0].faces == ((0, 1, 2),)
    with pytest.raises(FrozenInstanceError):
        snapshot.meshes[0].mesh_id = 5  # type: ignore[misc]


@pytest.mark.parametrize(
    ("corrupt", "message"),
    (
        (lambda _checker, _cuboids, meshes: meshes.count.fill_(4), "exceeds cache"),
        (
            lambda _checker, _cuboids, meshes: meshes.enable[0, 0].fill_(2),
            "invalid enable flag",
        ),
        (
            lambda _checker, _cuboids, meshes: meshes.wp_cache.pop("mesh"),
            "no matching Warp cache",
        ),
        (
            lambda _checker, _cuboids, meshes: setattr(
                meshes.wp_cache["mesh"],
                "mesh_id",
                999,
            ),
            "slot ID does not match",
        ),
        (
            lambda _checker, _cuboids, meshes: meshes.wp_cache["mesh"].mesh.indices.fill_(99),
            "out-of-range",
        ),
    ),
)
def test_readback_fails_closed_on_active_metadata_or_mesh_identity(
    corrupt,
    message: str,
) -> None:
    checker, cuboids, meshes, _points, _indices = _cpu_checker()
    corrupt(checker, cuboids, meshes)

    with pytest.raises(CuroboReadbackError, match=message):
        read_collision_checker_snapshot(
            checker,
            torch_module=torch,
            warp_module=FakeWarp,
        )


def test_readback_rejects_enabled_voxels() -> None:
    checker, _cuboids, _meshes, _points, _indices = _cpu_checker()
    checker.data.voxels = SimpleNamespace(
        count=torch.tensor([1], dtype=torch.int32),
        enable=torch.tensor([[1]], dtype=torch.uint8),
        names=[["esdf"]],
        max_n=1,
        num_envs=1,
    )

    with pytest.raises(CuroboReadbackError, match="cannot represent enabled voxel"):
        read_collision_checker_snapshot(
            checker,
            torch_module=torch,
            warp_module=FakeWarp,
        )


@pytest.mark.skipif(not torch.cuda.is_available(), reason="custom-stream readback requires CUDA")
def test_readback_synchronizes_owning_cuda_device_for_custom_stream(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    device = torch.device("cuda:0")
    points = torch.zeros((3, 3), dtype=torch.float32, device=device)
    indices = torch.tensor((0, 1, 2), dtype=torch.int32, device=device)
    dims = torch.zeros((1, 1, 4), dtype=torch.float32, device=device)
    inv_pose = torch.zeros((1, 1, 8), dtype=torch.float32, device=device)
    inv_pose[..., 3] = 1.0
    meshes = SimpleNamespace(
        count=torch.ones((1,), dtype=torch.int32, device=device),
        enable=torch.ones((1, 1), dtype=torch.uint8, device=device),
        mesh_ids=torch.full((1, 1), 83, dtype=torch.int64, device=device),
        dims=dims,
        inv_pose=inv_pose,
        names=[["custom-stream"]],
        wp_cache={"custom-stream": _mesh_cache("custom-stream", 83, points, indices)},
        max_n=1,
        num_envs=1,
    )
    checker = SimpleNamespace(
        data=SimpleNamespace(
            cuboids=None,
            meshes=meshes,
            voxels=None,
            num_envs=1,
        )
    )
    producer = torch.cuda.Stream(device=device)
    completed = torch.cuda.Event()
    with torch.cuda.stream(producer):
        points.copy_(
            torch.tensor(
                ((0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (0.0, 3.0, 0.0)),
                device=device,
            )
        )
        dims[0, 0, :3].copy_(torch.tensor((2.0, 3.0, 0.0), device=device))
        inv_pose[0, 0, :7].copy_(torch.tensor((-4.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0), device=device))
        completed.record(producer)

    synchronize_calls: list[torch.device] = []
    original_synchronize = torch.cuda.synchronize

    def synchronize(*, device):
        synchronize_calls.append(torch.device(device))
        original_synchronize(device=device)

    monkeypatch.setattr(torch.cuda, "synchronize", synchronize)
    snapshot = read_collision_checker_snapshot(
        checker,
        torch_module=torch,
        warp_module=FakeWarp,
    )

    assert synchronize_calls == [device]
    assert completed.query()
    assert snapshot.meshes[0].pose == pytest.approx((4.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))
    assert snapshot.meshes[0].vertices == (
        (0.0, 0.0, 0.0),
        (2.0, 0.0, 0.0),
        (0.0, 3.0, 0.0),
    )
