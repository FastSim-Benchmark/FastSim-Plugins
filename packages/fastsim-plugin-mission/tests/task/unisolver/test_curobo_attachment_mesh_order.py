from __future__ import annotations

import struct
from dataclasses import replace
from hashlib import sha256
from types import SimpleNamespace

import numpy as np
import pytest
import trimesh
from tests.task.unisolver.test_curobo_attachment import _bindings, _robot_config

from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import CuroboBackend
from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig
from fastsim_plugin_mission.task.unisolver.core import (
    AttachedObject,
    CollisionElement,
    CollisionLink,
    CollisionObject,
    Cuboid,
    FrameId,
    Pose,
    Transform,
    TriangleMesh,
)
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError


def _backend() -> CuroboBackend:
    return CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=8), device="cpu"))


def _payload(tmp_path) -> tuple[CollisionObject, AttachedObject]:
    mesh = trimesh.creation.icosphere(subdivisions=0, radius=0.1)
    encoded = mesh.export(file_type="obj").encode()
    path = tmp_path / f"{sha256(encoded).hexdigest()}.obj"
    path.write_bytes(encoded)
    links = tuple(
        CollisionLink(
            f"link-{i}",
            (
                CollisionElement(f"box-{i}", Cuboid((0.1, 0.2, 0.3)), Transform((i * 0.07, 0.02, -0.03))),
                CollisionElement(
                    f"mesh-{i}", TriangleMesh(str(path), scale=(1.0, 2.0, 0.5), bounding_radius=1.0),
                    Transform((0.01, i * 0.03, 0.04), (0.5, 0.5, 0.5, 0.5)),
                ),
            ),
            Transform((i * 0.5, 0.0, 0.0), (0.5, 0.5, 0.5, 0.5)),
        )
        for i in range(3)
    )
    payload = CollisionObject("payload", Pose(FrameId.world(), (5.0, 6.0, 7.0), (1.0, 0.0, 0.0, 0.0)), links)
    return payload, AttachedObject("payload", "robot", "wrist", Transform())


def _renamed_and_reordered(payload: CollisionObject, seed: int) -> CollisionObject:
    rng = np.random.default_rng(seed)
    links = []
    for i in rng.permutation(len(payload.links)):
        link = payload.links[i]
        collisions = tuple(
            replace(link.collisions[j], collision_id=f"capture-{seed}-{i}-{len(link.collisions) - j}")
            for j in rng.permutation(len(link.collisions))
        )
        links.append(replace(link, link_id=f"capture-{seed}-{len(payload.links) - i}", collisions=collisions))
    return replace(payload, links=tuple(links))


@pytest.mark.parametrize("seed", range(8))
def test_payload_fit_input_ignores_capture_ids_and_part_order(tmp_path, seed):
    payload, attachment = _payload(tmp_path)
    backend = _backend()
    expected, expected_digest = backend._attachment_trimesh(_bindings(), payload, attachment)
    actual, actual_digest = backend._attachment_trimesh(
        _bindings(), _renamed_and_reordered(payload, seed), attachment,
    )
    assert actual.vertices.tobytes() == expected.vertices.tobytes()
    assert actual.faces.tobytes() == expected.faces.tobytes()
    assert actual_digest == expected_digest


def test_identical_parts_are_retained_with_their_topology():
    box = Cuboid((0.1, 0.2, 0.3))
    link = CollisionLink("link", tuple(CollisionElement(f"copy-{i}", box) for i in range(3)))
    payload = CollisionObject("payload", Pose(FrameId.world(), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)), (link,))
    attachment = AttachedObject("payload", "robot", "wrist", Transform())
    backend = _backend()
    mesh, digest = backend._attachment_trimesh(_bindings(), payload, attachment)
    reordered, reordered_digest = backend._attachment_trimesh(
        _bindings(), _renamed_and_reordered(payload, 91), attachment,
    )
    one = trimesh.creation.box(extents=box.size)
    assert len(mesh.vertices) == 3 * len(one.vertices)
    assert len(mesh.faces) == 3 * len(one.faces)
    assert mesh.volume == pytest.approx(3 * one.volume)
    for i in range(3):
        assert np.array_equal(mesh.vertices[i * 8:(i + 1) * 8], one.vertices)
        assert np.array_equal(mesh.faces[i * 12:(i + 1) * 12] - i * 8, one.faces)
    assert reordered.vertices.tobytes() == mesh.vertices.tobytes()
    assert reordered.faces.tobytes() == mesh.faces.tobytes()
    assert reordered_digest == digest


@pytest.mark.parametrize("change", ["shape", "scale", "collision_pose", "link_pose"])
def test_actual_geometry_changes_fit_digest(tmp_path, change):
    payload, attachment = _payload(tmp_path)
    backend = _backend()
    _, digest = backend._attachment_trimesh(_bindings(), payload, attachment)
    link = payload.links[0]
    collision = link.collisions[0]
    if change == "shape":
        collision = replace(collision, geometry=Cuboid((0.11, 0.2, 0.3)))
    elif change == "scale":
        collision = replace(link.collisions[1], geometry=replace(link.collisions[1].geometry, scale=(1.1, 2.0, 0.5)))
    elif change == "collision_pose":
        collision = replace(collision, local_pose=Transform((0.04, 0.02, -0.03)))
    else:
        link = replace(link, object_from_link=Transform((0.01, 0.0, 0.0), (0.5, 0.5, 0.5, 0.5)))
    if change == "scale":
        link = replace(link, collisions=(link.collisions[0], collision))
    elif change != "link_pose":
        link = replace(link, collisions=(collision, link.collisions[1]))
    changed = replace(payload, links=(link, *payload.links[1:]))
    _, changed_digest = backend._attachment_trimesh(_bindings(), changed, attachment)
    assert changed_digest != digest


@pytest.mark.parametrize(
    ("vertices", "faces"),
    [([], []), ([[float("nan"), 0, 0]], [[0, 0, 0]]), ([[0, 0, 0]], [[-1, 0, 0]])],
)
def test_mesh_content_retains_invalid_geometry_rejection(vertices, faces):
    with pytest.raises(ConfigurationError, match=r"empty|invalid vertices or faces"):
        CuroboBackend._attachment_mesh_content(SimpleNamespace(vertices=vertices, faces=faces))


def test_empty_payload_is_rejected():
    payload = CollisionObject("payload", Pose(FrameId.world(), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)), ())
    attachment = AttachedObject("payload", "robot", "wrist", Transform())
    with pytest.raises(ConfigurationError, match="no collision geometry"):
        _backend()._attachment_trimesh(_bindings(), payload, attachment)


def test_single_part_preserves_existing_v1_bytes_and_digest():
    box = Cuboid((0.1, 0.2, 0.3))
    link = CollisionLink("link", (CollisionElement("part", box),))
    payload = CollisionObject("payload", Pose(FrameId.world(), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)), (link,))
    attachment = AttachedObject("payload", "robot", "wrist", Transform())
    mesh, digest = _backend()._attachment_trimesh(_bindings(), payload, attachment)
    original = trimesh.creation.box(extents=box.size)
    old_digest = sha256(b"fastsim-curobo-attached-fit-mesh-v1\0")
    old_digest.update(struct.pack(">QQ", len(original.vertices), len(original.faces)))
    for vertex in original.vertices:
        old_digest.update(struct.pack(">3d", *vertex))
    for face in original.faces:
        old_digest.update(struct.pack(">3Q", *face))
    assert mesh.vertices.tobytes() == original.vertices.tobytes()
    assert mesh.faces.tobytes() == original.faces.tobytes()
    assert digest == old_digest.hexdigest()
