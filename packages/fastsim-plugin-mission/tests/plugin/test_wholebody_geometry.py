import asyncio
import hashlib
from types import SimpleNamespace

import pytest
from fastsim.api.geometry import (
    GeometryAxis,
    GeometryDType,
    GeometryLocalPose,
    GeometryMotionClass,
    GeometryPurpose,
    GeometryRepresentation,
    InlineBox,
    InlineCompound,
    InlineCompoundPart,
    InlineCylinder,
    MeshResourceSchema,
)
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission._wholebody_fastsim import WholeBodyCapture, _primitive
from fastsim_plugin_mission.task.motions import decode_motion

from ..task.test_revolute_door_motion import document


@pytest.mark.parametrize("static", [True, False])
def test_compound_obstacle_parts_preserve_geometry_and_point_velocity(static):
    import coal
    import numpy as np
    import pinocchio as pin

    capture = object.__new__(WholeBodyCapture)
    shape = coal.Box(0.1, 0.2, 0.3)
    capture.shapes = {"mesh": (("part", shape, pin.SE3(np.eye(3), np.array([1., 0., 0.]))),)}
    entry = SimpleNamespace(
        geometry_id="mesh",
        motion_class=GeometryMotionClass.STATIC if static else GeometryMotionClass.DYNAMIC,
    )
    world_pose = pin.SE3(np.eye(3), np.array([2., 3., 4.]))
    model_from_world = pin.SE3(
        np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]), np.array([1., 2., 3.]),
    )
    obstacle, = capture._obstacle_parts(
        entry, world_pose, model_from_world, np.array([1., 0., 0.]),
        np.array([0., 0., 2.]), frozenset({"pad"}),
    )
    assert obstacle.name == "mesh/part" and obstacle.shape is shape
    assert obstacle.allowed_frames == frozenset({"pad"})
    np.testing.assert_allclose(obstacle.pose.translation, [-2., 5., 7.])
    np.testing.assert_allclose(obstacle.pose.rotation, model_from_world.rotation)
    np.testing.assert_allclose(obstacle.linear_velocity, [0., 0., 0.] if static else [-2., 1., 0.])
    np.testing.assert_allclose(obstacle.angular_velocity, [0., 0., 0.] if static else [0., 0., 2.])


def test_capture_window_keeps_large_crossing_shapes_and_rechecks_base_position():
    import coal
    import numpy as np
    import pinocchio as pin

    from fastsim_plugin_mission.task.motions.obstacle_window import BaseObstacleWindow

    capture = object.__new__(WholeBodyCapture)
    capture._obstacle_window = BaseObstacleWindow()
    capture.shapes = {"mesh": tuple(
        (name, shape, pin.SE3(np.eye(3), np.array(position, dtype=float)))
        for name, shape, position in (
            ("near", coal.Sphere(0.1), [0.5, 0, 0]),
            ("far", coal.Sphere(0.1), [3.5, 0, 0]),
            ("large", coal.Box(3., 3., 3.), [2., 0, 0]),
            ("floor", coal.Halfspace(np.array([0., 0., 1.]), 0.), [0, 0, 0]),
        )
    )}
    entry = SimpleNamespace(geometry_id="mesh", motion_class=GeometryMotionClass.STATIC)
    for center, expected in (
        ([0., 0., 0.], {"mesh/near", "mesh/large", "mesh/floor"}),
        ([4., 0., 0.], {"mesh/far", "mesh/large", "mesh/floor"}),
    ):
        parts = capture._obstacle_parts(
            entry, pin.SE3.Identity(), pin.SE3.Identity(), np.zeros(3), np.zeros(3),
            frozenset(), np.array(center),
        )
        assert {part.name for part in parts} == expected
    invalid_world_pose = pin.SE3(np.eye(3), np.array([np.nan, 0., 0.]))
    with pytest.raises(PluginContractError, match="transform must be finite"):
        capture._obstacle_parts(
            entry, invalid_world_pose, pin.SE3.Identity(), np.zeros(3), np.zeros(3),
            frozenset(), np.zeros(3),
        )


def contact_capture(geometry="recess_lip"):
    data = document()
    data["contact"]["geometry"] = geometry
    capture = object.__new__(WholeBodyCapture)
    capture.motion = decode_motion(data, "$.motion")
    capture.door_entity = "door"
    entry = SimpleNamespace(
        geometry_id=geometry, entity_id="door", link_id="panel-link-id",
        purpose=GeometryPurpose.COLLISION, inline=InlineBox((0.1, 0.1, 0.1)),
    )
    link = SimpleNamespace(link_id="panel-link-id", authored_name="panel", entity_id="door")
    view = SimpleNamespace(
        geometry_catalog=SimpleNamespace(entries=(entry,)), scene_catalog=SimpleNamespace(links=(link,))
    )
    return capture, view, entry, link


@pytest.mark.parametrize("geometry", ["handle", "recess_lip", "door_edge"])
def test_contact_link_is_derived_from_geometry_ownership_without_a_handle_name(geometry):
    capture, view, _entry, link = contact_capture(geometry)
    # Authored names need not be unique: the captured geometry owns an exact link ID.
    view.scene_catalog.links += (SimpleNamespace(link_id="other", authored_name="panel", entity_id="door"),)
    assert capture._contact_link(view) is link


@pytest.mark.parametrize("invalid", ["missing", "duplicate", "visual", "wrong_entity", "no_link", "wrong_link_owner"])
def test_contact_permission_rejects_ambiguous_or_unowned_geometry(invalid):
    capture, view, entry, link = contact_capture()
    if invalid == "missing":
        view.geometry_catalog.entries = ()
    elif invalid == "duplicate":
        view.geometry_catalog.entries += (entry,)
    elif invalid == "visual":
        entry.purpose = GeometryPurpose.VISUAL
    elif invalid == "wrong_entity":
        entry.entity_id = "another-door"
    elif invalid == "no_link":
        entry.link_id = None
    else:
        link.entity_id = "another-door"
    with pytest.raises(PluginContractError, match="contact"):
        capture._contact_link(view)


def test_contact_cannot_exempt_an_entire_compound_panel():
    capture, view, entry, _link = contact_capture()
    entry.inline = InlineCompound((InlineCompoundPart(
        "panel-and-recess", GeometryLocalPose((0, 0, 0), (0, 0, 0, 1)), (1, 1, 1), InlineBox((1, 1, 0.1)),
    ),))
    with pytest.raises(PluginContractError, match="non-compound"):
        capture._contact_link(view)


def test_scaled_box_and_rotated_cylinder_use_physical_dimensions():
    pytest.importorskip("fastsim_wholebody_qp")
    import numpy as np
    import pinocchio as pin

    box, _pose = _primitive(InlineBox((1, 2, 3)), (2, 1, 1), pin.SE3.Identity())
    np.testing.assert_allclose(box.halfSide, [1, 1, 1.5])
    _shape, pose = _primitive(InlineCylinder(0.1, 0.4, GeometryAxis.X), (1, 1, 1), pin.SE3.Identity())
    np.testing.assert_allclose(pose.rotation @ np.array([0.0, 0, 1]), [1, 0, 0], atol=1e-8)
    with pytest.raises(PluginContractError, match="uniform"):
        _primitive(InlineCylinder(0.1, 0.4, GeometryAxis.X), (2, 1, 1), pin.SE3.Identity())


@pytest.mark.parametrize("corrupt", [False, True])
def test_mesh_reads_verified_public_bytes_and_closes_resource(corrupt):
    pytest.importorskip("fastsim_wholebody_qp")
    import numpy as np

    vertices = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype="<f8")
    triangles = np.array([[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]], dtype="<u4")
    data = vertices.tobytes() + triangles.tobytes()
    schema = MeshResourceSchema(GeometryDType.FLOAT64, (4, 3), GeometryDType.UINT32, (4, 3))
    closed = []
    resource = SimpleNamespace(
        descriptor=SimpleNamespace(schema=schema, units="m", byte_size=len(data)),
        read=lambda offset, length: data[offset : offset + length],
        close=lambda: closed.append(True),
    )

    async def resolve(_ref):
        return resource

    lease = SimpleNamespace(
        view=SimpleNamespace(geometry_resources=(SimpleNamespace(geometry_id="mesh"),)), resolve_resource=resolve
    )
    entry = SimpleNamespace(
        inline=None,
        geometry_id="mesh",
        representation=GeometryRepresentation.TRIANGLE_MESH,
        scale_xyz=(1, 1, 1),
        sha256="0" * 64 if corrupt else hashlib.sha256(data).hexdigest(),
    )
    capture = object.__new__(WholeBodyCapture)
    if corrupt:
        with pytest.raises(PluginContractError, match="digest"):
            asyncio.run(capture._shape(lease, entry))
    else:
        shapes = asyncio.run(capture._shape(lease, entry))
        assert len(shapes) == 1
        shapes[0][1].computeLocalAABB()
        np.testing.assert_allclose(shapes[0][1].aabb_local.max_, [1, 1, 1])
    assert closed == [True]


def test_push_geometry_uses_the_same_strict_ownership_boundary():
    capture, view, entry, link = contact_capture()
    push = SimpleNamespace(**{**vars(entry), "geometry_id": "inside-panel"})
    view.geometry_catalog.entries += (push,)
    assert capture._contact_link(view, "inside-panel") is link
    push.entity_id = "door-frame"
    with pytest.raises(PluginContractError, match="contact"):
        capture._contact_link(view, "inside-panel")


@pytest.mark.parametrize("failure", [None, "digest", "identity", "span", "count", "cancel"])
def test_mesh_batch_is_bounded_verified_and_closed(monkeypatch, failure):
    import numpy as np
    from fastsim.api.geometry import GeometryResourceReadResult

    from fastsim_plugin_mission import _wholebody_fastsim as module

    # Each mesh spans more than one provider batch.
    monkeypatch.setattr(module, "GEOMETRY_RESOURCE_BATCH_READ_LIMIT_BYTES", 100)
    vertices = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype="<f8")
    triangles = np.array([[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]], dtype="<u4")
    data = vertices.tobytes() + triangles.tobytes()
    schema = MeshResourceSchema(GeometryDType.FLOAT64, (4, 3), GeometryDType.UINT32, (4, 3))
    entries = tuple(SimpleNamespace(
        geometry_id=name, sha256=hashlib.sha256(data).hexdigest(),
        representation=GeometryRepresentation.TRIANGLE_MESH, scale_xyz=(1, 1, 1),
    ) for name in ("mesh-a", "mesh-b"))
    descriptors = tuple(SimpleNamespace(
        geometry_id=entry.geometry_id, sha256=entry.sha256, schema=schema, units="m", byte_size=len(data),
    ) for entry in entries)
    if failure == "identity":
        descriptors[0].geometry_id = "wrong"
    reads, closed = [], []

    def read_many(requests, *, max_total_bytes):
        assert sum(request.length for request in requests) == max_total_bytes <= 100
        reads.append(requests)
        results = []
        for request in requests:
            raw = data[request.offset:request.offset + request.length]
            if failure == "digest":
                raw = bytes(len(raw))
            if failure == "span":
                results.append(SimpleNamespace(request=request, data=raw[:-1]))
            else:
                results.append(GeometryResourceReadResult(request, raw))
        return () if failure == "count" else tuple(results)

    batch = SimpleNamespace(descriptors=descriptors, read_many=read_many, close=lambda: closed.append(True))
    refs = tuple(SimpleNamespace(geometry_id=entry.geometry_id) for entry in entries)

    async def resolve_many(requested):
        assert requested == refs
        return batch

    async def unused_lease_method(*_args, **_kwargs):
        raise AssertionError("mesh reading must not call other lease operations")

    lease = SimpleNamespace(
        view=SimpleNamespace(geometry_resources=refs), resolve_many=resolve_many,
        expires_at_monotonic_ns=1, heartbeat=unused_lease_method, resolve_resource=unused_lease_method,
        revalidate=unused_lease_method, close=unused_lease_method,
    )
    capture = object.__new__(WholeBodyCapture)
    if failure == "cancel":
        async def cancel_read(*_args):
            raise asyncio.CancelledError

        monkeypatch.setattr(capture, "_read_mesh_batch", cancel_read)
    if failure:
        expected = asyncio.CancelledError if failure == "cancel" else PluginContractError
        with pytest.raises(expected):
            asyncio.run(capture._mesh_shapes(lease, entries))
    else:
        shapes = asyncio.run(capture._mesh_shapes(lease, entries))
        assert set(shapes) == {"mesh-a", "mesh-b"}
        assert len(reads) > 1
        for value in shapes.values():
            value[0][1].computeLocalAABB()
            np.testing.assert_allclose(value[0][1].aabb_local.max_, [1, 1, 1])
    assert closed == [True]


def cavity_mesh():
    import numpy as np

    vertices, triangles = [], []
    # Three closed slabs forming a U, stored in ONE mesh resource.
    faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
             (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    for center, half in [((-.4, 0, 0), (.05, .45, .5)), ((.4, 0, 0), (.05, .45, .5)),
                         ((0, .4, 0), (.35, .05, .5))]:
        start = len(vertices)
        vertices.extend(np.array(center) + np.array(half) * np.array([x, y, z])
                        for x in (-1, 1) for y in (-1, 1) for z in (-1, 1))
        triangles.extend(tuple(start + i for i in face) for face in faces)
    return np.asarray(vertices, dtype='<f8'), np.asarray(triangles, dtype='<u4')


def captured_mesh(vertices, triangles, representation):
    data = vertices.tobytes() + triangles.tobytes()
    schema = MeshResourceSchema(GeometryDType.FLOAT64, vertices.shape, GeometryDType.UINT32, triangles.shape)
    resource = SimpleNamespace(
        descriptor=SimpleNamespace(schema=schema, units='m', byte_size=len(data)),
        read=lambda offset, length: data[offset:offset + length], close=lambda: None,
    )

    async def resolve(_ref):
        return resource

    lease = SimpleNamespace(view=SimpleNamespace(geometry_resources=(SimpleNamespace(geometry_id='mesh'),)),
                            resolve_resource=resolve)
    entry = SimpleNamespace(inline=None, geometry_id='mesh', representation=representation,
                            scale_xyz=(1, 1, 1), sha256=hashlib.sha256(data).hexdigest())
    capture = object.__new__(WholeBodyCapture)
    return asyncio.run(capture._shape(lease, entry))[0][1]


def test_triangle_mesh_preserves_cavity_and_detects_slab_overlap():
    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp.model import distance

    vertices, triangles = cavity_mesh()
    mesh = captured_mesh(vertices, triangles, GeometryRepresentation.TRIANGLE_MESH)
    hull = captured_mesh(vertices, triangles, GeometryRepresentation.CONVEX_MESH)
    assert isinstance(mesh, coal.BVHModelOBBRSS)
    assert not isinstance(hull, coal.BVHModelOBBRSS)
    sphere, origin = coal.Sphere(.03), pin.SE3.Identity()
    assert distance(sphere, origin, mesh, origin)[0] == pytest.approx(.32)
    assert distance(sphere, origin, hull, origin)[0] < 0  # Regression: the old adapter filled this void.
    near = pin.SE3(np.eye(3), np.array([-.30, 0., 0.]))
    assert distance(sphere, near, mesh, origin)[0] == pytest.approx(.02)
    overlap = pin.SE3(np.eye(3), np.array([-.34, 0., 0.]))
    assert distance(sphere, overlap, mesh, origin)[0] < 0


@pytest.mark.parametrize('representation', [GeometryRepresentation.SDF, GeometryRepresentation.VOXEL])
def test_mesh_does_not_mislabel_other_representations(representation):
    with pytest.raises(PluginContractError, match='representation'):
        captured_mesh(*cavity_mesh(), representation)


def test_mesh_batch_requires_the_public_batch_capture_extension():
    import asyncio
    from types import SimpleNamespace

    from fastsim.plugins import PluginContractError

    capture = object.__new__(WholeBodyCapture)
    with pytest.raises(PluginContractError, match="public batch capture lease"):
        asyncio.run(capture._mesh_shapes(SimpleNamespace(), ()))
