import asyncio
import hashlib
from dataclasses import replace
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

from ..task.test_revolute_door_motion import document, secondary_document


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


@pytest.fixture
def coherent_door_capture(tmp_path):
    """A real URDF and a coherent public scene view, without a simulator."""
    pytest.importorskip("fastsim_wholebody_qp")
    from fastsim.api.frames import FrameKind

    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig

    urdf = tmp_path / "capture-robot.urdf"
    urdf.write_text("""<robot name="capture-robot">
      <link name="base"><collision><geometry><box size=".2 .2 .2"/></geometry></collision></link>
      <link name="right"><collision><geometry><box size=".1 .1 .1"/></geometry></collision></link>
      <link name="left"><collision><geometry><box size=".1 .1 .1"/></geometry></collision></link>
      <joint name="right_x" type="prismatic"><parent link="base"/><child link="right"/>
        <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <joint name="left_fixed" type="fixed"><parent link="base"/><child link="left"/>
        <origin xyz="0 .3 0"/></joint></robot>""")
    data = document()
    data["secondary_ee"] = secondary_document()
    data["secondary_ee"]["target"]["pose"].update(frame="object_link", object="door", link="panel")
    data["handoff"] = {"pull_effector": "right_tip", "push_effector": "left_tip", "push_geometry": "panel_surface"}
    motion = decode_motion(data, "$.motion")
    config = WholeBodyQPConfig(str(urdf), "right", tool_frames=("right", "left"))
    capture = WholeBodyCapture(config, motion, "robot", "door", "base")

    def pose(x, y=-2., z=0.):
        return SimpleNamespace(frame_id="world", xyz_m=(x, y, z), quat_xyzw=(0., 0., 0., 1.))

    def link(name, entity, authored):
        return SimpleNamespace(link_id=name, entity_id=entity, authored_name=authored, frame_id=f"frame-{name}")

    def geometry(name, entity, link_id, size, *, dynamic=False):
        return SimpleNamespace(
            geometry_id=name, entity_id=entity, link_id=link_id, purpose=GeometryPurpose.COLLISION,
            inline=InlineBox(size), scale_xyz=(1., 1., 1.), representation=GeometryRepresentation.BOX,
            motion_class=GeometryMotionClass.DYNAMIC if dynamic else GeometryMotionClass.STATIC,
        )

    links = tuple(link(f"robot-{name}", "robot", name) for name in ("base", "right", "left"))
    links += (link("door-panel", "door", "panel"),)
    robot_joint = SimpleNamespace(joint_id="robot-joint", authored_name="right_x", position_unit="m")
    door_joint = SimpleNamespace(joint_id="door-joint", authored_name="hinge", position_unit="rad",
                                 joint_type="revolute", lower=-2., upper=2., child_link_id="door-panel",
                                 parent_link_id="body",
                                 axis_frame_id="hinge-axis", axis_xyz=(0., 0., 1.))
    far_id = "geometry.environment.873a"
    entries = tuple(geometry(f"robot-geometry-{name}", "robot", f"robot-{name}",
                             (.2, .2, .2) if name == "base" else (.1, .1, .1), dynamic=True)
                    for name in ("base", "right", "left"))
    entries += (geometry(motion.contact.geometry, "door", "door-panel", (.1, .1, .1), dynamic=True),
                geometry(motion.handoff.push_geometry, "door", "door-panel", (.6, .04, .8), dynamic=True),
                geometry(far_id, "environment", None, (.2, .2, .2)))
    twist = SimpleNamespace(frame_id="world", linear_m_s=(0., 0., 0.), angular_rad_s=(0., 0., 0.))
    link_poses = (pose(10.), pose(10.), pose(10., -1.7), pose(10.7, z=.8))
    view = SimpleNamespace(
        run_id="run", generation=1, plan_digest="a" * 64,
        frame_catalog=SimpleNamespace(frames=(SimpleNamespace(frame_id="world", kind=FrameKind.WORLD),)),
        frame_transforms=(SimpleNamespace(source_frame="hinge-axis", target_frame="world",
                                          target_T_source=pose(10.6, z=.8)),),
        scene_catalog=SimpleNamespace(links=links, articulations=(
            SimpleNamespace(entity_id="robot", joints=(robot_joint,)),
            SimpleNamespace(entity_id="door", joints=(door_joint,)),
        )),
        scene_state=SimpleNamespace(
            link_states=tuple(SimpleNamespace(link_id=item.link_id, pose=value, twist=twist)
                              for item, value in zip(links, link_poses, strict=True)),
            articulation_states=(
                SimpleNamespace(entity_id="robot", joint_ids=("robot-joint",), positions=(0.,), position_units=("m",)),
                SimpleNamespace(entity_id="door", joint_ids=("door-joint",), positions=(0.,), position_units=("rad",)),
            ), entity_states=(),
        ),
        geometry_catalog=SimpleNamespace(entries=entries),
        geometry_transforms=SimpleNamespace(transforms=tuple(
            SimpleNamespace(geometry_id=item.geometry_id, world_pose=value)
            for item, value in zip(entries, (*link_poses[:3], pose(10.7, z=.8), pose(10.7, z=.8), pose(15., z=.5)),
                                   strict=True)
        )),
        observation_ref=SimpleNamespace(sim_time_s=1.),
    )
    asyncio.run(capture.prepare(SimpleNamespace(view=view)))
    return capture, view, far_id


def test_serial_state_preserves_ordinary_far_scene_geometry_before_robot_window(coherent_door_capture):
    import numpy as np

    capture, view, far_id = coherent_door_capture
    supported = capture.state(view)
    assert far_id not in {item.name for item in supported.obstacles}
    assert {item.name for item in supported.obstacles} == {
        capture.motion.contact.geometry, capture.motion.handoff.push_geometry,
    }
    motion = replace(capture.motion, handoff=replace(capture.motion.handoff, order="release_then_enter"))
    capture.begin_motion(motion, ())
    serial = capture.state(view)
    far, = [item for item in serial.obstacles if item.name == far_id]
    np.testing.assert_allclose(far.pose.translation, [5., 0., .5])
    np.testing.assert_allclose(serial.world_filter_center, np.zeros(3))
    assert not far.allowed_frames
    assert far_id not in {motion.contact.geometry, motion.handoff.push_geometry}
    assert len(serial.obstacles) == len(supported.obstacles) + 1
    # Switching only the policy restores the bounded supported-transfer view.
    capture.begin_motion(replace(motion, handoff=replace(motion.handoff, order="support_then_release")), ())
    assert far_id not in {item.name for item in capture.state(view).obstacles}


def test_single_grasp_preserves_full_scene_but_panel_push_keeps_its_capture_policy(coherent_door_capture):
    capture, view, far_id = coherent_door_capture
    motion = replace(capture.motion, handoff=None, secondary_ee=None, secondary_frame=None)
    capture.begin_motion(motion, ())
    assert far_id in {item.name for item in capture.state(view).obstacles}
    capture.begin_motion(replace(motion, contact=replace(motion.contact, mode="push")), ())
    assert far_id not in {item.name for item in capture.state(view).obstacles}


def test_robot_collision_exemption_reaches_qp_and_resets_on_next_motion(coherent_door_capture):
    from fastsim_wholebody_qp import WholeBodyQP

    capture, view, far_id = coherent_door_capture
    motion = replace(capture.motion, handoff=None, secondary_ee=None, secondary_frame=None)
    # Separate the robot's moving hand from its base; place a held object
    # overlapping the hand and an ordinary obstacle just outside the hand.
    view.scene_state.articulation_states[0].positions = (.4,)
    right_pose = SimpleNamespace(frame_id="world", xyz_m=(10.4, -2., 0.), quat_xyzw=(0., 0., 0., 1.))
    view.scene_state.link_states[1].pose = right_pose
    view.geometry_transforms.transforms[1].world_pose = right_pose
    payload_pose = SimpleNamespace(**{**vars(right_pose), "xyz_m": (10.47, -2., 0.)})
    template = view.geometry_catalog.entries[-1]
    payload = SimpleNamespace(**{**vars(template), "entity_id": "objects.milk", "geometry_id": "milk-body",
                                 "inline": InlineBox((.06, .06, .06)),
                                 "motion_class": GeometryMotionClass.DYNAMIC})
    cap = SimpleNamespace(**{**vars(payload), "geometry_id": "milk-cap"})
    other = SimpleNamespace(**{**vars(payload), "entity_id": "objects.other", "geometry_id": "other-body"})
    other_pose = SimpleNamespace(**{**vars(right_pose), "xyz_m": (10.54, -2., 0.)})
    entries = (payload, cap, other)
    view.geometry_catalog.entries += entries
    view.geometry_transforms.transforms += tuple(
        SimpleNamespace(geometry_id=entry.geometry_id, world_pose=pose)
        for entry, pose in zip(entries, (payload_pose, payload_pose, other_pose), strict=True)
    )
    twist = view.scene_state.link_states[1].twist
    view.scene_state.entity_states = (
        SimpleNamespace(entity_id="objects.milk", pose=payload_pose, twist=twist),
        SimpleNamespace(entity_id="objects.other", pose=other_pose, twist=twist),
    )
    capture.begin_motion(motion, ())
    asyncio.run(capture.prepare(SimpleNamespace(view=view)))
    default = capture.state(view)
    solver = WholeBodyQP(capture.robot, 0, obstacle_capacity=16)
    try:
        q = capture.robot.configuration(default.positions)
        target = capture.robot.pose("right")
        before = solver.step(q, obstacles=default.obstacles, frame_targets={"right": target})
        assert before.distances["milk-body"] < 0
        assert before.distances["milk-cap"] < 0
        carrying = replace(motion, robot_collision_exempt_objects=("milk",))
        capture.begin_motion(carrying, (), robot_collision_exempt_entities=("objects.milk",))
        # Same cached catalog: the permission must still change immediately.
        asyncio.run(capture.prepare(SimpleNamespace(view=view)))
        exempt = capture.state(view)
        frames = frozenset({"base", "right", "left"})
        for obstacle in exempt.obstacles:
            if obstacle.name in {"milk-body", "milk-cap"}:
                assert obstacle.allowed_frames == frames
            elif obstacle.name in {far_id, "other-body"}:
                assert not obstacle.allowed_frames
        assert len(exempt.obstacles) == len(default.obstacles)
        assert exempt.obstacles[0].allowed_frames == default.obstacles[0].allowed_frames
        after = solver.step(q, obstacles=exempt.obstacles, frame_targets={"right": target})
        assert after.velocity is not None
        assert "milk-body" not in after.distances and "milk-cap" not in after.distances
        assert after.distances["other-body"] == pytest.approx(before.distances["other-body"])
        assert after.distances["self"] == pytest.approx(before.distances["self"])
        assert after.active_constraints < before.active_constraints
        capture.begin_motion(motion, ())
        asyncio.run(capture.prepare(SimpleNamespace(view=view)))
        restored = solver.step(q, obstacles=capture.state(view).obstacles, frame_targets={"right": target})
        assert restored.distances["milk-body"] == pytest.approx(before.distances["milk-body"])
        assert restored.active_constraints == before.active_constraints
    finally:
        solver.close()


@pytest.mark.parametrize("entity", ["robot", "door"])
def test_robot_collision_exemption_cannot_hide_robot_or_door_through_alias(coherent_door_capture, entity):
    capture, _, _ = coherent_door_capture
    motion = replace(capture.motion, robot_collision_exempt_objects=("alias",))
    with pytest.raises(PluginContractError, match="robot or door entity"):
        capture.begin_motion(motion, (), robot_collision_exempt_entities=(entity,))


def test_robot_collision_exemption_requires_resolved_collidable_entity(coherent_door_capture):
    capture, view, _ = coherent_door_capture
    motion = replace(capture.motion, robot_collision_exempt_objects=("milk",))
    with pytest.raises(PluginContractError, match="resolved object aliases"):
        capture.begin_motion(motion, ())
    capture.begin_motion(motion, (), robot_collision_exempt_entities=("missing",))
    with pytest.raises(PluginContractError, match="no collision geometry"):
        asyncio.run(capture.prepare(SimpleNamespace(view=view)))
    with pytest.raises(PluginContractError, match="no collision geometry"):
        capture.state(view)


@pytest.mark.parametrize("shelf_joint", ["fixed", "prismatic"])
def test_moving_door_inventory_uses_fixed_descendants_and_expanded_parts(coherent_door_capture, shelf_joint):
    import asyncio

    import coal
    import pinocchio as pin

    capture, view, far_id = coherent_door_capture
    capture.begin_motion(replace(capture.motion, handoff=replace(
        capture.motion.handoff, order="release_then_enter")), ())
    panel = view.scene_catalog.links[-1]
    panel_state = view.scene_state.link_states[-1]
    extra_links = tuple(SimpleNamespace(link_id=name, entity_id="door", authored_name=name,
                                        frame_id=f"frame-{name}")
                        for name in ("shelf", "nested", "other-door"))
    view.scene_catalog.links += extra_links
    # Deliberately list a grandchild before its parent. A sibling door is outside
    # the selected subtree; an articulated shelf has an unknown future path.
    view.scene_catalog.articulations[-1].joints += (
        SimpleNamespace(authored_name="nested-mount", child_link_id="nested", parent_link_id="shelf",
                        joint_type="fixed"),
        SimpleNamespace(authored_name="other-hinge", child_link_id="other-door", parent_link_id="body",
                        joint_type="revolute"),
        SimpleNamespace(authored_name="shelf-mount", child_link_id="shelf", parent_link_id=panel.link_id,
                        joint_type=shelf_joint),
    )
    view.scene_state.link_states += tuple(SimpleNamespace(
        link_id=item.link_id, pose=panel_state.pose, twist=panel_state.twist) for item in extra_links)
    template = view.geometry_catalog.entries[-2]
    extras = tuple(SimpleNamespace(**{**vars(template), "geometry_id": f"collision-{item.link_id}",
                                     "link_id": item.link_id}) for item in extra_links)
    view.geometry_catalog.entries += extras
    view.geometry_transforms.transforms += tuple(SimpleNamespace(
        geometry_id=item.geometry_id, world_pose=panel_state.pose) for item in extras)
    asyncio.run(capture.prepare(SimpleNamespace(view=view)))
    capture.shapes["collision-nested"] = tuple(
        (suffix, coal.Box(.1, .1, .1), pin.SE3.Identity()) for suffix in ("part-a", "part-b"))
    if shelf_joint != "fixed":
        with pytest.raises(PluginContractError, match="movable descendant"):
            capture.state(view)
        return
    state = capture.state(view)
    assert set(capture.swept_obstacle_names) == {
        capture.motion.contact.geometry, capture.motion.handoff.push_geometry,
        "collision-shelf", "collision-nested/part-a", "collision-nested/part-b",
    }
    assert {"collision-other-door", far_id} <= {item.name for item in state.obstacles}
    assert not {"collision-other-door", far_id} & set(capture.swept_obstacle_names)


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


def test_full_trajectory_includes_quiet_articulated_door_child_but_not_sibling(coherent_door_capture):
    capture, view, _ = coherent_door_capture
    capture.config = replace(capture.config, full_trajectory_duration_s=20.)
    capture.begin_motion(replace(capture.motion, handoff=None, secondary_ee=None, secondary_frame=None), ())
    panel = view.scene_catalog.links[-1]; parent_state = view.scene_state.link_states[-1]
    extras = tuple(SimpleNamespace(link_id=n, entity_id='door', authored_name=n, frame_id=f'frame-{n}')
                   for n in ('knob', 'sibling'))
    view.scene_catalog.links += extras
    view.scene_catalog.articulations[-1].joints += tuple(SimpleNamespace(
        authored_name=f'{n}-hinge', child_link_id=n,
        parent_link_id=panel.link_id if n=='knob' else 'body', joint_type='revolute')
        for n in ('knob', 'sibling'))
    world_twist = SimpleNamespace(frame_id='world', linear_m_s=(0., .02, 0.), angular_rad_s=(0., 0., .1))
    parent_state.twist = world_twist
    view.scene_state.link_states += tuple(SimpleNamespace(link_id=e.link_id,
        pose=parent_state.pose, twist=world_twist) for e in extras)
    template=view.geometry_catalog.entries[-2]
    geometries=tuple(SimpleNamespace(**{**vars(template),'geometry_id':f'geometry-{e.link_id}',
                                       'link_id':e.link_id}) for e in extras)
    view.geometry_catalog.entries += geometries
    view.geometry_transforms.transforms += tuple(SimpleNamespace(geometry_id=e.geometry_id,
        world_pose=parent_state.pose) for e in geometries)
    asyncio.run(capture.prepare(SimpleNamespace(view=view)))
    state=capture.state(view)
    assert 'geometry-knob' in capture.swept_obstacle_names
    assert 'geometry-sibling' not in capture.swept_obstacle_names
    assert {'geometry-knob','geometry-sibling'} <= {o.name for o in state.obstacles}
    view.scene_state.link_states[-2].twist=SimpleNamespace(frame_id='world',linear_m_s=(0.,.03,0.),angular_rad_s=(0.,0.,.1))
    with pytest.raises(PluginContractError,match='moves independently'):
        capture.state(view)
