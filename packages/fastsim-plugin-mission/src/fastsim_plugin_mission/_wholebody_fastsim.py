"""Translate coherent public FastSim captures to the standalone QP model.

No simulator implementation, USD stage or backend handle is accessed here.
"""

from __future__ import annotations

import hashlib
from collections.abc import Mapping
from pathlib import Path
from typing import Any, cast

from fastsim.api.frames import FrameKind
from fastsim.api.geometry import (
    GeometryCatalogEntry,
    GeometryMotionClass,
    GeometryPurpose,
    GeometryRepresentation,
    InlineBox,
    InlineCapsule,
    InlineCompound,
    InlineCylinder,
    InlineHalfspace,
    InlineSphere,
    MeshResourceSchema,
)
from fastsim.api.planning import PlanningCaptureLease, PlanningCaptureView
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.task.motions.models import RevoluteDoorMotion
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.core.models import Transform
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyState

from .task.planar import PlanarMapping


def native_pose(pose: Any) -> Any:
    import numpy as np
    import pinocchio as pin

    quat = np.asarray(pose.quat_xyzw, dtype=float)
    quat /= np.linalg.norm(quat)
    return pin.SE3(pin.Quaternion(quat).matrix(), np.asarray(pose.xyz_m))


def model_transform(pose: Any) -> Transform:
    """Convert the aligned model pose to the shared pose-chain representation."""
    import pinocchio as pin

    x, y, z, w = (float(item) for item in pin.Quaternion(pose.rotation).coeffs())
    px, py, pz = (float(item) for item in pose.translation)
    return Transform((px, py, pz), (w, x, y, z))


def _one(items: list[Any], label: str) -> Any:
    if len(items) != 1:
        raise PluginContractError(f"wholebody capture requires one {label}; found {len(items)}")
    return items[0]


class WholeBodyCapture:
    def __init__(
        self, config: WholeBodyQPConfig, motion: RevoluteDoorMotion, robot_entity: str, door_entity: str,
        reference_link: str,
    ) -> None:
        from fastsim_wholebody_qp import RobotModel

        self.reference_link = reference_link
        self.config, self.motion = config, motion
        self.robot_entity, self.door_entity = robot_entity, door_entity
        self.robot = RobotModel(Path(config.urdf_path), tool_frames=config.tool_frames)
        if not self.robot.model.existFrame(reference_link):
            raise PluginContractError("robot.reference_link is absent from the URDF")
        self.entries: tuple[GeometryCatalogEntry, ...] | None = None
        self.shapes: dict[str, tuple[tuple[str, Any, Any], ...]] = {}
        self.identity: tuple[str, int, str] | None = None
        self.root: Any = None
        self._planar_joints: tuple[str, ...] = ()
        self._planar_mapping: PlanarMapping | None = None

    def begin_motion(self, motion: RevoluteDoorMotion, planar_joints: tuple[str, ...]) -> None:
        """Freeze a new numeric base anchor without rebuilding kinematics or geometry."""
        self.motion = motion
        self._planar_joints = planar_joints
        self._planar_mapping = None
        self.root = None

    def solver_positions(self, positions: Mapping[str, float]) -> dict[str, float]:
        if not self._planar_joints:
            return dict(positions)
        row = tuple(positions[name] for name in self._planar_joints)
        if self._planar_mapping is None:
            self._planar_mapping = PlanarMapping(cast(tuple[float, float, float], row))
        local = self._planar_mapping.to_local(row)
        return {**positions, **dict(zip(self._planar_joints, local, strict=True))}

    def physical_positions(self, positions: Mapping[str, float]) -> dict[str, float]:
        if not self._planar_joints:
            return dict(positions)
        if self._planar_mapping is None:
            raise PluginContractError("wholebody control requires a captured planar anchor")
        local = tuple(positions[name] for name in self._planar_joints)
        physical = self._planar_mapping.to_parent(local)
        return {**positions, **dict(zip(self._planar_joints, physical, strict=True))}

    async def prepare(self, lease: PlanningCaptureLease) -> None:
        view = lease.view
        catalog = view.geometry_catalog
        if catalog is None or view.geometry_transforms is None:
            raise PluginContractError("revolute_door requires a collision-aware planning capture")
        identity = (view.run_id, view.generation, view.plan_digest)
        if self.identity is not None and identity != self.identity:
            raise PluginContractError("revolute_door capture generation or plan changed")
        entries = tuple(
            item
            for item in catalog.entries
            if item.entity_id != self.robot_entity and item.purpose is GeometryPurpose.COLLISION
        )
        self._contact_link(view)
        if self.motion.handoff is not None:
            self._contact_link(view, self.motion.handoff.push_geometry)
        if entries == self.entries:
            return
        # Static contact exclusions cannot exempt a moving panel or a whole door.
        for name in self.config.allowed_static_contacts:
            entry = _one([item for item in entries if item.geometry_id == name], "static contact geometry")
            if entry.motion_class is not GeometryMotionClass.STATIC or entry.entity_id == self.door_entity:
                raise PluginContractError("static contact permission cannot exempt dynamic or door geometry")
        previous = {} if self.entries is None else {entry.geometry_id: entry for entry in self.entries}
        updated = dict(self.shapes)
        for entry in entries:
            if previous.get(entry.geometry_id) != entry:
                updated[entry.geometry_id] = await self._shape(lease, entry)
        live = {entry.geometry_id for entry in entries}
        self.shapes = {key: value for key, value in updated.items() if key in live}
        self.entries, self.identity = entries, identity

    def _contact_link(self, view: PlanningCaptureView, geometry: str | None = None) -> Any:
        """Validate ownership of the collider selected only for contact permission."""
        if view.geometry_catalog is None:
            raise PluginContractError("door contact requires a collision geometry catalog")
        contact = _one(
            [
                entry for entry in view.geometry_catalog.entries
                if entry.geometry_id == (geometry or self.motion.contact.geometry)
                and entry.purpose is GeometryPurpose.COLLISION
            ],
            "contact geometry",
        )
        if contact.entity_id != self.door_entity or isinstance(contact.inline, InlineCompound):
            raise PluginContractError("door contact must select one non-compound collision geometry on the door")
        return _one(
            [
                link for link in view.scene_catalog.links
                if link.link_id == contact.link_id and link.entity_id == self.door_entity
            ],
            "contact geometry owning link",
        )

    async def _shape(
        self, lease: PlanningCaptureLease, entry: GeometryCatalogEntry
    ) -> tuple[tuple[str, Any, Any], ...]:
        import coal
        import numpy as np
        import pinocchio as pin

        if entry.inline is not None:
            if isinstance(entry.inline, InlineCompound):
                if entry.scale_xyz != (1.0, 1.0, 1.0):
                    raise PluginContractError("scaled compounds require an explicit supported geometry representation")
                return tuple(
                    (part.part_id, *_primitive(part.primitive, part.scale_xyz, native_pose(part.local_pose)))
                    for part in entry.inline.parts
                )
            return (("", *_primitive(entry.inline, entry.scale_xyz, pin.SE3.Identity())),)
        if entry.representation not in (GeometryRepresentation.TRIANGLE_MESH, GeometryRepresentation.CONVEX_MESH):
            raise PluginContractError(f"unsupported wholebody mesh representation: {entry.representation}")
        ref = _one(
            [item for item in lease.view.geometry_resources if item.geometry_id == entry.geometry_id], "mesh resource"
        )
        resource = await lease.resolve_resource(ref)
        try:
            descriptor = resource.descriptor
            schema = descriptor.schema
            if not isinstance(schema, MeshResourceSchema):
                raise PluginContractError(f"unsupported wholebody geometry resource: {entry.representation}")
            if descriptor.units != "m" or descriptor.byte_size > 256 * 1024 * 1024:
                raise PluginContractError("mesh must use metres and stay within the 256 MiB resource budget")
            chunks = []
            for offset in range(0, descriptor.byte_size, 1024 * 1024):
                chunks.append(resource.read(offset, min(1024 * 1024, descriptor.byte_size - offset)))
            data = b"".join(chunks)
            if len(data) != descriptor.byte_size or hashlib.sha256(data).hexdigest() != entry.sha256:
                raise PluginContractError("wholebody mesh byte count or digest mismatch")
            vertices = np.frombuffer(
                data[: schema.vertex_byte_size], dtype=np.dtype(schema.vertex_dtype.value).newbyteorder("<")
            )
            vertices = vertices.reshape(schema.vertex_shape) * np.asarray(entry.scale_xyz)
            triangles = np.frombuffer(
                data[schema.index_byte_offset :], dtype=np.dtype(schema.index_dtype.value).newbyteorder("<")
            )
            triangles = triangles.reshape(schema.index_shape)
            if not np.all(np.isfinite(vertices)) or np.max(triangles) >= len(vertices):
                raise PluginContractError("wholebody mesh has invalid vertices or triangle indices")
            mesh = coal.BVHModelOBBRSS()
            points = coal.StdVec_Vec3s()
            faces = coal.StdVec_Triangle()
            points.extend(vertices)
            faces.extend(coal.Triangle(*(int(index) for index in face)) for face in triangles)
            mesh.beginModel(len(faces), len(points))
            mesh.addSubModel(points, faces)
            mesh.endModel()
            # Respect the captured representation: a hull would fill cavities
            # in refrigerator bodies, door shelves and recessed handles.
            if entry.representation is GeometryRepresentation.CONVEX_MESH:
                mesh.buildConvexHull(True, "Qt")
                return (("", mesh.convex, pin.SE3.Identity()),)
            return (("", mesh, pin.SE3.Identity()),)
        finally:
            resource.close()

    def state(self, view: PlanningCaptureView) -> WholeBodyState:
        import numpy as np
        import pinocchio as pin
        from fastsim_wholebody_qp import Obstacle

        if self.identity != (view.run_id, view.generation, view.plan_digest) or view.geometry_catalog is None:
            raise PluginContractError("wholebody revalidated capture changed generation or omitted geometry")
        entries = tuple(
            item
            for item in view.geometry_catalog.entries
            if item.entity_id != self.robot_entity and item.purpose is GeometryPurpose.COLLISION
        )
        if entries != self.entries:
            raise PluginContractError("wholebody geometry changed during revalidation")

        worlds = {item.frame_id for item in view.frame_catalog.frames if item.kind is FrameKind.WORLD}
        world = _one(list(worlds), "world frame")
        link_states = {item.link_id: item for item in view.scene_state.link_states}
        links = {item.link_id: item for item in view.scene_catalog.links}
        world_frames: dict[str, Any] = {world: pin.SE3.Identity()}
        for item in view.frame_transforms:
            if item.target_frame == world:
                world_frames[item.source_frame] = native_pose(item.target_T_source)

        def link_pose(link_id: str) -> Any:
            state = link_states.get(link_id)
            if state is not None and state.pose.frame_id == world:
                return native_pose(state.pose)
            frame = links[link_id].frame_id
            if frame not in world_frames:
                raise PluginContractError(f"missing captured world link transform: {link_id}")
            return world_frames[frame]

        physical = _one(
            [item for item in view.scene_state.articulation_states if item.entity_id == self.robot_entity],
            "robot state",
        )
        articulation = _one(
            [item for item in view.scene_catalog.articulations if item.entity_id == self.robot_entity],
            "robot articulation",
        )
        by_id = {item.joint_id: item for item in articulation.joints}
        positions = {
            by_id[name].authored_name: value for name, value in zip(physical.joint_ids, physical.positions, strict=True)
        }
        for name, unit in zip(physical.joint_ids, physical.position_units, strict=True):
            if unit != by_id[name].position_unit:
                raise PluginContractError("wholebody physical joint units disagree with the catalog")
        positions = self.solver_positions(positions)
        q = self.robot.configuration(positions)
        self.robot.update(q)
        reference = _one(
            [
                item
                for item in links.values()
                if item.entity_id == self.robot_entity and item.authored_name == self.reference_link
            ],
            "robot reference link",
        )
        reference_state = link_states.get(reference.link_id)
        if reference_state is None or reference_state.pose.frame_id != world:
            raise PluginContractError("reference_link requires a measured world physical base link pose")
        measured_reference = native_pose(reference_state.pose)
        root = measured_reference * self.robot.pose(self.reference_link).inverse()
        if self.root is not None:
            error = pin.log6(self.root.inverse() * root).vector
            if (
                np.linalg.norm(error[:3]) > self.config.alignment_tolerance_m
                or np.linalg.norm(error[3:]) > self.config.alignment_tolerance_rad
            ):
                raise PluginContractError("wholebody model root alignment changed")
        else:
            self.root = root
        filter_center = root.actInv(measured_reference.translation)
        # Verify every collision-bearing link, not only the primary end effector.
        model_frames = {self.robot.model.frames[obj.parentFrame].name for obj in self.robot.geometry.geometryObjects}
        for geometry in view.geometry_catalog.entries:
            if (
                geometry.entity_id == self.robot_entity
                and geometry.purpose is GeometryPurpose.COLLISION
                and (geometry.link_id not in links or links[geometry.link_id].authored_name not in model_frames)
            ):
                raise PluginContractError("captured robot collision geometry has no modeled collision-bearing link")
        for name in model_frames:
            link = _one(
                [item for item in links.values() if item.entity_id == self.robot_entity and item.authored_name == name],
                f"robot collision link {name}",
            )
            error = pin.log6((root * self.robot.pose(name)).inverse() * link_pose(link.link_id)).vector
            if (
                np.linalg.norm(error[:3]) > self.config.alignment_tolerance_m
                or np.linalg.norm(error[3:]) > self.config.alignment_tolerance_rad
            ):
                raise PluginContractError(f"wholebody URDF/capture frame mismatch: {name}")
        door_art = _one(
            [item for item in view.scene_catalog.articulations if item.entity_id == self.door_entity],
            "door articulation",
        )
        joint = _one([item for item in door_art.joints if item.authored_name == self.motion.door.joint], "door joint")
        if joint.joint_type != "revolute" or joint.position_unit != "rad":
            raise PluginContractError("revolute_door requires a physical revolute joint in radians")
        if joint.lower is not None and not joint.lower <= self.motion.door.target_angle_rad <= joint.upper:
            raise PluginContractError("door target angle exceeds physical joint limits")
        door_state = _one(
            [item for item in view.scene_state.articulation_states if item.entity_id == self.door_entity],
            "measured door joint state",
        )
        index = door_state.joint_ids.index(joint.joint_id)
        if door_state.position_units[index] != "rad" or joint.axis_frame_id not in world_frames:
            raise PluginContractError("door capture omitted a world axis transform or radian state")
        hinge = world_frames[joint.axis_frame_id]
        contact_links = [self._contact_link(view)]
        if self.motion.handoff is not None:
            assert self.motion.secondary_ee is not None
            contact_links.append(self._contact_link(view, self.motion.handoff.push_geometry))
            contact_links.append(_one([
                link for link in view.scene_catalog.links
                if link.entity_id == self.door_entity and link.authored_name == self.motion.secondary_ee.pose.link
            ], "secondary anchor link"))
        by_child = {item.child_link_id: item for item in door_art.joints}
        for contact_link in contact_links:
            child = contact_link.link_id
            visited = set()
            while child != joint.child_link_id:
                if child in visited or child not in by_child or by_child[child].joint_type != "fixed":
                    raise PluginContractError("contact link is not a fixed descendant of the selected hinge")
                visited.add(child)
                child = by_child[child].parent_link_id
        door_link = _one(
            [item for item in view.scene_catalog.links
             if item.entity_id == self.door_entity and item.link_id == joint.child_link_id],
            "door hinge child link",
        )
        transforms = view.geometry_transforms
        if transforms is None or self.entries is None:
            raise PluginContractError("wholebody geometry was not prepared")
        geometry_poses = {item.geometry_id: item.world_pose for item in transforms.transforms}
        obstacles = []
        entity_states = {item.entity_id: item for item in view.scene_state.entity_states}
        for entry in self.entries:
            pose = geometry_poses.get(entry.geometry_id)
            if pose is None or pose.frame_id != world:
                raise PluginContractError("missing wholebody world geometry transform")
            world_pose = native_pose(pose)
            angular, linear = np.zeros(3), np.zeros(3)
            if entry.motion_class is not GeometryMotionClass.STATIC:
                body = (
                    link_states.get(entry.link_id) if entry.link_id is not None else entity_states.get(entry.entity_id)
                )
                if body is None or body.twist.frame_id != world or body.pose.frame_id != world:
                    raise PluginContractError("moving geometry requires a coherent world body pose and twist")
                angular = np.asarray(body.twist.angular_rad_s)
                linear = np.asarray(body.twist.linear_m_s) + np.cross(
                    angular, world_pose.translation - np.asarray(body.pose.xyz_m)
                )
            allowed = (
                self.motion.contact.robot_frames
                if entry.geometry_id == self.motion.contact.geometry
                else self.config.allowed_static_contacts.get(entry.geometry_id, ())
            )
            for suffix, shape, local in self.shapes[entry.geometry_id]:
                part_pose = world_pose * local
                part_linear = linear + np.cross(angular, part_pose.translation - world_pose.translation)
                obstacles.append(
                    Obstacle(
                        entry.geometry_id + ("/" + suffix if suffix else ""),
                        shape,
                        root.inverse() * part_pose,
                        root.rotation.T @ part_linear,
                        root.rotation.T @ angular,
                        frozenset(allowed),
                    )
                )
        return WholeBodyState(
            positions,
            view.observation_ref.sim_time_s,
            door_state.positions[index],
            root,
            hinge,
            hinge.rotation @ np.asarray(joint.axis_xyz),
            link_pose(door_link.link_id),
            tuple(obstacles),
            world_filter_center=filter_center,
            secondary_pose=(
                None if self.motion.secondary_ee is None
                else root * self.robot.pose(self.motion.secondary_frame)
            ),
        )


def _primitive(value: Any, scale: tuple[float, float, float], pose: Any) -> tuple[Any, Any]:
    import coal
    import numpy as np
    import pinocchio as pin

    if isinstance(value, InlineBox):
        return coal.Box(*(np.asarray(value.size_xyz_m) * scale)), pose
    if isinstance(value, InlineHalfspace):
        return coal.Halfspace(np.array([0.0, 0.0, 1.0]), 0.0), pose
    if not np.allclose(scale, scale[0], rtol=0, atol=1e-9):
        raise PluginContractError("sphere/capsule/cylinder require uniform scale")
    factor = scale[0]
    if isinstance(value, InlineSphere):
        return coal.Sphere(value.radius_m * factor), pose
    if isinstance(value, (InlineCapsule, InlineCylinder)):
        shape_type = coal.Capsule if isinstance(value, InlineCapsule) else coal.Cylinder
        rotation = pin.Quaternion.FromTwoVectors(
            np.array([0.0, 0.0, 1.0]), np.eye(3)[{"x": 0, "y": 1, "z": 2}[value.axis.value]]
        ).matrix()
        return shape_type(value.radius_m * factor, value.axial_length_m * factor), pose * pin.SE3(rotation, np.zeros(3))
    raise PluginContractError(f"unsupported wholebody primitive: {type(value).__name__}")
