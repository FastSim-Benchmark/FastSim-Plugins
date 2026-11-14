"""Translate coherent public FastSim captures to the standalone QP model.

No simulator implementation, USD stage or backend handle is accessed here.
"""

from __future__ import annotations

import asyncio
import hashlib
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any, cast

from fastsim.api.frames import FrameKind
from fastsim.api.geometry import (
    GEOMETRY_RESOURCE_BATCH_READ_LIMIT_BYTES,
    GeometryCatalogEntry,
    GeometryMotionClass,
    GeometryPurpose,
    GeometryRepresentation,
    GeometryResourceReadRequest,
    InlineBox,
    InlineCapsule,
    InlineCompound,
    InlineCylinder,
    InlineHalfspace,
    InlineSphere,
    MeshResourceSchema,
)
from fastsim.api.planning import PlanningCaptureLease, PlanningCaptureView, PlanningGeometryBatchCaptureLease
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.task.motions.models import RevoluteDoorMotion
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.core.models import Transform
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyState

from .task.motions.single_grasp_acceptance import SingleGraspObservation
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


@dataclass(frozen=True)
class CapturedRobotWorld:
    positions: dict[str, float]
    root: Any
    world: str
    world_frames: Mapping[str, Any]
    link_states: Mapping[str, Any]
    links: Mapping[str, Any]
    link_pose: Callable[[str], Any]
    q: Any
    filter_center: Any
    model_frames: set[str]


class RobotWorldCapture:
    """Robot FK alignment and complete scene geometry from public captures."""

    def __init__(self, config: WholeBodyQPConfig, robot_entity: str, reference_link: str) -> None:
        from fastsim_wholebody_qp import RobotModel

        from .task.motions.obstacle_window import BaseObstacleWindow

        self.reference_link = reference_link
        self.config = config
        self.robot_entity = robot_entity
        self.robot = RobotModel(Path(config.urdf_path), tool_frames=config.tool_frames)
        if not self.robot.model.existFrame(reference_link):
            raise PluginContractError("robot.reference_link is absent from the URDF")
        self.entries: tuple[GeometryCatalogEntry, ...] | None = None
        self.shapes: dict[str, tuple[tuple[str, Any, Any], ...]] = {}
        self.identity: tuple[str, int, str] | None = None
        self.root: Any = None
        self.swept_obstacle_names: tuple[str, ...] = ()
        self._planar_joints: tuple[str, ...] = ()
        self._planar_mapping: PlanarMapping | None = None
        self._obstacle_window = BaseObstacleWindow()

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

    def robot_state(self, view: PlanningCaptureView) -> CapturedRobotWorld:
        """Align every collision-bearing robot link with the fresh measured capture."""
        import numpy as np
        import pinocchio as pin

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
        return CapturedRobotWorld(
            positions, root, world, world_frames, link_states, links, link_pose, q, filter_center, model_frames,
        )

    async def _prepare_geometry(
        self, lease: PlanningCaptureLease, entries: tuple[GeometryCatalogEntry, ...],
        identity: tuple[str, int, str],
    ) -> None:
        previous = {} if self.entries is None else {entry.geometry_id: entry for entry in self.entries}
        updated = dict(self.shapes)
        changed_meshes = []
        for entry in entries:
            if previous.get(entry.geometry_id) != entry:
                if entry.inline is None:
                    changed_meshes.append(entry)
                else:
                    updated[entry.geometry_id] = await self._shape(lease, entry)
        if changed_meshes:
            updated.update(await self._mesh_shapes(lease, tuple(changed_meshes)))
        live = {entry.geometry_id for entry in entries}
        self.shapes = {key: value for key, value in updated.items() if key in live}
        self.entries, self.identity = entries, identity

    async def _shape(
        self, lease: PlanningCaptureLease, entry: GeometryCatalogEntry
    ) -> tuple[tuple[str, Any, Any], ...]:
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
            return self._mesh_shape(entry, descriptor, data)
        finally:
            resource.close()


    async def _mesh_shapes(
        self, lease: PlanningCaptureLease, entries: tuple[GeometryCatalogEntry, ...]
    ) -> dict[str, tuple[tuple[str, Any, Any], ...]]:
        if not isinstance(lease, PlanningGeometryBatchCaptureLease):
            raise PluginContractError("wholebody mesh preparation requires the public batch capture lease")
        refs = {ref.geometry_id: ref for ref in lease.view.geometry_resources}
        if any(entry.geometry_id not in refs for entry in entries):
            raise PluginContractError("wholebody mesh has no captured resource")
        batch = await lease.resolve_many(tuple(refs[entry.geometry_id] for entry in entries))
        try:
            return await self._read_mesh_batch(batch, entries)
        finally:
            batch.close()

    async def _read_mesh_batch(
        self, batch: Any, entries: tuple[GeometryCatalogEntry, ...]
    ) -> dict[str, tuple[tuple[str, Any, Any], ...]]:
        descriptors = batch.descriptors
        if len(descriptors) != len(entries):
            raise PluginContractError("wholebody batch descriptors differ from requested meshes")
        metadata = {}
        requests = []
        chunk_size = min(1024 * 1024, GEOMETRY_RESOURCE_BATCH_READ_LIMIT_BYTES)
        for entry, descriptor in zip(entries, descriptors, strict=True):
            if descriptor.geometry_id != entry.geometry_id or descriptor.sha256 != entry.sha256:
                raise PluginContractError("wholebody batch descriptor identity mismatch")
            if not isinstance(descriptor.schema, MeshResourceSchema):
                raise PluginContractError("wholebody batch requires mesh resource schemas")
            if descriptor.units != "m" or not 0 < descriptor.byte_size <= 256 * 1024 * 1024:
                raise PluginContractError("mesh must use metres and stay within the 256 MiB resource budget")
            if descriptor.byte_size != descriptor.schema.decoded_byte_size:
                raise PluginContractError("wholebody mesh schema byte count mismatch")
            metadata[entry.geometry_id] = (entry, descriptor)
            for offset in range(0, descriptor.byte_size, chunk_size):
                requests.append(GeometryResourceReadRequest(
                    entry.geometry_id, offset, min(chunk_size, descriptor.byte_size - offset),
                ))
        shapes = {}
        chunks: list[bytes] = []
        # Requests are ordered by mesh, so only one partially read mesh survives
        # a batch boundary. Each provider operation stays within its byte budget.
        cursor = 0
        while cursor < len(requests):
            end, size = cursor, 0
            while end < len(requests):
                length = requests[end].length
                assert length is not None
                if size + length > GEOMETRY_RESOURCE_BATCH_READ_LIMIT_BYTES:
                    break
                size += length
                end += 1
            group = tuple(requests[cursor:end])
            results = batch.read_many(group, max_total_bytes=size)
            if len(results) != len(group):
                raise PluginContractError("wholebody mesh batch result count mismatch")
            for request, result in zip(group, results, strict=True):
                if result.request != request or len(result.data) != request.length:
                    raise PluginContractError("wholebody mesh batch result span mismatch")
                chunks.append(result.data)
                entry, descriptor = metadata[request.geometry_id]
                if request.offset + len(result.data) == descriptor.byte_size:
                    shapes[entry.geometry_id] = self._mesh_shape(entry, descriptor, b"".join(chunks))
                    chunks.clear()
                    if len(shapes) % 32 == 0:
                        await asyncio.sleep(0)
            cursor = end
            await asyncio.sleep(0)
        return shapes

    @staticmethod
    def _mesh_shape(entry: GeometryCatalogEntry, descriptor: Any, data: bytes) -> tuple[tuple[str, Any, Any], ...]:
        import coal
        import numpy as np
        import pinocchio as pin

        if entry.representation not in (GeometryRepresentation.TRIANGLE_MESH, GeometryRepresentation.CONVEX_MESH):
            raise PluginContractError(f"unsupported wholebody mesh representation: {entry.representation}")
        if len(data) != descriptor.byte_size or hashlib.sha256(data).hexdigest() != entry.sha256:
            raise PluginContractError("wholebody mesh byte count or digest mismatch")
        schema = descriptor.schema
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

    def _obstacle_parts(
        self, entry: GeometryCatalogEntry, world_pose: Any, model_from_world: Any,
        linear: Any, angular: Any, allowed: frozenset[str], filter_center: Any = None,
    ) -> tuple[Any, ...]:
        import numpy as np
        from fastsim_wholebody_qp import Obstacle

        parts = []
        for suffix, shape, local in self.shapes[entry.geometry_id]:
            part_pose = world_pose * local
            name = entry.geometry_id + ("/" + suffix if suffix else "")
            pose = model_from_world * part_pose
            if not np.isfinite(pose.homogeneous).all():
                raise PluginContractError("wholebody obstacle transform must be finite")
            # FastSim has already validated the captured geometry and poses.
            # Apply the existing conservative window before allocating native
            # obstacles; execution repeats the same admission on the survivors.
            if filter_center is not None and not self._obstacle_window._contains(shape, pose, filter_center):
                continue
            if entry.motion_class is GeometryMotionClass.STATIC:
                # Static scene geometry has zero twist at every point. Avoid
                # thousands of zero cross products in the sealed-observation
                # window while retaining each obstacle and its validation.
                obstacle = Obstacle(name, shape, pose, allowed_frames=allowed)
            else:
                part_linear = linear + np.cross(angular, part_pose.translation - world_pose.translation)
                obstacle = Obstacle(
                    name, shape, pose, model_from_world.rotation @ part_linear,
                    model_from_world.rotation @ angular, allowed,
                )
            parts.append(obstacle)
        return tuple(parts)


class WholeBodyCapture(RobotWorldCapture):
    def __init__(
        self, config: WholeBodyQPConfig, motion: RevoluteDoorMotion, robot_entity: str, door_entity: str,
        reference_link: str,
    ) -> None:
        super().__init__(config, robot_entity, reference_link)
        self.motion, self.door_entity = motion, door_entity
        self._door_descendant_guard = None
        self._robot_collision_exempt_entities: frozenset[str] = frozenset()

    def begin_motion(
        self, motion: RevoluteDoorMotion, planar_joints: tuple[str, ...], *,
        robot_collision_exempt_entities: tuple[str, ...] = (),
    ) -> None:
        """Freeze a new numeric base anchor without rebuilding kinematics or geometry."""
        if len(robot_collision_exempt_entities) != len(motion.robot_collision_exempt_objects):
            raise PluginContractError("robot collision exemptions require resolved object aliases")
        if any(not isinstance(entity, str) or not entity or entity != entity.strip()
               for entity in robot_collision_exempt_entities):
            raise PluginContractError("robot collision exemptions require exact entity IDs")
        if {self.robot_entity, self.door_entity} & set(robot_collision_exempt_entities):
            raise PluginContractError("robot collision exemptions cannot select the robot or door entity")
        self.motion = motion
        self._robot_collision_exempt_entities = frozenset(robot_collision_exempt_entities)
        self._planar_joints = planar_joints
        self._planar_mapping = None
        self.root = None
        self._door_descendant_guard = None

    def _validate_robot_collision_exemptions(self, entries: tuple[GeometryCatalogEntry, ...]) -> None:
        if bool(self.motion.robot_collision_exempt_objects) != bool(self._robot_collision_exempt_entities):
            raise PluginContractError("robot collision exemptions require resolved object aliases")
        if not self._robot_collision_exempt_entities:
            return
        available = {entry.entity_id for entry in entries}
        missing = self._robot_collision_exempt_entities - available
        if missing:
            raise PluginContractError(f"robot collision exemptions have no collision geometry: {sorted(missing)}")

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
        self._validate_robot_collision_exemptions(entries)
        if entries == self.entries:
            return
        # Static contact exclusions cannot exempt a moving panel or a whole door.
        for name in self.config.allowed_static_contacts:
            entry = _one([item for item in entries if item.geometry_id == name], "static contact geometry")
            if entry.motion_class is not GeometryMotionClass.STATIC or entry.entity_id == self.door_entity:
                raise PluginContractError("static contact permission cannot exempt dynamic or door geometry")
        await self._prepare_geometry(lease, entries, identity)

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

    def state(self, view: PlanningCaptureView) -> WholeBodyState:
        return cast(WholeBodyState, self._state(view, grasp_only=False))

    def grasp_observation(self, view: PlanningCaptureView) -> SingleGraspObservation:
        """Project a full coherent capture onto the retained-grasp monitor inputs."""
        if (self.motion.handoff is not None or self.motion.secondary_ee is not None
                or self.motion.contact.mode != "grasp"):
            raise PluginContractError("grasp observation requires one retained grasp without handoff")
        return cast(SingleGraspObservation, self._state(view, grasp_only=True))

    def _state(self, view: PlanningCaptureView, *, grasp_only: bool) -> WholeBodyState | SingleGraspObservation:
        import numpy as np

        captured = self.robot_state(view)
        assert self.entries is not None
        self._validate_robot_collision_exemptions(self.entries)
        positions = captured.positions
        root = captured.root
        world = captured.world
        world_frames = captured.world_frames
        link_states = captured.link_states
        link_pose = captured.link_pose
        filter_center = captured.filter_center
        model_frames = captured.model_frames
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
        swept_links = {joint.child_link_id}
        while True:
            extended = swept_links | {item.child_link_id for item in door_art.joints
                                      if item.joint_type == "fixed" and item.parent_link_id in swept_links}
            if extended == swept_links:
                break
            swept_links = extended
        if self.config.full_trajectory_duration_s and self.motion.handoff is None:
            # A passive knob can inherit the door's world motion even though its
            # mounting joint is revolute. Keep its native geometry in the sweep;
            # admit the rigid approximation only while relative motion is small.
            from ._door_descendants import DoorDescendantGuard
            descendants = set(swept_links)
            while True:
                extended = descendants | {item.child_link_id for item in door_art.joints
                                          if item.parent_link_id in descendants}
                if extended == descendants:
                    break
                descendants = extended
            collision_links = {entry.link_id for entry in self.entries
                               if entry.entity_id == self.door_entity}
            attached = (descendants-swept_links) & collision_links
            if attached:
                if self._door_descendant_guard is None:
                    self._door_descendant_guard = DoorDescendantGuard(self.config)
                parent = link_states.get(door_link.link_id)
                for child_id in sorted(attached):
                    child_state = link_states.get(child_id)
                    if (parent is None or child_state is None
                            or parent.twist.frame_id != world or child_state.twist.frame_id != world):
                        raise PluginContractError('door descendant requires coherent world link states')
                    self._door_descendant_guard.observe(
                        child_id, link_pose(door_link.link_id), link_pose(child_id),
                        parent.twist, child_state.twist)
                swept_links = descendants
        transforms = view.geometry_transforms
        if transforms is None or self.entries is None:
            raise PluginContractError("wholebody geometry was not prepared")
        if self.motion.handoff is not None and self.motion.handoff.order == "release_then_enter":
            descendants = set(swept_links)
            while True:
                extended = descendants | {item.child_link_id for item in door_art.joints
                                          if item.parent_link_id in descendants}
                if extended == descendants:
                    break
                descendants = extended
            if any(entry.entity_id == self.door_entity and entry.link_id in descendants - swept_links
                   for entry in self.entries):
                raise PluginContractError(
                    "serial door parking requires collision geometry rigidly attached to the selected door; "
                    "a movable descendant has no admitted future path"
                )
        geometry_poses = {item.geometry_id: item.world_pose for item in transforms.transforms}
        obstacles: list[Any] = []
        swept_names: list[str] = []
        model_from_world = root.inverse()
        entity_states = {item.entity_id: item for item in view.scene_state.entity_states}
        full_scene = ((self.motion.handoff is not None and self.motion.handoff.order == "release_then_enter")
                      or (self.motion.handoff is None and self.motion.contact.mode == "grasp"))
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
            if entry.entity_id in self._robot_collision_exempt_entities:
                allowed = tuple(model_frames)
            if grasp_only and entry.geometry_id != self.motion.contact.geometry:
                # Keep the coherent pose/twist and catalogue checks above. The
                # monitor consumes only the selected contact collider; do not
                # allocate an unrelated collision-planning scene for it.
                if not np.isfinite((model_from_world * world_pose).homogeneous).all():
                    raise PluginContractError("wholebody obstacle transform must be finite")
                if not np.isfinite([linear, angular]).all():
                    raise PluginContractError("wholebody obstacle velocities must be finite")
                continue
            parts = self._obstacle_parts(
                entry, world_pose, model_from_world, linear, angular, frozenset(allowed),
                None if full_scene or entry.geometry_id in {
                    self.motion.contact.geometry,
                    None if self.motion.handoff is None else self.motion.handoff.push_geometry,
                } else filter_center,
            )
            obstacles.extend(parts)
            if entry.entity_id == self.door_entity and entry.link_id in swept_links:
                swept_names.extend(item.name for item in parts)
        if grasp_only:
            return SingleGraspObservation(
                positions, view.observation_ref.sim_time_s, door_state.positions[index],
                root, hinge, hinge.rotation @ np.asarray(joint.axis_xyz),
                link_pose(door_link.link_id), tuple(obstacles),
            )
        self.swept_obstacle_names = tuple(swept_names)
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
