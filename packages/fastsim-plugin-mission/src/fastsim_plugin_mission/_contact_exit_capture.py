"""Resolve an explicit contact exit against coherent public robot/world captures."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

from fastsim.api.geometry import GeometryMotionClass, GeometryPurpose, InlineCompound
from fastsim.api.planning import PlanningCaptureLease, PlanningCaptureView
from fastsim.plugins import PluginContractError

from ._wholebody_fastsim import RobotWorldCapture, _one, native_pose
from .task.motions.contact_exit_config import ContactExit
from .task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig


@dataclass(frozen=True)
class ContactExitState:
    positions: dict[str, float]
    q: Any
    root: Any
    obstacles: tuple[Any, ...]
    contact_obstacle_names: tuple[str, ...]
    sim_time_s: float
    contact_bindings: tuple[tuple[str, tuple[str, ...]], ...] = field(default=(), kw_only=True)


class ContactExitCapture(RobotWorldCapture):
    """No hinge, articulated-door state, payload attachment or whole-object exemption."""

    def __init__(
        self, config: WholeBodyQPConfig, contact: ContactExit, robot_entity: str,
        contact_entity: str, reference_link: str, planar_joints: tuple[str, ...],
    ) -> None:
        super().__init__(config, robot_entity, reference_link)
        if robot_entity == contact_entity:
            raise PluginContractError("contact exit cannot select the robot as its scene object")
        self.contact, self.contact_entity = contact, contact_entity
        self._contact_links: tuple[tuple[str, str | None], ...] | None = None
        self._planar_joints = planar_joints
        frames = {self.robot.model.frames[item.parentFrame].name for item in self.robot.geometry.geometryObjects}
        if any(not set(item.robot_frames) <= frames for item in contact.contacts):
            raise PluginContractError("contact exit robot_frames require exact collision-bearing model links")

    def _contact_entries(self, view: PlanningCaptureView) -> tuple[Any, ...]:
        affected = {self.robot_entity, self.contact_entity}
        if any({item.parent_entity_id, item.child_entity_id} & affected for item in view.scene_state.attachments):
            raise PluginContractError(
                "contact exit does not support attached robot payloads or attached contact objects",
            )
        if view.geometry_catalog is None:
            raise PluginContractError("contact exit requires captured collision geometry")
        entries = []
        for contact in self.contact.contacts:
            entry = _one([item for item in view.geometry_catalog.entries
                          if item.geometry_id == contact.geometry and item.purpose is GeometryPurpose.COLLISION],
                         "contact exit geometry")
            if entry.entity_id != self.contact_entity or isinstance(entry.inline, InlineCompound):
                raise PluginContractError("contact exit requires non-compound colliders owned by its explicit object")
            _one([link for link in view.scene_catalog.links
                  if link.entity_id == self.contact_entity and link.link_id == entry.link_id],
                 "contact exit geometry owning link")
            entries.append(entry)
        links = tuple((entry.geometry_id, entry.link_id) for entry in entries)
        if self._contact_links is not None and links != self._contact_links:
            raise PluginContractError("contact exit declared geometry owning link changed")
        return tuple(entries)

    async def prepare(self, lease: PlanningCaptureLease) -> None:
        view = lease.view
        if view.geometry_catalog is None or view.geometry_transforms is None:
            raise PluginContractError("contact exit requires a complete collision-aware capture")
        identity = (view.run_id, view.generation, view.plan_digest)
        if self.identity is not None and identity != self.identity:
            raise PluginContractError("contact exit capture generation or plan changed")
        contacts = self._contact_entries(view)
        contact_ids = {item.geometry_id for item in contacts}
        entries = tuple(item for item in view.geometry_catalog.entries
                        if item.entity_id != self.robot_entity and item.purpose is GeometryPurpose.COLLISION)
        for name in self.config.allowed_static_contacts:
            entry = _one([item for item in entries if item.geometry_id == name], "static contact geometry")
            if entry.motion_class is not GeometryMotionClass.STATIC or entry.geometry_id in contact_ids:
                raise PluginContractError("contact exit cannot replace explicit contact with a static exemption")
        if entries != self.entries:
            await self._prepare_geometry(lease, entries, identity)
        self._contact_links = tuple((entry.geometry_id, entry.link_id) for entry in contacts)

    def state(self, view: PlanningCaptureView) -> ContactExitState:
        import numpy as np

        captured = self.robot_state(view)
        self._contact_entries(view)
        transforms = view.geometry_transforms
        if transforms is None or self.entries is None:
            raise PluginContractError("contact exit omitted complete world geometry transforms")
        poses = {item.geometry_id: item.world_pose for item in transforms.transforms}
        entities = {item.entity_id: item for item in view.scene_state.entity_states}
        obstacles: list[Any] = []
        contacts: list[str] = []
        bindings: list[tuple[str, tuple[str, ...]]] = []
        selected = {item.geometry: item.robot_frames for item in self.contact.contacts}
        for entry in self.entries:
            pose = poses.get(entry.geometry_id)
            if pose is None or pose.frame_id != captured.world:
                raise PluginContractError("contact exit omitted a world collision transform")
            world_pose = native_pose(pose)
            angular, linear = np.zeros(3), np.zeros(3)
            if entry.motion_class is not GeometryMotionClass.STATIC:
                body = (captured.link_states.get(entry.link_id) if entry.link_id is not None
                        else entities.get(entry.entity_id))
                if body is None or body.twist.frame_id != captured.world or body.pose.frame_id != captured.world:
                    raise PluginContractError("contact exit moving geometry requires coherent pose and twist")
                angular = np.asarray(body.twist.angular_rad_s)
                linear = np.asarray(body.twist.linear_m_s)+np.cross(
                    angular, world_pose.translation-np.asarray(body.pose.xyz_m))
            explicit = entry.geometry_id in selected
            allowed = (selected[entry.geometry_id] if explicit
                       else self.config.allowed_static_contacts.get(entry.geometry_id, ()))
            parts = self._obstacle_parts(entry, world_pose, captured.root.inverse(), linear, angular,
                                         frozenset(allowed))
            obstacles.extend(parts)
            if explicit:
                if not parts:
                    raise PluginContractError("contact exit declared geometry resolved no collision shape")
                contacts.extend(item.name for item in parts)
                bindings.extend((item.name, selected[entry.geometry_id]) for item in parts)
        if not contacts:
            raise PluginContractError("contact exit resolved no collision shape for its declared contact")
        return ContactExitState(dict(captured.positions), captured.q.copy(), captured.root,
                                tuple(obstacles), tuple(contacts), view.observation_ref.sim_time_s,
                                contact_bindings=tuple(bindings))
