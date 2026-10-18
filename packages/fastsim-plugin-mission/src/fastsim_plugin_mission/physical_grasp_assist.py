"""Opt-in scene attachment for a model-controlled gripper.

This worker is a simulator interaction aid, never evaluation evidence. It
decides from fresh SceneQuery facts only, and changes the world exclusively
through the public scene.command attachment API. Stage rules read the next
independent SceneQuery publication after the command settles.
"""

from __future__ import annotations

import asyncio
import hashlib
import math
from dataclasses import asdict, dataclass
from typing import Any

from fastsim.api.scene_command import SceneCommand, SceneCommandKind, SceneCommandStatus

from .evaluation.models import EvaluationSnapshot


@dataclass(frozen=True)
class GraspAssistSettings:
    object_entity_id: str
    robot_entity_id: str
    gripper_link_name: str
    gripper_joint_name: str
    grasp_radius_m: float
    closed_position_rad: float
    release_position_rad: float
    consecutive_samples: int = 3
    command_timeout_s: float = 5.0

    @classmethod
    def from_document(cls, document: dict[str, Any]) -> GraspAssistSettings | None:
        if not isinstance(document, dict):
            raise ValueError("physical_grasp_assist must be a mapping")
        allowed = set(cls.__dataclass_fields__) | {"enabled"}
        if set(document) - allowed:
            raise ValueError(f"unknown physical_grasp_assist fields: {sorted(set(document) - allowed)}")
        enabled = document.get("enabled", False)
        if type(enabled) is not bool:
            raise ValueError("physical_grasp_assist.enabled must be boolean")
        if not enabled:
            return None
        required = {
            "object_entity_id", "robot_entity_id", "gripper_link_name", "gripper_joint_name",
            "grasp_radius_m", "closed_position_rad", "release_position_rad",
        }
        if required - set(document):
            raise ValueError(f"physical_grasp_assist missing fields: {sorted(required - set(document))}")
        values = {key: document[key] for key in cls.__dataclass_fields__ if key in document}
        settings = cls(**values)
        for key in ("object_entity_id", "robot_entity_id", "gripper_link_name", "gripper_joint_name"):
            value = getattr(settings, key)
            if type(value) is not str or not value:
                raise ValueError(f"physical_grasp_assist.{key} must be non-empty text")
        for key in ("grasp_radius_m", "closed_position_rad", "release_position_rad", "command_timeout_s"):
            value = getattr(settings, key)
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"physical_grasp_assist.{key} must be finite")
        if settings.grasp_radius_m <= 0 or settings.command_timeout_s <= 0:
            raise ValueError("grasp radius and command timeout must be positive")
        if settings.closed_position_rad >= settings.release_position_rad:
            raise ValueError("closed_position_rad must be below release_position_rad")
        if type(settings.consecutive_samples) is not int or settings.consecutive_samples < 1:
            raise ValueError("consecutive_samples must be a positive integer")
        return settings


class PhysicalGraspAssist:
    """Attach once on close+proximity; detach once when the gripper opens."""

    def __init__(self, settings, catalog, scene_command, publish, *, run_id: str):
        if not isinstance(settings, GraspAssistSettings):
            raise TypeError("settings must be GraspAssistSettings")
        self.settings = settings
        self.service = scene_command
        self.publish = publish
        self.run_id = run_id
        links = [
            link for link in catalog.links
            if link.entity_id == settings.robot_entity_id
            and link.authored_name == settings.gripper_link_name
        ]
        joints = [
            joint for articulation in catalog.articulations
            if articulation.entity_id == settings.robot_entity_id
            for joint in articulation.joints
            if joint.authored_name == settings.gripper_joint_name
        ]
        if len(links) != 1 or len(joints) != 1:
            raise ValueError("physical_grasp_assist link or joint is missing/ambiguous in scene catalog")
        self.link_id = links[0].link_id
        self.joint_id = joints[0].joint_id
        token = hashlib.sha256(
            f"{run_id}:{settings.robot_entity_id}:{settings.object_entity_id}:{self.link_id}".encode()
        ).hexdigest()[:24]
        self.attachment_id = f"model-grasp-assist-{token}"
        self._last_tick = -1
        self._near_closed_samples = 0
        self._owned = False
        self._released = False
        self.events: list[dict[str, Any]] = []

    def _physical_facts(self, snapshot: EvaluationSnapshot):
        s = self.settings
        mug = next((p for p in snapshot.poses if p.entity_id == s.object_entity_id and p.link_id is None), None)
        link = next((p for p in snapshot.poses if p.entity_id == s.robot_entity_id and p.link_id == self.link_id), None)
        joint = next(
            (j for j in snapshot.joints if j.entity_id == s.robot_entity_id and j.joint_id == self.joint_id),
            None,
        )
        if mug is None or link is None or joint is None or joint.unit != "rad":
            return None
        if mug.frame_id not in {"world", "frame.world"} or link.frame_id not in {"world", "frame.world"}:
            return None
        if not all(math.isfinite(x) for x in (*mug.xyz_m, *link.xyz_m, joint.position)):
            return None
        distance = math.sqrt(sum((a - b) ** 2 for a, b in zip(mug.xyz_m, link.xyz_m, strict=True)))
        return distance, joint.position

    async def observe(self, snapshot: EvaluationSnapshot) -> None:
        stamp = snapshot.evidence
        if (stamp.run_id != self.run_id or stamp.generation < 1):
            raise RuntimeError("grasp assist received another execution")
        if stamp.sim_tick <= self._last_tick:
            return  # Duplicate samples of one physics tick must not satisfy stability.
        self._last_tick = stamp.sim_tick
        facts = self._physical_facts(snapshot)
        if facts is None:
            self._near_closed_samples = 0
            return
        distance, joint_position = facts
        s = self.settings
        cup_attachments = [a for a in snapshot.attachments if a.child_entity_id == s.object_entity_id]
        ours = any(
            a.parent_entity_id == s.robot_entity_id and a.parent_link_id == self.link_id
            for a in cup_attachments
        )
        if self._owned:
            if not ours:
                raise RuntimeError("grasp assist attachment disappeared before its release command")
            if joint_position >= s.release_position_rad:
                await self._command(SceneCommandKind.DETACH, snapshot, distance, joint_position)
                self._owned = False
                self._released = True
            return
        if self._released or cup_attachments:
            self._near_closed_samples = 0
            return
        if distance <= s.grasp_radius_m and joint_position <= s.closed_position_rad:
            self._near_closed_samples += 1
        else:
            self._near_closed_samples = 0
        if self._near_closed_samples >= s.consecutive_samples:
            await self._command(SceneCommandKind.ATTACH, snapshot, distance, joint_position)
            self._owned = True
            self._near_closed_samples = 0

    async def _command(self, kind, snapshot, distance, joint_position):
        stamp = snapshot.evidence
        command = SceneCommand(
            command_id=f"{self.attachment_id}-{kind.value}",
            entity_id=self.settings.object_entity_id,
            kind=kind,
            expected_generation=stamp.generation,
            attachment_id=self.attachment_id,
            parent_entity_id=self.settings.robot_entity_id if kind is SceneCommandKind.ATTACH else None,
            parent_link_name=self.settings.gripper_link_name if kind is SceneCommandKind.ATTACH else None,
        )
        # Scene commands can settle after caller cancellation. Drain the one
        # in-flight public command before letting plugin cleanup continue.
        task = asyncio.create_task(
            asyncio.to_thread(self.service.execute, command, self.settings.command_timeout_s)
        )
        try:
            result = await asyncio.shield(task)
        except asyncio.CancelledError:
            await asyncio.shield(task)
            raise
        if (
            result.command_id != command.command_id
            or result.entity_id != command.entity_id
            or result.kind is not kind
            or result.attachment_id != self.attachment_id
            or result.run_id != stamp.run_id
            or result.generation != stamp.generation
            or result.status not in {SceneCommandStatus.APPLIED, SceneCommandStatus.DUPLICATE}
        ):
            raise RuntimeError("grasp assist scene.command did not settle the requested attachment")
        event = {
            "kind": kind.value,
            "source": "live_scene_query",
            "sim_tick_observed": stamp.sim_tick,
            "sim_tick_settled": result.sim_tick,
            "mug_to_gripper_link_m": distance,
            "gripper_joint_rad": joint_position,
            "attachment_id": self.attachment_id,
            "status": result.status.value,
        }
        self.events.append(event)
        self.publish("mission.physical_grasp_assist.command", event)

    def report(self):
        return {
            "enabled": True,
            "kind": "simulator_physical_grasp_assist",
            "model_control_only": True,
            "inputs": "live SceneQuery object/link poses, gripper joint and attachment state",
            "settings": asdict(self.settings),
            "events": list(self.events),
        }
