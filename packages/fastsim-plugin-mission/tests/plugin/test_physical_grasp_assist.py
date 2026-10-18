"""The model-controlled gripper earns a physical cup attachment from live facts."""

from __future__ import annotations

import asyncio
from types import SimpleNamespace

import pytest
from fastsim.api.scene_command import SceneCommandKind, SceneCommandResult, SceneCommandStatus

from fastsim_plugin_mission.evaluation.models import (
    AttachmentFact,
    EvaluationSnapshot,
    EvidenceStamp,
    JointFact,
    PoseFact,
)
from fastsim_plugin_mission.physical_grasp_assist import GraspAssistSettings, PhysicalGraspAssist

_LINK = "link.right_gripper_center"
_JOINT = "joint.right_gripper_inner"


def _catalog():
    return SimpleNamespace(
        links=(SimpleNamespace(entity_id="robots.g2", authored_name="right_gripper_center", link_id=_LINK),),
        articulations=(
            SimpleNamespace(
                entity_id="robots.g2",
                joints=(SimpleNamespace(authored_name="idx71_gripper_r_inner_joint1", joint_id=_JOINT),),
            ),
        ),
    )


def _settings():
    return GraspAssistSettings.from_document(
        {
            "enabled": True,
            "object_entity_id": "objects.mug",
            "robot_entity_id": "robots.g2",
            "gripper_link_name": "right_gripper_center",
            "gripper_joint_name": "idx71_gripper_r_inner_joint1",
            "grasp_radius_m": 0.085,
            "closed_position_rad": -0.68,
            "release_position_rad": -0.64,
            "consecutive_samples": 3,
        }
    )


def _frame(tick, *, distance=0.0716, gripper=-0.01, attached=False):
    return EvaluationSnapshot(
        EvidenceStamp("run-a", 1, tick, tick / 60, tick + 1, 1, 1, "a" * 64, 1, tick),
        ("objects.mug", "robots.g2"),
        ((_LINK, "robots.g2"),),
        (
            PoseFact("objects.mug", None, "frame.world", (0.0, 0.0, 1.0), (0, 0, 0, 1), (0, 0, 0)),
            PoseFact("robots.g2", _LINK, "frame.world", (0.0, distance, 1.0), (0, 0, 0, 1), (0, 0, 0)),
        ),
        (JointFact("robots.g2", _JOINT, gripper, "rad"),),
        (AttachmentFact("robots.g2", "objects.mug", _LINK),) if attached else (),
    )


class _Commands:
    def __init__(self):
        self.calls = []

    def execute(self, command, timeout_s):
        self.calls.append((command, timeout_s))
        return SceneCommandResult(
            command_id=command.command_id,
            entity_id=command.entity_id,
            kind=command.kind,
            status=SceneCommandStatus.APPLIED,
            run_id="run-a",
            generation=1,
            scene_sequence=len(self.calls),
            sim_tick=len(self.calls),
            sim_time_s=len(self.calls) / 60,
            attachment_id=command.attachment_id,
        )


def test_attach_and_release_require_live_geometry_and_gripper_state():
    async def run():
        service, events = _Commands(), []
        assist = PhysicalGraspAssist(
            _settings(), _catalog(), service, lambda *event: events.append(event), run_id="run-a",
        )
        await assist.observe(_frame(0, gripper=-0.01))
        await assist.observe(_frame(1, distance=0.30, gripper=-0.70))
        await assist.observe(_frame(2, gripper=-0.70))
        await assist.observe(_frame(2, gripper=-0.70))  # Same tick is not another stable sample.
        await assist.observe(_frame(3, gripper=-0.70))
        assert service.calls == []
        await assist.observe(_frame(4, gripper=-0.70))
        assert [command.kind for command, _ in service.calls] == [SceneCommandKind.ATTACH]
        attach = service.calls[0][0]
        assert (attach.parent_entity_id, attach.parent_link_name) == ("robots.g2", "right_gripper_center")
        await assist.observe(_frame(5, gripper=-0.70, attached=True))
        await assist.observe(_frame(6, gripper=-0.62, attached=True))
        assert [command.kind for command, _ in service.calls] == [SceneCommandKind.ATTACH, SceneCommandKind.DETACH]
        assert service.calls[1][0].attachment_id == attach.attachment_id
        await assist.observe(_frame(7, gripper=-0.70))
        assert len(service.calls) == 2  # One cup, one attach/release cycle.
        assert [topic for topic, _ in events] == ["mission.physical_grasp_assist.command"] * 2
        assert all(event["source"] == "live_scene_query" for _, event in events)
        assert assist.report()["enabled"] is True

    asyncio.run(run())


def test_disabled_or_invalid_settings_cannot_mutate_scene():
    assert GraspAssistSettings.from_document({"enabled": False}) is None
    with pytest.raises(ValueError, match="missing fields"):
        GraspAssistSettings.from_document({"enabled": True})
    with pytest.raises(ValueError, match="unknown"):
        GraspAssistSettings.from_document({"enabled": False, "recorded_attach_tick": 561})


def test_missing_facts_and_foreign_attachment_fail_closed():
    async def run():
        service = _Commands()
        assist = PhysicalGraspAssist(_settings(), _catalog(), service, lambda *_: None, run_id="run-a")
        bad = _frame(0, gripper=-0.70)
        missing = EvaluationSnapshot(bad.evidence, bad.entities, bad.link_owners, bad.poses, (), ())
        await assist.observe(missing)
        for tick in range(1, 6):
            await assist.observe(_frame(tick, gripper=-0.70, attached=True))
        assert service.calls == []

    asyncio.run(run())
