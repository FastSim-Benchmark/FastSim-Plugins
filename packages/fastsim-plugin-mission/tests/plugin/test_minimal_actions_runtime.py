"""Minimal Action bodies execute only through the existing Motion/control path."""

import asyncio

import pytest
from fastsim.plugins import PluginContractError

from .test_blueprint_plugin import _context, _finish_run


def document():
    return {
        "schema": "mission-blueprint/3", "name": "minimal-control", "entry": "close",
        "actors": {"tool": {"robot": "arm", "gripper": {
            "arm": "arm", "open": {"joint1": 0.4, "joint2": 0.4},
            "close": {"joint1": 0.1, "joint2": 0.2},
        }}},
        "close": {"kind": "action", "action": {"type": "grasp"}, "next": {"success": ["open"]}},
        "open": {"kind": "action", "action": {"type": "release"}},
    }


def test_standard_gripper_actions_submit_two_existing_joint_motions(tmp_path):
    async def run():
        harness = _context(document(), tmp_path)
        await harness.plugin.prepare(harness.context)
        assert harness.control.opens == 0
        await harness.plugin.start()
        await _finish_run(harness)
        started = [payload for topic, payload in harness.events.events if topic == "mission.motion.started"]
        assert [payload["motion"] for payload in started] == ["close", "open"]
        assert len(harness.session.chunks) == 2
        assert harness.plugin.summary.action_count == 2
        assert harness.plugin.summary.motion_count == 2
        assert harness.session.close_calls == 1

    asyncio.run(run())


def test_standard_action_cannot_bypass_motion_joint_capability_admission(tmp_path):
    async def run():
        value = document()
        for operation in ("open", "close"):
            value["actors"]["tool"]["gripper"][operation] = {"unknown_joint": 0.1}
        harness = _context(value, tmp_path)
        with pytest.raises(PluginContractError):
            await harness.plugin.prepare(harness.context)
        assert harness.control.opens == 0
        assert harness.session.chunks == []
        await harness.plugin.close()

    asyncio.run(run())
