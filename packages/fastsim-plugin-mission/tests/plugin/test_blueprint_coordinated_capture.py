from __future__ import annotations

import asyncio

import pytest

from fastsim_plugin_mission.blueprint.model import BlueprintCompileError

from .test_blueprint_plugin import _context, _document


@pytest.mark.parametrize("world_capture", [False, True])
def test_coordinated_capture_is_rejected_before_opening_control(tmp_path, world_capture):
    async def scenario():
        document = _document({"node_entry": {"kind": "coordinated_motion", "timeout_s": 1.0, "motions": [
            {"id": "first", "robot": "arm", "motion": {
                "kind": "joints", "robot": "robot", "joints": {"joint1": 0.1},
            }},
            {"id": "second", "robot": "other", "motion": {
                "kind": "joints", "robot": "robot", "joints": {"right_joint": 0.2},
            }},
        ]}})
        harness = _context(document, tmp_path, config_changes={"world_capture": {"enabled": world_capture}})
        with pytest.raises(BlueprintCompileError) as caught:
            await harness.plugin.prepare(harness.context)
        assert caught.value.code == "ACTION_REQUIRED"
        assert harness.control.opens == 0
        assert harness.session.chunks == []
        assert harness.scene.reads == 0
        await harness.plugin.close()

    asyncio.run(scenario())
