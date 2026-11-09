import asyncio
from types import SimpleNamespace

import pytest
from fastsim.api.physics_pause import PHYSICS_PAUSE_SERVICE_ID
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.planning_pause import PlanningPause
from fastsim_plugin_mission.plugin import MissionPlugin

from .test_fastsim_contract import _binding


class Service:
    service_id = PHYSICS_PAUSE_SERVICE_ID

    def __init__(self):
        self.events = []

    async def acquire(self, channels, **kwargs):
        assert channels == ()
        self.events.append("acquire")
        return SimpleNamespace(lease_id="owned")

    async def release(self, lease):
        assert lease.lease_id == "owned"
        self.events.append("release")

    async def execute(self, lease, session_id, chunk_id, **kwargs):
        assert lease.lease_id == "owned"
        self.events.append(("execute", session_id, chunk_id))

    async def snapshot(self, lease):
        pass

    async def align(self, lease, observation_channels=None, **kwargs):
        pass


def test_default_keeps_existing_unpaused_behavior():
    plugin = MissionPlugin(_binding())
    assert not plugin._pause_during_arm_planning and plugin._planning_pause is None


@pytest.mark.parametrize("value", [1, 0, "true", None])
def test_invalid_pause_config_rejected(value):
    with pytest.raises(PluginContractError, match="must be a boolean"):
        MissionPlugin(_binding(config={"pause_during_arm_planning": value}))


def test_lease_covers_plan_and_exact_admitted_chunk():
    async def run():
        s = Service()
        p = PlanningPause(s)
        async with p.hold(30):
            assert s.events == ["acquire"]
            await p.execute("session", "chunk", 30)
            assert p.lease is not None
        assert s.events == ["acquire", ("execute", "session", "chunk"), "release"]
        assert p.lease is None

    asyncio.run(run())


@pytest.mark.parametrize("failure", [RuntimeError, asyncio.CancelledError])
def test_failure_releases_lease_without_executing(failure):
    async def run():
        s = Service()
        p = PlanningPause(s)
        with pytest.raises(failure):
            async with p.hold(30):
                raise failure()
        assert s.events == ["acquire", "release"] and p.lease is None

    asyncio.run(run())


def test_nested_or_unleased_execution_is_rejected():
    async def run():
        s = Service()
        p = PlanningPause(s)
        with pytest.raises(PluginContractError, match="no active"):
            await p.execute("session", "chunk", 30)
        async with p.hold(30):
            with pytest.raises(PluginContractError, match="sequential"):
                async with p.hold(30):
                    pass
        assert s.events == ["acquire", "release"]

    asyncio.run(run())


def test_profiled_arm_uses_native_pause_boundary(monkeypatch, tmp_path):
    from .test_curobo_profile_runtime import JointMotion, MotionKind, _configured_plugin

    async def run():
        plugin, target, _, _, _ = await _configured_plugin(monkeypatch, tmp_path)
        service = Service()
        plugin._planning_pause = PlanningPause(service)
        motion = JointMotion("paused", MotionKind.JOINTS, "arm", {"joint1": 0.6}, solver_profile="left_curobo")
        await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
        chunk, _ = plugin._session.submissions[0]
        assert chunk.execution.idle.kind.value == "pause_at_boundary"
        assert service.events == ["acquire", ("execute", chunk.session_id, chunk.chunk_id), "release"]

    asyncio.run(run())


def test_ordinary_mission_import_does_not_require_optional_core_pause_api():
    import os
    import subprocess
    import sys
    from pathlib import Path

    script = """
import importlib.abc
import sys
import fastsim.api

class MissingPauseAPI(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname == "fastsim.api.physics_pause":
            raise ModuleNotFoundError("pause API is unavailable", name=fullname)

sys.modules.pop("fastsim.api.physics_pause", None)
sys.meta_path.insert(0, MissingPauseAPI())
from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.planning_pause import PlanningPause
from fastsim.plugins import PluginContractError
assert MissionPlugin is not None
try:
    PlanningPause(object())
except PluginContractError as error:
    assert "pause_during_arm_planning" in str(error)
else:
    raise AssertionError("explicit pause must reject a missing Core API")
"""
    env = dict(os.environ)
    source = str(Path(__file__).resolve().parents[2] / "src")
    env["PYTHONPATH"] = os.pathsep.join(filter(None, (source, env.get("PYTHONPATH"))))
    result = subprocess.run(
        [sys.executable, "-c", script],
        capture_output=True,
        text=True,
        timeout=30,
        env=env,
    )
    assert result.returncode == 0, result.stdout + result.stderr
