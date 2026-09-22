"""Bounded command completion is explicit and never evidence of contact."""
import asyncio

import pytest
from fastsim.plan import freeze
from fastsim.plugins import PluginRuntimeContext
from fastsim.plugins.easy import PluginControlStatus

from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions.codec import decode_motion, encode_motion
from tests.plugin.test_public_world_capture import (
    _action,
    _binding,
    _Capture,
    _Client,
    _config,
    _Events,
    _planning,
    _run,
    _Scenario,
    _services,
    mission_module,
    plugin_factory,
    serial_task,
)


def test_completion_codec_roundtrip_and_rejections():
    body = {"name": "close", "kind": "joints", "robot": "arm", "joints": {"joint1": .2},
            "completion": "all_frames_applied"}
    assert encode_motion(decode_motion(body, "motion"))["completion"] == "all_frames_applied"
    for extra in ({"completion": "ignore_errors"}, {"solver_profile": "arm"}):
        with pytest.raises(ConfigurationError):
            decode_motion(body | extra, "motion")


@pytest.mark.parametrize("mode,post,status,passes", [
    ("all_frames_applied", (.7, .9), PluginControlStatus.SUCCEEDED, True),
    ("controller_done", (.7, .9), PluginControlStatus.SUCCEEDED, False),
    ("all_frames_applied", (.7, .5), PluginControlStatus.SUCCEEDED, False),
    ("all_frames_applied", (.7, .9), PluginControlStatus.CONTROL_FAILED, False),
])
def test_only_authored_position_check_is_omitted(monkeypatch, mode, post, status, passes):
    async def run():
        binding = _binding(config=_config(geometry=False))
        locked = _Scenario("run-mission", "a" * 64)
        action = _action()
        action["motions"]["close"]["joints"] = {"joint1": .2}
        action["motions"]["close"]["completion"] = mode
        locked._values[next(s for s in locked._values if s.value == "behavior")] = freeze(
            {"task": serial_task([action])})
        client = _Client([_Capture(_planning("live", (.8, .9), geometry=False), (.8, .9))],
                         post_positions=post, statuses=[status])
        events = _Events()
        monkeypatch.setattr(mission_module, "PluginClient", lambda _: client)
        plugin = plugin_factory().create(binding)
        context = PluginRuntimeContext("run-mission", "a" * 64, binding,
                                       _services(locked, "run-mission", "a" * 64, events=events))
        try:
            if passes:
                await plugin.prepare(context)
                # A bounded command must hand off before a global settling gate.
                plugin._settling_started = True
                plugin._settling = object()
                async def unexpected_settling(_action):
                    raise AssertionError("bounded closure must not wait for scene settling")
                monkeypatch.setattr(plugin, "_settle_action_boundary", unexpected_settling)
                await plugin.start()
                await asyncio.wait_for(plugin._worker, timeout=10.)
                assert any(t == "mission.settling.skipped" for t, _ in events.events)
                payload = next(p for t, p in events.events if t == "mission.motion.postprocessed")
                assert payload["verification_mode"] == "command_frames_applied"
                assert payload["contact_verified"] is False
                assert client.control_arguments[0][2] is False
            else:
                with pytest.raises(BlueprintExecutionError):
                    await _run(plugin, context)
                assert not any(t == "mission.motion.completed" for t, p in events.events)
        finally:
            await plugin.close()
    asyncio.run(run())
