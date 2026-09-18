"""Direct-session physical paths share the captured path clock contract."""

import asyncio
from dataclasses import replace

import pytest
from fastsim.plugins import PluginContractError, PluginRuntimeContext, PluginServices
from fastsim_plugin_mission_test_support.clock import RunClock
from fastsim_plugin_mission_test_support.scene import JointScene
from fastsim_plugin_mission_test_support.solvers import numeric_plugin_factory

from tests.plugin.test_fastsim_contract import (
    _binding,
    _Control,
    _Events,
    _ExecutionSession,
    _Lifecycle,
    _Scenario,
    _Targets,
)


@pytest.mark.parametrize("policy", ["exact", "accumulate"])
@pytest.mark.parametrize("failure", [None, "timeout", "missing", "identity"])
def test_direct_path_clock_and_pre_submission_rejections(policy, failure):
    async def run():
        binding = _binding()
        plugin = numeric_plugin_factory().create(binding)
        scenario = _Scenario("run-mission", "a" * 64)
        clock = RunClock(scenario, rate_policy=policy)
        if failure == "missing":
            clock.snapshot = replace(clock.snapshot, physics_hz=None)
        if failure == "identity":
            clock.snapshot = replace(clock.snapshot, run_id="other-run")
        session = _ExecutionSession()
        services = PluginServices({
            "scenario.read": scenario, "run.info": clock,
            "scene.query": JointScene(_Targets().descriptors), "control.targets": _Targets(),
            "control": _Control(session), "event.publish": _Events(), "run.lifecycle": _Lifecycle(session),
        })
        await plugin.prepare(PluginRuntimeContext("run-mission", "a" * 64, binding, services))
        if failure == "timeout":
            plugin._motion_timeout_s = .11
        target = next(iter(plugin._targets.values()))
        submission = plugin._submit_direct_joint_motion(
            session, target=target, path=((.4, .4), (.2, .2), (0., 0.)),
            ordinal=1, motion_name="grid-test", interval_s=.05001,
        )
        if failure:
            with pytest.raises(PluginContractError):
                await submission
            assert session.chunks == []
        else:
            await submission
            times = tuple(frame.time_from_start_s for frame in session.chunks[0].tracks[0].frames)
            dt = 4 / 60 if policy == "exact" else .05001
            assert times == pytest.approx((0., dt, 2 * dt))
        await plugin.close()

    asyncio.run(run())
