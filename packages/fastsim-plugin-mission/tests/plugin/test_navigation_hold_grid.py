"""Long navigation endpoint holds retain the original integer sample grid."""
import asyncio
from dataclasses import replace

import pytest
from fastsim.control.scheduling import compile_track_schedule
from fastsim.plugins import PluginRuntimeContext
from fastsim.plugins.easy import PluginControlStatus

from fastsim_plugin_mission import navigation_timing
from tests.plugin import test_navigation_runtime as runtime


@pytest.mark.parametrize("minimum_duration,divisor", [(63.7, 1), (63.95, 1), (70., 2)])
def test_long_navigation_hold_is_admitted_on_original_tick_grid(monkeypatch, tmp_path, minimum_duration, divisor):
    async def scenario():
        descriptors = tuple(replace(d, max_command_rate_hz=60.) for d in runtime._NavigationTargets.descriptors)
        monkeypatch.setattr(runtime._NavigationTargets, "descriptors", descriptors)
        original = runtime._Capture(
            runtime._planning("original", (0., 0., 0.), collision_aware=True, sim_tick=10), (0., 0., 0.))
        post = runtime._Capture(
            runtime._planning("post", (.8, 0., 0.), collision_aware=False, sim_tick=1003), (.8, 0., 0.))
        client = runtime._NavigationClient([original, post], [PluginControlStatus.SUCCEEDED])
        runtime._install_runtime(monkeypatch, builder=runtime._WorldBuilder(),
                                 solver=runtime._SolverSession(runtime._path), client=client)
        monkeypatch.setattr(runtime.mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        parameterize = navigation_timing.parameterize_se2
        generated = []

        def long_trajectory(request):
            result = parameterize(replace(request, minimum_duration_s=minimum_duration))
            generated.append(result)
            return result

        monkeypatch.setattr(navigation_timing, "parameterize_se2", long_trajectory)
        original_admit = runtime._PublicSubmission.wait_admitted_async
        admitted = []

        async def admit_on_real_clock(submission, timeout=None):
            track = submission._chunk.tracks[0]
            schedule = compile_track_schedule(track, physics_dt_seconds=1/60, rate_policy="exact")
            assert schedule.due_tick_offsets == tuple(i * divisor for i in range(len(track.frames)))
            admitted.append(schedule)
            return await original_admit(submission, timeout)

        monkeypatch.setattr(runtime._PublicSubmission, "wait_admitted_async", admit_on_real_clock)
        config = runtime._config()
        config.update(motion_duration_s=.5, motion_timeout_s=120.)
        binding = runtime._binding(config=config)
        plugin = runtime.plugin_factory().create(binding)
        try:
            await runtime._run(plugin, PluginRuntimeContext(runtime._RUN_ID, runtime._PLAN_DIGEST, binding,
                runtime._services(runtime._NavigationScenario(), runtime._Events(), runtime._Lifecycle())))
            assert len(admitted) == 1
            base = generated[0]
            path = client.submitted_paths[0]
            assert path[:len(base.positions)] == base.positions
            assert path[len(base.positions):] == (base.positions[-1],) * (30 // divisor)
            assert all(abs(t-i*divisor/60) < 1e-12 for i, t in enumerate(client.timelines[0]))
        finally:
            await plugin.close()

    asyncio.run(scenario())
