import asyncio
import math
from types import SimpleNamespace as NS

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.settling import SettlingPolicy, pose_change, settling_policy, wait_for_settling


def state(tick, x=0.0, generation=1):
    pose = NS(frame_id="world", xyz_m=(x, 0.0, 0.0), quat_xyzw=(0.0, 0.0, 0.0, 1.0))
    return NS(run_id="run", generation=generation, catalog_revision=1, catalog_content_sha256="a" * 64, sim_tick=tick,
              sim_time_s=tick / 60, entity_states=(NS(entity_id="object", pose=pose),), link_states=())


class Service:
    def __init__(self, states):
        self.states = iter(states)
        self.current = next(self.states)
        self.closed = False
        self.state_reads = 0

    def state(self):
        raise AssertionError("settling must not refresh complete planning state")

    def pose_state(self):
        self.state_reads += 1
        return self.current

    def subscribe(self, capacity):
        return self

    async def get_async(self, timeout):
        try:
            self.current = next(self.states)
            return self.current
        except StopIteration:
            raise TimeoutError from None

    def close(self):
        self.closed = True


@pytest.mark.asyncio
async def test_settled_scene_returns_at_first_qualified_window():
    service = Service([state(0), state(6), state(12), state(18, 1)])
    result = await wait_for_settling(service, SettlingPolicy(), service)
    assert result["sim_tick"] == 12
    assert service.state_reads == 3
    assert service.closed


@pytest.mark.asyncio
@pytest.mark.parametrize("first_tick", [6, 24, 30, 4098])
async def test_exact_window_does_not_wait_an_extra_sample_for_roundoff(first_tick):
    service = Service([state(first_tick), state(first_tick + 6), state(first_tick + 12)])
    result = await wait_for_settling(service, SettlingPolicy(), service)
    assert result["sim_tick"] == first_tick + 12
    assert result["samples"] == 3
    assert service.state_reads == 3
    assert service.closed


@pytest.mark.asyncio
async def test_window_still_requires_three_samples_and_full_simulation_duration():
    service = Service([state(0), state(12)])
    with pytest.raises(PluginContractError, match="deadline"):
        await wait_for_settling(service, SettlingPolicy(), service)
    assert service.state_reads == 2
    assert service.closed

    service = Service([state(0), state(6), state(12)])
    with pytest.raises(PluginContractError, match="deadline"):
        await wait_for_settling(service, SettlingPolicy(window_s=.20001), service)
    assert service.closed


@pytest.mark.asyncio
async def test_motion_restarts_window_and_duplicate_ticks_do_not_count():
    service = Service([state(0), state(6, .002), state(6, .002), state(12, .002), state(19, .002)])
    result = await wait_for_settling(service, SettlingPolicy(), service)
    assert result["sim_tick"] == 19
    assert service.closed


@pytest.mark.asyncio
async def test_unsettled_scene_fails_and_closes_subscription():
    service = Service([state(0), state(6, .002), state(12, .004)])
    with pytest.raises(PluginContractError, match="deadline"):
        await wait_for_settling(service, SettlingPolicy(), service)
    assert service.closed


def test_identity_change_is_rejected():
    with pytest.raises(PluginContractError, match="identity"):
        pose_change(state(0), state(1, generation=2))


def test_rotation_is_measured_and_quaternion_sign_is_equivalent():
    before, after = state(0), state(1)
    after.entity_states[0].pose.quat_xyzw = (0, 0, math.sin(.01 / 2), math.cos(.01 / 2))
    assert pose_change(before, after)[1] == pytest.approx(.01)
    after.entity_states[0].pose.quat_xyzw = (0, 0, 0, -1)
    assert pose_change(before, after) == (0, 0)


@pytest.mark.asyncio
async def test_cancellation_closes_wait_subscription():
    ready = asyncio.Event()

    class WaitingService(Service):
        async def get_async(self, timeout):
            ready.set()
            await asyncio.Event().wait()

    service = WaitingService([state(0)])
    task = asyncio.create_task(wait_for_settling(service, SettlingPolicy(), service))
    await ready.wait()
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert service.closed


@pytest.mark.parametrize("value", [{"window_s": 0}, {"linear_m": True}, {"angular_rad": float("nan")}, {"unknown": 1}])
def test_invalid_policy_rejected(value):
    with pytest.raises(PluginContractError):
        settling_policy(value)


@pytest.mark.asyncio
async def test_passive_link_motion_is_reported_and_requires_a_new_full_window():
    samples = [state(tick) for tick in (0, 6, 12, 18)]
    for index, sample in enumerate(samples):
        sample.link_states = (NS(link_id="passive-finger", pose=NS(
            frame_id="world", xyz_m=(0.0 if index == 0 else .002, 0.0, 0.0),
            quat_xyzw=(0.0, 0.0, 0.0, 1.0),
        )),)
    service = Service(samples)
    progress = []
    result = await wait_for_settling(service, SettlingPolicy(), service, on_progress=progress.append)
    assert result["sim_tick"] == 18
    assert result["resets"] == 1
    assert result["pose_reads"] == 4
    assert result["window_elapsed_s"] == pytest.approx(.2)
    assert len(progress) == 1
    assert progress[0]["moving_pose_count"] == 1
    assert progress[0]["movers"] == [{"pose_id": "link:passive-finger", "linear_m": .002, "angular_rad": 0.0}]
    assert service.closed


@pytest.mark.asyncio
async def test_return_to_start_after_movement_does_not_reuse_old_stillness():
    service = Service([state(0), state(6, .002), state(12), state(18), state(24)])
    result = await wait_for_settling(service, SettlingPolicy(), service)
    assert result["sim_tick"] == 24
    assert result["resets"] == 2
    assert result["samples"] == 3


@pytest.mark.asyncio
async def test_progress_is_bounded_but_all_moving_poses_participate():
    samples = [state(tick) for tick in (0, 6, 12, 18)]
    for index, sample in enumerate(samples):
        sample.link_states = tuple(NS(link_id=f"link-{i}", pose=NS(
            frame_id="world", xyz_m=(0.0 if index == 0 else (i + 1) * .001, 0.0, 0.0),
            quat_xyzw=(0.0, 0.0, 0.0, 1.0),
        )) for i in range(9))
    service = Service(samples)
    progress = []
    result = await wait_for_settling(service, SettlingPolicy(), service, on_progress=progress.append)
    assert result["sim_tick"] == 18
    assert progress[0]["moving_pose_count"] == 9
    assert len(progress[0]["movers"]) == 5
    assert progress[0]["movers"][0]["pose_id"] == "link:link-8"


@pytest.mark.asyncio
@pytest.mark.parametrize("mutation", ["layout", "frame", "time", "catalog_digest"])
async def test_pose_only_observation_still_rejects_invalid_snapshots(mutation):
    first, second = state(0), state(6)
    if mutation == "layout":
        second.entity_states = ()
    elif mutation == "frame":
        second.entity_states[0].pose.frame_id = "other"
    elif mutation == "time":
        second.sim_time_s = -.1
    else:
        second.catalog_content_sha256 = "b" * 64
    service = Service([first, second])
    with pytest.raises(PluginContractError):
        await wait_for_settling(service, SettlingPolicy(), service)
    assert service.closed


@pytest.mark.asyncio
async def test_real_pose_snapshot_keeps_full_passive_and_entity_coverage():
    from fastsim.api.scene import EntityState, LinkState, Pose, ScenePoseSnapshot, Twist

    snapshots = []
    for tick in (0, 6, 12):
        pose = Pose("world", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        twist = Twist("world", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        snapshots.append(ScenePoseSnapshot(
            run_id="run", generation=1, sim_tick=tick, sim_time_s=tick / 60,
            captured_monotonic_ns=tick + 1, catalog_revision=1, catalog_content_sha256="a" * 64,
            entity_states=(EntityState("cup", pose, twist),),
            link_states=(LinkState("passive-finger", pose, twist),),
        ))
    assert not hasattr(snapshots[0], "articulation_states")
    service = Service(snapshots)
    result = await wait_for_settling(service, SettlingPolicy(), service)
    assert result["sim_tick"] == 12
    assert result["pose_reads"] == 3
    assert result["resets"] == 0


@pytest.mark.asyncio
async def test_prepare_rejects_scene_service_without_pose_capability():
    from fastsim.plugins import PluginRuntimeContext, PluginServices
    from fastsim_plugin_mission_test_support.scene import JointScene
    from fastsim_plugin_mission_test_support.solvers import numeric_plugin_factory

    from tests.plugin.test_fastsim_contract import _binding, _Control, _Events, _ExecutionSession, _Scenario, _Targets

    binding = _binding(config={"settling": {}})
    plugin = numeric_plugin_factory().create(binding)
    scene = JointScene(_Targets().descriptors)
    legacy = NS(service_id=scene.service_id, catalog=scene.catalog, state=scene.state, subscribe=scene.subscribe)
    services = PluginServices({
        "scene.query": legacy, "scenario.read": _Scenario("run-mission", "a" * 64),
        "control.targets": _Targets(), "control": _Control(_ExecutionSession()), "event.publish": _Events(),
    })
    with pytest.raises(PluginContractError, match="pose-state capability"):
        await plugin.prepare(PluginRuntimeContext("run-mission", "a" * 64, binding, services))
