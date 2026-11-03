import asyncio
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from fastsim_plugin_mission.carrier_observation import CarrierSceneHistory
from fastsim_plugin_mission.plugin import MissionPlugin, _PlannedCarrierMoving

NAMES = ("forward", "side", "yaw")
IDS = ("joint.forward", "joint.side", "joint.yaw")
UNITS = ("m", "m", "rad")


def catalog():
    return NS(run_id="run", generation=1, articulations=(NS(
        entity_id="robot", joints=tuple(NS(authored_name=n, joint_id=j, position_unit=u)
                                       for n, j, u in zip(NAMES, IDS, UNITS, strict=True))),))


def scene(tick, time_s, positions=(1.0, 2.0, 5.488924503326416)):
    return NS(run_id="run", generation=1, sim_tick=tick, sim_time_s=time_s,
              articulation_states=(NS(entity_id="robot", joint_ids=IDS,
                                      positions=positions, position_units=UNITS),))


def history():
    result = CarrierSceneHistory(None, "robot", NAMES, 60, observations=None)
    for i in range(11):
        result.append(result.sample(catalog(), scene(24*i, 0.02*i)))
    return result


def test_capture_is_exact_window_endpoint_even_with_future_observations():
    result = history()
    result.append(result.sample(catalog(), scene(264, .22, (3.0, 4.0, 5.0))))
    evidence = result.evidence(catalog(), scene(240, .2))
    assert evidence.stationary and evidence.sample_count == 11
    assert not result.evidence(catalog(), scene(264, .22, (3.0, 4.0, 5.0))).stationary


def test_old_history_does_not_admit_a_fresh_capture():
    with pytest.raises(ValueError, match="coverage gap"):
        history().evidence(catalog(), scene(1200, 1.0))


def test_c0_proof_remains_bound_to_exact_capture_during_long_planning():
    result = history()
    proof = result.evidence(catalog(), scene(240, .2))
    for i in range(11, 400):
        result.append(result.sample(catalog(), scene(i*24, i*.02)))
    assert result.evidence(catalog(), scene(240, .2)) is proof
    with pytest.raises(ValueError, match="preceding observation"):
        result.evidence(catalog(), scene(240, .2, (1.0, 2.0, 5.5)))


def test_generation_change_is_rejected():
    result = history()
    with pytest.raises(ValueError, match="identity boundary"):
        result.append(replace(result.samples[-1], generation=2, tick=241, time_s=.201))


@pytest.mark.parametrize("captured", [
    scene(240, .2, (1.0, 2.0, 5.50)),
    scene(240, .2, (1.00001, 2.0, 5.488924503326416)),
    scene(240, .20001),
])
def test_same_tick_capture_conflict_is_rejected(captured):
    with pytest.raises(ValueError, match="same committed tick"):
        history().evidence(catalog(), captured)


def test_identical_capture_remains_stationary():
    assert history().evidence(catalog(), scene(240, .2)).stationary


def test_duplicate_tick_with_changed_pose_is_rejected():
    result = history()
    with pytest.raises(ValueError, match="same committed tick"):
        result.append(replace(result.samples[-1], positions=(0.0, 0.0, 0.0)))


@pytest.mark.parametrize("phase", ["C0", "C1"])
@pytest.mark.parametrize("axis", range(3))
@pytest.mark.parametrize("velocity,accepted", [
    (-0.020001, False), (-0.02, True), (-0.01374, True),
    (0.01374, True), (0.02, True), (0.020001, False),
])
def test_reported_carrier_velocity_threshold_is_inclusive(phase, axis, velocity, accepted):
    captured = scene(240, .2)
    velocities = tuple(velocity if i == axis else 0.0 for i in range(3))
    state = NS(joint_names=NAMES, position=captured.articulation_states[0].positions,
               velocity=velocities)
    target = NS(joint_ids=NAMES, position_units=UNITS)
    planning = NS(capture_id="capture", scene_catalog=catalog(), scene_state=captured)
    empty_history = CarrierSceneHistory(None, "robot", NAMES, 60, observations=None)
    if accepted:
        evidence = MissionPlugin._planned_carrier_stationary_evidence(
            state, target, NAMES, phase=phase, carrier_history=empty_history, planning=planning,
        )
        assert evidence.velocities == velocities
        assert evidence.velocity_abs_tolerance_si_per_s == 0.02
        assert evidence.measured_rest is None
    else:
        with pytest.raises(_PlannedCarrierMoving, match="lacks measured rest evidence"):
            MissionPlugin._planned_carrier_stationary_evidence(
                state, target, NAMES, phase=phase, carrier_history=empty_history, planning=planning,
            )


def test_velocity_outlier_requires_actual_capture_bound_rest_evidence():
    result = history()
    captured = scene(240, .2)
    state = NS(joint_names=NAMES, position=captured.articulation_states[0].positions,
               velocity=(0.0, 0.0, .021))
    target = NS(joint_ids=NAMES, position_units=UNITS)
    planning = NS(capture_id="capture", scene_catalog=catalog(), scene_state=captured)
    with pytest.raises(_PlannedCarrierMoving):
        MissionPlugin._planned_carrier_stationary_evidence(state, target, NAMES, phase="C1")
    evidence = MissionPlugin._planned_carrier_stationary_evidence(
        state, target, NAMES, phase="C1", carrier_history=result, planning=planning,
    )
    assert evidence.velocities == (0.0, 0.0, .021)
    assert evidence.measured_rest["capture_id"] == "capture"
    planning.scene_state = scene(240, .2, (1.0, 2.0, 5.50))
    state.position = planning.scene_state.articulation_states[0].positions
    with pytest.raises(_PlannedCarrierMoving):
        MissionPlugin._planned_carrier_stationary_evidence(
            state, target, NAMES, phase="C1", carrier_history=result, planning=planning,
        )


@pytest.mark.parametrize("wait_until_started", [False, True])
def test_observer_cancellation_closes_subscription(wait_until_started):
    async def scenario():
        entered = asyncio.Event()
        class Subscription:
            closed = False

            async def get_async(self, timeout):
                entered.set()
                await asyncio.Future()

            def close(self):
                self.closed = True

        sub = Subscription()
        service = NS(catalog=catalog, state=lambda: scene(0, 0))
        observations = NS(subscribe=lambda **kwargs: sub)
        result = CarrierSceneHistory(service, "robot", NAMES, 60, observations=observations)
        await result.start()
        if wait_until_started:
            await entered.wait()
        await result.close()
        assert sub.closed and result.task.done()

    asyncio.run(scenario())


def test_observer_failure_is_not_silently_ignored():
    async def scenario():
        class Subscription:
            closed = False

            async def get_async(self, timeout):
                return NS(run_id="different", generation=1, sim_tick=1, sim_time_s=.02)

            def close(self):
                self.closed = True

        sub = Subscription()
        service = NS(catalog=catalog, state=lambda: scene(0, 0))
        observations = NS(subscribe=lambda **kwargs: sub)
        result = CarrierSceneHistory(service, "robot", NAMES, 60, observations=observations)
        await result.start()
        with pytest.raises(ValueError, match="notification identity"):
            await result.task
        with pytest.raises(ValueError, match="notification identity"):
            result.check()
        with pytest.raises(ValueError, match="notification identity"):
            await result.close()
        assert sub.closed

    asyncio.run(scenario())


@pytest.mark.parametrize("failure", [RuntimeError, asyncio.CancelledError])
def test_motion_wrapper_always_closes_observer(failure):
    async def scenario():
        class Subscription:
            closed = False

            async def get_async(self, timeout):
                await asyncio.Future()

            def close(self):
                self.closed = True

        sub = Subscription()
        service = NS(catalog=catalog, state=lambda: scene(0, 0))
        observations = NS(subscribe=lambda **kwargs: sub)

        async def submit(**kwargs):
            assert kwargs["carrier_history"] is not None
            raise failure("original failure")

        plugin = NS(_blueprint_scene_query=service, _carrier_observations=observations, _motion_timeout_s=60,
                    _planning_pause=None,
                    _motion_solver=lambda motion: NS(motion=NS(lock_joints=())),
                    _controlled_carrier_for=lambda profile, target, lock_joints: NAMES,
                    _retain_logical_payload_fence=lambda target: None,
                    _release_logical_payload_fence=lambda target: None,
                    _submit_profiled_arm_observed=submit)
        with pytest.raises(failure, match="original failure"):
            await MissionPlugin._submit_profiled_arm_bounded(
                plugin, target=NS(entity_id="robot"), motion=NS(solver_profile="solver"), ordinal=1,
            )
        assert sub.closed

    asyncio.run(scenario())
