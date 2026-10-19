import asyncio
import copy
from dataclasses import replace

import pytest

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission.task.motions import JointMotion, MotionKind
from fastsim_plugin_mission.task.motions.transition import JointTransition
from fastsim_plugin_mission.task.unisolver import MotionPlanResult, PlanStatus
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk

from .test_curobo_profile_runtime import _configured_plugin as _base_plugin
from .test_curobo_profile_runtime import _Lease, _planning, _projection


async def _configured_plugin(monkeypatch, tmp_path):
    configured = await _base_plugin(monkeypatch, tmp_path)
    plugin = configured[0]
    config = plugin._solver_configuration
    backend = config.solvers[0]
    limits = {q: {"joint1": 10.0, "joint2": 10.0} for q in ("velocity", "acceleration", "jerk")}
    plugin._solver_configuration = replace(
        config, solvers=(replace(backend, motion=replace(backend.motion, limits=limits)),),
    )
    return configured


def motion(**kwargs):
    return JointMotion("bridge", MotionKind.JOINTS, "arm", {"joint1": 0.6}, solver_profile="left_curobo",
                       transition=JointTransition(({"joint1": 0.2}, {"joint1": 0.3}), try_direct=False), **kwargs)


@pytest.mark.parametrize("departure_fails", [False, True])
def test_live_path_prechecks_then_recaptures_without_replaying_approach(monkeypatch, tmp_path, departure_fails):
    async def scenario():
        plugin, target, lease, service, solver = await _configured_plugin(monkeypatch, tmp_path)
        original = solver.plan_to_joints
        attempts = []
        final_lease = _Lease(_planning(target, arm_positions=(0.31, 0.5)))
        final_lease.view.capture_id = "fresh-after-approach"
        final_lease.revalidation.result.planned_from_capture_id = "fresh-after-approach"
        final_lease.revalidation.submission.handle_id = "arm-submission-2"

        async def capture(**kwargs):
            assert lease.closed and lease.revalidation.closed
            assert len(plugin._session.submissions) == 1
            assert plugin._logical_payload_fences[(target.actor, target.entity_id)] == 1
            return final_lease

        original_projection = mission_module.capture_curobo_projection

        async def projection(*args, **kwargs):
            if args[1] is lease:
                return await original_projection(*args, **kwargs)
            return _projection(solver.source)

        monkeypatch.setattr(mission_module, "capture_curobo_projection", projection)
        original_submit = plugin._session.submit

        async def submit(chunk, **kwargs):
            result = await original_submit(chunk, **kwargs)
            monkeypatch.setattr(service, "capture", capture)
            return result

        monkeypatch.setattr(plugin._session, "submit", submit)

        def plan(profile, request):
            attempts.append(request)
            if len(attempts) <= 4:
                assert plugin._session.submissions == []
            else:
                assert len(plugin._session.submissions) == 1
                assert request.start_state.position == (0.31, 0.5)
                assert request.allow_boundary_collision == "none"
                if departure_fails:
                    return SolverOk(MotionPlanResult(PlanStatus.INFEASIBLE))
            if request.start_state.position[0] == 0.2:
                return SolverOk(MotionPlanResult(PlanStatus.INFEASIBLE))
            return original(profile, request)

        monkeypatch.setattr(solver, "plan_to_joints", plan)
        if departure_fails:
            with pytest.raises(mission_module.PluginContractError, match="infeasible"):
                await plugin._submit_profiled_arm_bounded(target=target, motion=motion(), ordinal=7)
        else:
            result = await plugin._submit_profiled_arm_bounded(target=target, motion=motion(), ordinal=7)
            assert result.positions == (0.6, 0.5)
            assert result.postprocess_payload["transition"]["selected_via"] == 1
            assert result.postprocess_payload["transition_handoff"] == "controller_done_then_recapture"
        assert len(attempts) == 5
        assert len(solver.contexts) == 2
        assert len(plugin._session.submissions) == (1 if departure_fails else 2)
        chunk, handle = plugin._session.submissions[0]
        assert handle is lease.revalidation.submission
        assert tuple(f.values for f in chunk.tracks[0].frames) == ((0.4, 0.5), (0.3, 0.5))
        if not departure_fails:
            final_chunk, final_handle = plugin._session.submissions[1]
            assert final_handle is final_lease.revalidation.submission
            assert final_chunk.chunk_id != chunk.chunk_id
            assert tuple(f.values for f in final_chunk.tracks[0].frames) == ((0.31, 0.5), (0.6, 0.5))
        assert lease.revalidation_calls == [(("robots.arm",), 30.0)]
        assert lease.closed and lease.revalidation.closed
        assert final_lease.closed
        assert not plugin._logical_payload_fences
        evidence = next(v for k, v in plugin._events.events if k == "mission.transition.planned")
        assert evidence["ordinal"] == 7 and evidence["status"] == "success"

    asyncio.run(scenario())


def test_cancellation_at_handoff_never_repeats_the_completed_approach(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, _, _, _ = await _configured_plugin(monkeypatch, tmp_path)
        calls = []

        async def fenced(**kwargs):
            calls.append(kwargs)
            assert plugin._logical_payload_fences[(target.actor, target.entity_id)] == 1
            if len(calls) == 1:
                return mission_module._CapturedMotionOutcome(
                    (0.2, 0.5), None, {"transition": {"selected_via": 0}},
                )
            raise asyncio.CancelledError

        monkeypatch.setattr(plugin, "_submit_profiled_arm_fenced", fenced)
        with pytest.raises(asyncio.CancelledError):
            await plugin._submit_profiled_arm_observed(target=target, motion=motion(), ordinal=7)
        assert len(calls) == 2
        assert calls[1]["motion"].transition is None
        assert calls[1]["attempt_base"] == mission_module._CAPTURE_STALE_RETRY_LIMIT + 1
        assert not plugin._logical_payload_fences

    asyncio.run(scenario())


@pytest.mark.parametrize("status", [PlanStatus.INFEASIBLE, PlanStatus.TIMEOUT, PlanStatus.CANCELLED, PlanStatus.ERROR])
def test_no_departure_means_no_control_or_revalidation(monkeypatch, tmp_path, status):
    async def scenario():
        plugin, target, lease, _, solver = await _configured_plugin(monkeypatch, tmp_path)
        original = solver.plan_to_joints

        def plan(profile, request):
            if request.start_state.position[0] != 0.4:
                return SolverOk(MotionPlanResult(status))
            return original(profile, request)

        monkeypatch.setattr(solver, "plan_to_joints", plan)
        with pytest.raises(mission_module.PluginContractError, match=f"failed with status {status.value}"):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion(), ordinal=7)
        assert plugin._session.submissions == []
        assert lease.revalidation_calls == []
        assert lease.closed

    asyncio.run(scenario())


def test_stale_real_state_rejects_successful_predicted_route(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, lease, _, solver = await _configured_plugin(monkeypatch, tmp_path)
        state = copy.deepcopy(lease.revalidation.validated_at.scene_state)
        arm = state.articulation_states[0]
        positions = list(arm.positions)
        positions[arm.joint_ids.index("canonical.joint1")] += 0.01
        arm.positions = tuple(positions)
        lease.revalidation.validated_at.scene_state = state
        monkeypatch.setattr(mission_module, "_CAPTURE_STALE_RETRY_LIMIT", 0)
        with pytest.raises(mission_module.PluginContractError, match="CAPTURE_STALE"):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion(), ordinal=7)
        assert len(solver.requests) == 2
        assert plugin._session.submissions == []
        assert lease.closed and lease.revalidation.closed

    asyncio.run(scenario())


def test_transition_cannot_expand_default_held_joint_policy(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, lease, _, solver = await _configured_plugin(monkeypatch, tmp_path)
        bad = JointMotion("bridge", MotionKind.JOINTS, "arm", {"joint1": 0.6}, solver_profile="left_curobo",
                          transition=JointTransition(({"joint2": 0.2},)))
        with pytest.raises(ValueError, match="hold_current"):
            await plugin._submit_profiled_arm_bounded(target=target, motion=bad, ordinal=7)
        assert not solver.requests and not plugin._session.submissions
        assert lease.closed

    asyncio.run(scenario())
