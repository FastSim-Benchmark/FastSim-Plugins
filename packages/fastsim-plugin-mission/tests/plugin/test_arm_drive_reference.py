"""Owned drive references must not replace measured capture or collision checks."""
import asyncio
import copy
from dataclasses import replace

import pytest
from fastsim.plugins import PluginContractError

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.motions import JointMotion, MotionKind
from fastsim_plugin_mission.task.unisolver import MotionPlanResult, PlanStatus
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk

from .test_curobo_profile_runtime import _configured_plugin, _profiled_pose_motion
from .test_fastsim_contract import _binding


def reference(plugin, planning, positions=None, **scope):
    plugin._control_references.record_completed_positions(
        scope.get('run_id', planning.run_id), scope.get('generation', planning.generation),
        scope.get('session_id', planning.session_id), scope.get('entity_id', 'robots.arm'),
        positions if positions is not None else {'joint1': .402, 'joint2': .498},
    )


@pytest.mark.parametrize('value', [0, 'true', None])
def test_reference_option_rejects_non_boolean(value):
    with pytest.raises(PluginContractError, match='must be a boolean'):
        MissionPlugin(_binding(config={'preserve_drive_reference': value}))


@pytest.mark.parametrize('enabled', [False, True])
@pytest.mark.parametrize('kind', ['joints', 'pose'])
def test_real_arm_path_preserves_reference_only_when_enabled(monkeypatch, tmp_path, enabled, kind):
    async def scenario():
        plugin, target, lease, _, solver = await _configured_plugin(monkeypatch, tmp_path)
        plugin._preserve_drive_reference = enabled
        reference(plugin, lease.view)
        motion = (JointMotion('next', MotionKind.JOINTS, 'arm', {'joint1': .6}, solver_profile='left_curobo')
                  if kind == 'joints' else _profiled_pose_motion('next'))
        kwargs = {} if kind == 'joints' else {'pose_candidates': motion.target.pose.data}
        result = await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1, **kwargs)
        expected = (.6, .498) if kind == 'pose' and enabled else (.6, .5)
        assert result.positions == expected
        assert len(plugin._session.submissions) == 1
        chunk = plugin._session.submissions[0][0]
        drive_start = (.402, .498 if kind == 'pose' else .5) if enabled else (.4, .5)
        assert chunk.tracks[0].frames[0].values == drive_start
        assert solver.alignment_requests[0][1].state.position == (.4, .5)
        assert plugin._world_capture_evidence[-1].live_joint_positions == (.4, .5)
        assert len(solver.requests) == (2 if enabled else 1)
        if enabled:
            measured, final = (item[1] for item in solver.requests)
            assert measured.start_state.position == (.4, .5)
            assert final.options == measured.options
            assert final.collision_policy == measured.collision_policy
            assert final.start_state.position == drive_start
            assert result.postprocess_payload['drive_reference_continuity']['measured_start'] == (.4, .5)
        assert lease.closed
    asyncio.run(scenario())


@pytest.mark.parametrize('failure_call', [1, 2])
def test_failed_measured_or_reference_plan_never_submits(monkeypatch, tmp_path, failure_call):
    async def scenario():
        plugin, target, lease, _, solver = await _configured_plugin(monkeypatch, tmp_path)
        plugin._preserve_drive_reference = True
        reference(plugin, lease.view)
        original = solver.plan_to_joints
        calls = 0

        def solve(profile, request):
            nonlocal calls
            calls += 1
            return (SolverOk(MotionPlanResult(PlanStatus.INFEASIBLE))
                    if calls == failure_call else original(profile, request))

        monkeypatch.setattr(solver, 'plan_to_joints', solve)
        motion = JointMotion('next', MotionKind.JOINTS, 'arm', {'joint1': .6}, solver_profile='left_curobo')
        with pytest.raises(PluginContractError, match='failed'):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
        assert not plugin._session.submissions
        assert calls == failure_call
        assert lease.closed
    asyncio.run(scenario())


@pytest.mark.parametrize('scope', [{'run_id': 'other'}, {'generation': 2},
                                  {'session_id': 'other'}, {'entity_id': 'other'}])
def test_other_authority_scope_does_not_reuse_reference(monkeypatch, tmp_path, scope):
    async def scenario():
        plugin, target, lease, _, solver = await _configured_plugin(monkeypatch, tmp_path)
        reference(plugin, lease.view, **scope)
        start = solver.requests  # This helper must not call a solver or submit control.
        from fastsim_plugin_mission.task.unisolver import FrameId, JointState
        state = JointState('robots.arm', FrameId.world(), ('joint1', 'joint2'), (.4, .5))
        assert plugin._arm_drive_reference_start(lease.view, target, state, frozenset()) is None
        assert solver.requests is start and not solver.requests
    asyncio.run(scenario())


@pytest.mark.parametrize('positions', [{'joint1': .402}, {'joint1': .9, 'joint2': .5},
                                       {'joint1': float('nan'), 'joint2': .5}])
def test_partial_or_out_of_tracking_reference_is_rejected(monkeypatch, tmp_path, positions):
    async def scenario():
        from fastsim_plugin_mission.task.unisolver import FrameId, JointState
        plugin, target, lease, _, _ = await _configured_plugin(monkeypatch, tmp_path)
        reference(plugin, lease.view, positions)
        state = JointState('robots.arm', FrameId.world(), ('joint1', 'joint2'), (.4, .5))
        with pytest.raises(PluginContractError, match='drive reference continuity'):
            plugin._arm_drive_reference_start(lease.view, target, state, frozenset())
    asyncio.run(scenario())


def test_same_state_keeps_original_no_control_semantics(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, lease, _, solver = await _configured_plugin(monkeypatch, tmp_path)
        plugin._preserve_drive_reference = True
        reference(plugin, lease.view)
        motion = JointMotion('same', MotionKind.JOINTS, 'arm', {'joint1': .4}, solver_profile='left_curobo')
        result = await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
        assert result.postprocess_payload['control_submission'] == 'none_same_state'
        assert len(solver.requests) == 1 and not plugin._session.submissions
    asyncio.run(scenario())


def test_reference_start_does_not_hide_measured_start_drift(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, lease, _, _ = await _configured_plugin(monkeypatch, tmp_path)
        plugin._preserve_drive_reference = True
        reference(plugin, lease.view)
        changed = copy.deepcopy(lease.revalidation.validated_at.scene_state)
        articulation = changed.articulation_states[0]
        positions = list(articulation.positions)
        positions[articulation.joint_ids.index('canonical.joint1')] += .002
        articulation.positions = tuple(positions)
        lease.revalidation.validated_at.scene_state = changed
        monkeypatch.setattr(mission_module, '_CAPTURE_STALE_RETRY_LIMIT', 0)
        motion = JointMotion('next', MotionKind.JOINTS, 'arm', {'joint1': .6}, solver_profile='left_curobo')
        # The changed measurement equals the old drive reference, but must still
        # fail freshness relative to the original physical capture (.4).
        with pytest.raises(PluginContractError, match=r'CAPTURE_STALE.*arm trajectory start changed'):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
        assert not plugin._session.submissions
    asyncio.run(scenario())


def test_reference_change_during_planning_never_submits(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, lease, _, solver = await _configured_plugin(monkeypatch, tmp_path)
        plugin._preserve_drive_reference = True
        reference(plugin, lease.view)
        original = solver.plan_to_joints
        calls = 0

        def solve(profile, request):
            nonlocal calls
            calls += 1
            result = original(profile, request)
            if calls == 2:
                reference(plugin, lease.view, {'joint1': .403, 'joint2': .498})
            return result

        monkeypatch.setattr(solver, 'plan_to_joints', solve)
        monkeypatch.setattr(mission_module, '_CAPTURE_STALE_RETRY_LIMIT', 0)
        motion = JointMotion('next', MotionKind.JOINTS, 'arm', {'joint1': .6}, solver_profile='left_curobo')
        with pytest.raises(PluginContractError, match=r'CAPTURE_STALE.*drive reference changed'):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
        assert not plugin._session.submissions
    asyncio.run(scenario())


@pytest.mark.parametrize('boundary', ['none', 'start', 'both', 'end'])
def test_both_plans_keep_the_authored_contact_policy(monkeypatch, tmp_path, boundary):
    async def scenario():
        plugin, target, lease, _, solver = await _configured_plugin(monkeypatch, tmp_path)
        plugin._preserve_drive_reference = True
        reference(plugin, lease.view)
        motion = replace(_profiled_pose_motion('next'), allow_boundary_collision=boundary)
        await plugin._submit_profiled_arm_bounded(
            target=target, motion=motion, ordinal=1, pose_candidates=motion.target.pose.data,
        )
        measured, final = (r[1] for r in solver.requests)
        assert measured.allow_boundary_collision == final.allow_boundary_collision == boundary
    asyncio.run(scenario())


def test_explicit_held_axis_keeps_measured_position(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, lease, _, solver = await _configured_plugin(monkeypatch, tmp_path)
        plugin._preserve_drive_reference = True
        reference(plugin, lease.view)
        motion = JointMotion('next', MotionKind.JOINTS, 'arm', {'joint1': .6}, solver_profile='left_curobo')
        await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
        assert solver.requests[1][1].start_state.position == (.402, .5)
        assert all(frame.values[1] == .5 for frame in plugin._session.submissions[0][0].tracks[0].frames)
    asyncio.run(scenario())


@pytest.mark.parametrize('owned', [False, True])
def test_transition_is_rejected_without_submitting(monkeypatch, tmp_path, owned):
    from .test_joint_transition_runtime import _configured_plugin as transition_plugin
    from .test_joint_transition_runtime import motion

    async def scenario():
        plugin, target, lease, _, _ = await transition_plugin(monkeypatch, tmp_path)
        plugin._preserve_drive_reference = True
        if owned:
            reference(plugin, lease.view)
        with pytest.raises(PluginContractError, match='ordinary frozen-carrier'):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion(), ordinal=1)
        assert not plugin._session.submissions
        assert lease.closed
    asyncio.run(scenario())


def test_multi_pose_preserves_reference_and_authored_goals(monkeypatch, tmp_path):
    from .test_multi_pose_runtime import _motion

    async def scenario():
        plugin, target, lease, _, solver = await _configured_plugin(monkeypatch, tmp_path)
        plugin._preserve_drive_reference = True
        reference(plugin, lease.view)
        motion, candidates = _motion()
        await plugin._submit_profiled_arm_bounded(
            target=target, motion=motion, ordinal=1, pose_candidates=candidates,
        )
        measured, final = (request for _, request in solver.requests)
        assert final.goals == measured.goals
        assert final.start_state.position == (.402, .498)
        assert plugin._session.submissions[0][0].tracks[0].frames[0].values == (.402, .498)
        assert plugin._world_capture_evidence[-1].live_joint_positions == (.4, .5)
    asyncio.run(scenario())
