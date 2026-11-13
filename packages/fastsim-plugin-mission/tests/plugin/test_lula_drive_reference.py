"""A completed public Lula path must replace the preceding cuRobo drive targets."""
import asyncio
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest
from fastsim.control import ChunkStatus
from fastsim.plugins import PluginContractError
from fastsim_plugin_mission_test_support.solvers import model_fixture

from fastsim_plugin_mission.task.unisolver import JointTrajectory, MotionPlanResult, PlanStatus
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk

from .test_curobo_profile_runtime import _configured_plugin, _profiled_pose_motion


@pytest.mark.parametrize('receipt', ['complete', 'partial', 'foreign_run', 'foreign_generation',
                                   'changed_session', 'boolean_count', 'missing_count',
                                   'no_session', 'same_state'])
def test_lula_updates_only_a_complete_owned_drive_reference(monkeypatch, tmp_path, receipt):
    async def scenario():
        plugin, target, lease, _, _ = await _configured_plugin(monkeypatch, tmp_path)
        planning = lease.view
        planning.profile = 'static'
        model, numeric = model_fixture()
        plugin._solver_configuration = NS(solvers=(NS(
            key='lula', robot_model=model, motion=numeric, robot_reference_link='base_link',
        ),))
        plugin._solver_session = NS(
            configure_motion=lambda *_: SolverOk(None), apply_arm_context=lambda *_: SolverOk(None),
            plan_to_pose=lambda _, request: SolverOk(MotionPlanResult(
                PlanStatus.SUCCESS, JointTrajectory(request.start_state.frame_id,
                    request.start_state.joint_names, (request.start_state.position,
                        request.start_state.position if receipt == 'same_state' else (.6, .7)), dt=.1),
                selected_goal_index=0,
                diagnostics={'generator': 'CapturedKinematics+LulaCSpace', 'collision_checked': False})),
        )
        monkeypatch.setattr(plugin, '_aligned_lula_robot_root',
            lambda _session, _profile, view, role, state, _link:
            plugin._captured_lula_robot_root(view, role, state.frame_id, robot_root_frame=None))
        live = NS(descriptor=target.descriptor, actor=target.actor, group=target.group,
                  entity_id=target.entity_id, joint_ids=target.joint_ids, positions=(.4, .5),
                  position_units=target.position_units, lower_limits=(-1., -1.), upper_limits=(1., 1.))
        source = NS(closed=False, view=NS(planning=planning, target=lambda *_: live))

        async def close():
            source.closed = True

        source.close = close

        async def capture(*_args, **_kwargs):
            return source

        session = plugin._session
        scope = (planning.run_id, planning.generation, session.session_id, target.entity_id)
        if receipt == 'no_session':
            plugin._session = None
        else:
            plugin._control_references.record_completed_positions(*scope, {'joint1': .4, 'joint2': .5})
        foreign_scope = ('foreign', planning.generation, session.session_id, target.entity_id)
        plugin._control_references.record_completed_positions(*foreign_scope, {'joint1': -.8})

        async def control(path, **_kwargs):
            assert receipt != 'same_state'
            observation = planning.observation_ref
            if receipt == 'foreign_run':
                observation = replace(observation, run_id='foreign')
            if receipt == 'foreign_generation':
                observation = replace(observation, generation=planning.generation+1)
            if receipt == 'changed_session':
                plugin._session = NS(session_id='replacement-session')
            terminal = NS(status=ChunkStatus.SUCCEEDED,
                reason_code='control.controller_converged', final_observation=observation,
                planned_frames=len(path), applied_frames=len(path)-(receipt == 'partial'),
                applied_batches=1)
            if receipt == 'boolean_count':
                terminal.applied_frames = True
            if receipt == 'missing_count':
                del terminal.planned_frames
            return NS(ok=True, raw=NS(terminal=terminal))

        client = NS(capture=capture, control=NS(joints=control))
        motion = replace(_profiled_pose_motion('contact'), solver_profile='lula')
        if receipt in ('complete', 'no_session', 'same_state'):
            await plugin._submit_lula_arm_bounded(client=client, target=target, motion=motion,
                ordinal=1, pose_candidates=motion.target.pose.data, grasp_collision_entity_id=None)
            # The QP's existing reference merge must now see the contact endpoint,
            # rather than silently commanding the earlier precontact pose.
            expected = ({} if receipt == 'no_session' else {'joint1': .4, 'joint2': .5}
                        if receipt == 'same_state' else {'joint1': .6, 'joint2': .7})
            assert plugin._control_references.positions(*scope) == expected
        else:
            with pytest.raises(PluginContractError):
                await plugin._submit_lula_arm_bounded(client=client, target=target, motion=motion,
                    ordinal=1, pose_candidates=motion.target.pose.data, grasp_collision_entity_id=None)
            assert plugin._control_references.positions(*scope) == {}
        assert plugin._control_references.positions(*foreign_scope) == {'joint1': -.8}
        assert source.closed

    asyncio.run(scenario())
