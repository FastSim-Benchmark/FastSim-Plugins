"""An explicit contact exit must resolve QP capability and its exact object reservation."""
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.motions import decode_motion
from fastsim_plugin_mission.task.pose.models import PoseFrame
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from tests.task.test_contact_exit_config import document


def program(*motions):
    return NS(units=(NS(motion_list=motions),))


def test_explicit_contact_exit_uses_wholebody_role_and_default_pose_stays_arm():
    motion = decode_motion(document(), '$')
    assert MissionPlugin._solver_profile_roles(program(motion))['contact_qp'].value == 'wholebody'
    ordinary = replace(motion, contact_exit=None, solver_profile='ordinary')
    roles = MissionPlugin._solver_profile_roles(program(motion, ordinary))
    assert roles['ordinary'].value == 'arm'
    with pytest.raises(PluginContractError, match='cannot serve both'):
        MissionPlugin._solver_profile_roles(program(motion, replace(ordinary, solver_profile='contact_qp')))


def test_world_target_still_reserves_and_resolves_explicit_contact_object():
    motion = decode_motion(document(), '$')
    motion = replace(motion, target=replace(motion.target,
                     pose=replace(motion.target.pose, frame=PoseFrame.WORLD, object=None, link=None)))
    assert MissionPlugin._task_pose_aliases(program(motion)) == ('microwave',)


@pytest.mark.parametrize('supported', [True, False])
def test_contact_exit_uses_wholebody_backend_not_arm_backend(supported):
    motion = decode_motion(document(), '$')
    plugin = object.__new__(MissionPlugin)
    config = WholeBodyQPConfig('unused.urdf', 'left_gripper_center') if supported else NS()
    declaration = NS(robot_model=NS(alias='g2', tool_frames=('left_gripper_center',), joint_names=('j',)),
                     motion=NS(lock_joints=()), config=config, backend='wholebody_qp')
    plugin._motion_solver = lambda _: declaration
    plugin._target_for_motion = lambda _: NS(entity_id='robots.g2', joint_ids=('j',),
                                            descriptor=NS(max_command_rate_hz=100.))
    plugin._solver_backends = {'contact_qp': 'wholebody_qp'}
    calls = []
    def native(profile):
        calls.append(profile)
        return NS(value=NS(joint_names=('j',)))
    session = NS(wholebody_backend=native)
    if supported:
        plugin._validate_arm_solver_targets(program(motion), session, NS(descriptors=()))
        assert ('contact_qp','g2') in plugin._arm_profile_targets
    else:
        with pytest.raises(PluginContractError, match='wholebody_qp'):
            plugin._validate_arm_solver_targets(program(motion), session, NS(descriptors=()))
    assert calls == ['contact_qp']


@pytest.mark.parametrize('count', [0, 1, 2])
def test_live_dispatch_never_sends_contact_exit_to_generic_arm(monkeypatch, count):
    import asyncio

    from fastsim_plugin_mission import _contact_exit_runtime
    motion = decode_motion(document(), '$')
    plugin = object.__new__(MissionPlugin)
    outcome = object()
    async def dedicated(host, **kwargs):
        assert host is plugin and kwargs['motion'] is motion
        return outcome
    monkeypatch.setattr(_contact_exit_runtime, 'run_contact_exit', dedicated)
    async def run():
        return await plugin._submit_captured_motion_bounded(
            object(), target=object(), motion=motion, ordinal=1,
            pose_candidates=tuple(object() for _ in range(count)),
        )
    if count == 1:
        assert asyncio.run(run()) is outcome
    else:
        with pytest.raises(PluginContractError, match='exactly one'):
            asyncio.run(run())


def test_legacy_planner_refuses_explicit_exit_before_any_arm_lookup():
    from fastsim_plugin_mission.task.solver.planner import OwnedUniSolverPlanner
    motion = decode_motion(document(), '$')
    planner = object.__new__(OwnedUniSolverPlanner)
    result = planner.solve_ee_pose(NS(motion=motion))
    assert result.error_code == 'CONTACT_EXIT_CAPTURE_REQUIRED'
