import asyncio
import copy

import pytest
from fastsim.plugins import PluginContractError

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.motions import JointMotion, MotionKind

from .test_curobo_profile_runtime import _configured_plugin, _projection
from .test_fastsim_contract import _binding


@pytest.mark.parametrize('value', [-1, 17, True, 1.5, '2'])
def test_invalid_arm_capture_retry_budget_is_rejected(value):
    with pytest.raises(PluginContractError, match='arm_capture_stale_retries'):
        MissionPlugin(_binding(config={'arm_capture_stale_retries': value}))


def test_unspecified_budget_preserves_existing_policy():
    plugin = MissionPlugin(_binding())
    assert plugin._arm_capture_stale_retries is None


@pytest.mark.parametrize('budget', [0, 2, 4])
def test_stale_arm_capture_stops_at_explicit_budget_without_submission(monkeypatch, tmp_path, budget):
    async def scenario():
        plugin, target, lease, service, solver = await _configured_plugin(
            monkeypatch, tmp_path, locked_joints={'gripper_leader': -.7},
        )
        plugin._arm_capture_stale_retries = budget
        validated = lease.revalidation.validated_at
        validated.scene_state = copy.deepcopy(validated.scene_state)
        articulation = validated.scene_state.articulation_states[0]
        positions = list(articulation.positions)
        positions[articulation.joint_ids.index('canonical.gripper_leader')] = -.699
        articulation.positions = tuple(positions)

        async def projection(*args, **kwargs):
            return _projection(solver.source)

        monkeypatch.setattr(mission_module, 'capture_curobo_projection', projection)
        motion = JointMotion('stale', MotionKind.JOINTS, 'arm', {'joint1': .6},
                             solver_profile='left_curobo')
        with pytest.raises(PluginContractError, match='CAPTURE_STALE'):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
        assert len(service.calls) == budget + 1
        assert not plugin._session.submissions
        assert lease.closed and lease.revalidation.closed

    asyncio.run(scenario())
