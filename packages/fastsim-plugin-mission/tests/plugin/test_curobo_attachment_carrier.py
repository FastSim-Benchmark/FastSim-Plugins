from __future__ import annotations

import asyncio
import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim_plugin_mission_test_support.solvers import model_fixture

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission.task.motions import AttachmentOperation, CuroboAttachmentMotion, MotionKind
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
    CuroboAttachmentSelection,
    solver_joint_state_sha256,
)
from tests.plugin.test_curobo_profile_runtime import _configured_plugin, _projection


@pytest.mark.parametrize('operation', [AttachmentOperation.ATTACH, AttachmentOperation.DETACH])
@pytest.mark.parametrize('position', [(0.0, 0.0, 0.0), (2.3, -4.1, 1.2), (-3.0, 0.7, -5.8)])
@pytest.mark.parametrize('corruption', [None, 'wrong_prefix', 'missing_root'])
def test_attachment_uses_captured_local_carrier_coordinates(monkeypatch, tmp_path, operation, position, corruption):
    async def scenario():
        carrier = ('base_x', 'base_y', 'base_yaw')
        plugin, target, lease, _, solver = await _configured_plugin(
            monkeypatch, tmp_path, carrier_position=position, locked_joints=dict.fromkeys(carrier, 0.0),
        )
        model, motion_profile = model_fixture(names=(*carrier, 'joint1', 'joint2'), locks=carrier)
        declaration = plugin._solver_configuration.solvers[0]
        plugin._solver_configuration = replace(plugin._solver_configuration, solvers=(
            replace(declaration, robot_model=model, motion=motion_profile),
        ))
        solver.source = replace(solver.source, joint_ids=model.joint_names)
        if corruption == 'wrong_prefix':
            solver.source = replace(solver.source, joint_ids=('base_y', 'base_x', 'base_yaw', 'joint1', 'joint2'))
        projection = _projection(solver.source, carrier_yaw=0.4)
        if corruption == 'missing_root':
            projection = replace(projection, simulator_alignment=replace(
                projection.simulator_alignment, link_world_poses=(replace(
                    projection.simulator_alignment.link_world_poses[0], link_id='unrelated_link',
                ),),
            ))

        async def capture_projection(*_args, **_kwargs):
            return projection

        monkeypatch.setattr(mission_module, 'capture_curobo_projection', capture_projection)
        plugin._attachment_entity_ids = {'mug': 'objects.mug'}
        if operation is AttachmentOperation.DETACH:
            plugin._curobo_attachment_selections['left_curobo'] = CuroboAttachmentSelection('objects.mug')
        motion = CuroboAttachmentMotion(
            name='change', kind=MotionKind.CUROBO_ATTACHMENT, solver_profile='left_curobo',
            operation=operation, object='mug', robot='robot',
        )
        if corruption:
            selections = dict(plugin._curobo_attachment_selections)
            message = 'exact ordered x/y/yaw prefix' if corruption == 'wrong_prefix' else 'one exact solver-root'
            with pytest.raises(mission_module.PluginContractError, match=message):
                await plugin._execute_curobo_attachment_motion(
                    action_name='change-payload', motion=motion, target=target, ordinal=1,
                )
            assert not solver.contexts and not solver.alignment_requests
            assert plugin._curobo_attachment_selections == selections
            assert lease.closed and not plugin._session.submissions
            return
        await plugin._execute_curobo_attachment_motion(
            action_name='change-payload', motion=motion, target=target, ordinal=1,
        )
        _, request, alignment = solver.alignment_requests[-1]
        context = solver.contexts[-1][1]
        # A frozen model holds the virtual carrier at zero even away from the world origin.
        assert dict(solver.lock_updates[-1]) == dict.fromkeys(carrier, 0.0)
        assert request.state.position == (0.0, 0.0, 0.0, 0.4, 0.5)
        assert request.state.joint_names == model.joint_names
        x, y, yaw = position
        root = projection.robot_root.pose
        assert context.robot_root.pose.position == pytest.approx((
            root.position[0] + math.cos(0.4) * x - math.sin(0.4) * y,
            root.position[1] + math.sin(0.4) * x + math.cos(0.4) * y,
            root.position[2],
        ))
        expected_rotation = (math.cos((0.4 + yaw) / 2), 0.0, 0.0, math.sin((0.4 + yaw) / 2))
        dot = sum(a * b for a, b in zip(context.robot_root.pose.quaternion, expected_rotation, strict=True))
        assert abs(dot) == pytest.approx(1)
        assert request.robot_root == context.robot_root
        assert alignment.solver_root_world_pose.position_m == context.robot_root.pose.position
        assert alignment.joint_state_sha256 == solver_joint_state_sha256(
            request.state.robot_id, request.state.joint_names, request.state.position,
        )
        assert context.collision_world is projection.collision_world
        assert context.attachments is projection.attachments
        assert context.native_filter_root == projection.native_filter_root
        assert lease.closed
        assert not plugin._session.submissions

    asyncio.run(scenario())


@pytest.mark.parametrize("compound", [False, True])
@pytest.mark.parametrize("reject_capture", [False, True])
def test_same_profile_compound_registration_is_object_specific_and_transactional(
    monkeypatch, tmp_path, compound, reject_capture,
):
    async def scenario():
        carrier = ('base_x', 'base_y', 'base_yaw')
        plugin, target, lease, _, solver = await _configured_plugin(
            monkeypatch, tmp_path, locked_joints=dict.fromkeys(carrier, 0.),
        )
        model, motion_profile = model_fixture(names=(*carrier, 'joint1', 'joint2'), locks=carrier)
        declaration = plugin._solver_configuration.solvers[0]
        plugin._solver_configuration = replace(plugin._solver_configuration, solvers=(replace(
            declaration, robot_model=model, motion=motion_profile,
            config=replace(declaration.config, compound_payloads=compound),
        ),))
        plugin._curobo_profile_targets[('left_curobo', target.actor)] = target
        lease.view.scene_catalog.links = (SimpleNamespace(
            entity_id=target.entity_id, link_id='links.arm.base', authored_name='base_link',
        ),)
        solver.source = replace(solver.source, joint_ids=model.joint_names)
        projection = _projection(solver.source)
        plugin._attachment_entity_ids = {'mug': 'objects.mug', 'bowl': 'objects.bowl'}
        captures = []

        async def capture(*_args, **kwargs):
            captures.append(tuple(s.object_entity_id for s in kwargs['attachment_selections']))
            if reject_capture and len(captures) == 2:
                raise RuntimeError('capture rejected')
            return projection

        monkeypatch.setattr(mission_module, 'capture_curobo_projection', capture)

        async def change(name, operation):
            await plugin._execute_curobo_attachment_motion(
                action_name='payload', target=target, ordinal=1,
                motion=CuroboAttachmentMotion(
                    name='payload', kind=MotionKind.CUROBO_ATTACHMENT, robot='robot',
                    solver_profile='left_curobo', operation=operation,
                    object=name, link='base_link',
                ),
            )

        await change('mug', AttachmentOperation.ATTACH)
        first = dict(plugin._curobo_attachment_selections)
        if not compound:
            with pytest.raises(mission_module.PluginContractError, match='already has an explicit payload'):
                await change('bowl', AttachmentOperation.ATTACH)
            assert plugin._curobo_attachment_selections == first and len(captures) == 1
        elif reject_capture:
            with pytest.raises(RuntimeError, match='capture rejected'):
                await change('bowl', AttachmentOperation.ATTACH)
            assert plugin._curobo_attachment_selections == first
        else:
            await change('bowl', AttachmentOperation.ATTACH)
            assert set(captures[-1]) == {'objects.mug', 'objects.bowl'}
            with pytest.raises(mission_module.PluginContractError, match='already has an explicit payload'):
                await change('mug', AttachmentOperation.ATTACH)
            await change('bowl', AttachmentOperation.DETACH)
            assert captures[-1] == ('objects.mug',)
            assert plugin._curobo_attachment_selections == first
        assert lease.closed and not plugin._session.submissions
        assert not plugin._logical_payload_transitions

    asyncio.run(scenario())
