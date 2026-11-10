"""Contact-loaded motors retain only complete, owned applied drive references."""

import asyncio

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.task.motions import JointMotion, MotionKind
from tests.plugin.test_direct_joint_hold_bounds import _bounded_source, _prepared


@pytest.mark.parametrize("enabled,scope,previous,expected", [
    (False, "same", {"joint2": -.02}, -.0176),
    (True, "same", {}, -.0176),
    (True, "same", {"joint2": -.02}, -.02),
    (True, "foreign", {"joint2": -.02}, -.0176),
])
def test_contact_load_preserves_command_only_when_enabled_and_owned(
    monkeypatch, enabled, scope, previous, expected,
):
    async def run():
        source = _bounded_source("loaded", (.4, -.0176), lower=-.02, upper=0.)
        source.view.planning.run_id = "run-mission"
        source.view.planning.plan_digest = "a" * 64
        async with _prepared(monkeypatch, [source]) as (plugin, target, client, _events):
            plugin._preserve_direct_joint_reference = enabled
            session = plugin._session.session_id
            plugin._control_references.record_completed_positions(
                "run-mission" if scope == "same" else "another-run", 1,
                session, target.entity_id, previous,
            )
            original = client.control.joints

            async def acknowledged(*args, **kwargs):
                result = await original(*args, **kwargs)
                result.raw.terminal.planned_frames = result.raw.terminal.applied_frames = 2
                result.raw.terminal.applied_batches = 1
                return result

            monkeypatch.setattr(client.control, "joints", acknowledged)
            motion = JointMotion("open", MotionKind.JOINTS, target.actor,
                                 {"joint2": 0.}, completion="all_frames_applied")
            await plugin._submit_captured_motion_bounded(client, target=target, motion=motion, ordinal=1)
            assert client.paths == [((.4, expected), (.4, 0.))]
            assert source.view.target(target.actor, target.group).positions == (.4, -.0176)
            assert source.closed

    asyncio.run(run())


@pytest.mark.parametrize("previous,joints", [
    ({"joint2": -.021}, {"joint2": 0.}),
    ({"joint2": float("nan")}, {"joint2": 0.}),
    ({"joint2": -.02}, {"joint1": .5, "joint2": 0.}),
])
def test_invalid_or_partial_owned_reference_never_submits(monkeypatch, previous, joints):
    async def run():
        source = _bounded_source("invalid", (.4, -.0176), lower=-.02, upper=0.)
        source.view.planning.run_id = "run-mission"
        source.view.planning.plan_digest = "a" * 64
        async with _prepared(monkeypatch, [source]) as (plugin, target, client, _events):
            plugin._preserve_direct_joint_reference = True
            plugin._control_references.record_completed_positions(
                "run-mission", 1, plugin._session.session_id, target.entity_id, previous,
            )
            motion = JointMotion("open", MotionKind.JOINTS, target.actor,
                                 joints, completion="all_frames_applied")
            with pytest.raises(PluginContractError):
                await plugin._submit_captured_motion_bounded(client, target=target, motion=motion, ordinal=1)
            assert not client.paths and source.closed

    asyncio.run(run())


def test_partial_application_invalidates_owned_axes(monkeypatch):
    async def run():
        source = _bounded_source("partial", (.4, -.0176), lower=-.02, upper=0.)
        source.view.planning.run_id = "run-mission"
        source.view.planning.plan_digest = "a" * 64
        async with _prepared(monkeypatch, [source]) as (plugin, target, client, _events):
            plugin._preserve_direct_joint_reference = True
            scope = ("run-mission", 1, plugin._session.session_id, target.entity_id)
            plugin._control_references.record_completed_positions(*scope, {"joint2": -.02})
            original = client.control.joints

            async def partial(*args, **kwargs):
                result = await original(*args, **kwargs)
                result.raw.terminal.planned_frames = 2
                result.raw.terminal.applied_frames = result.raw.terminal.applied_batches = 1
                return result

            monkeypatch.setattr(client.control, "joints", partial)
            motion = JointMotion("open", MotionKind.JOINTS, target.actor,
                                 {"joint2": 0.}, completion="all_frames_applied")
            with pytest.raises(PluginContractError, match="complete actual frame application"):
                await plugin._submit_captured_motion_bounded(client, target=target, motion=motion, ordinal=1)
            assert plugin._control_references.positions(*scope) == {}

    asyncio.run(run())
