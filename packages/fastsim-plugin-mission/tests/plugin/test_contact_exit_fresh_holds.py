"""Fresh captures, not the planning snapshot, define uncommanded held geometry."""
import asyncio
from types import SimpleNamespace as NS

import pytest

from fastsim_plugin_mission import _contact_exit_runtime as runtime
from fastsim_plugin_mission import plugin as p
from tests.plugin.test_contact_exit_runtime import Harness
from tests.task.test_bounded_frame_plan import factory as _factory

factory = _factory


def held_harness(monkeypatch, factory, drift):
    h = Harness(monkeypatch, factory)
    h.target.joint_ids = ('slide_a',)
    h.target.position_units = ('m',)
    h.declaration.motion.lock_joints = ('slide_b',)
    h.declaration.motion.capture = lambda positions: NS(
        held_positions={'slide_b': positions['slide_b']},
        velocity_limits=h.declaration.motion.limits['velocity'],
    )
    capture = h._capture_robot_world_step

    async def fresh_capture(**kwargs):
        value = await capture(**kwargs)
        if h.captures >= 2:
            observed = drift(h.captures) if callable(drift) else drift
            h.q = h.robot.configuration({**h.robot.positions(h.q), 'slide_b': observed})
        return value

    async def submit(session, chunk, **kwargs):
        h.submits += 1
        last = chunk.tracks[0].frames[-1]
        positions = dict(zip(h.target.joint_ids, last.values, strict=True))
        h.refs.update(positions)
        h.q = h.robot.configuration({**h.robot.positions(h.q), **positions})

    h._capture_robot_world_step = fresh_capture
    h._submit_sealed_arm_control = submit
    return h


@pytest.mark.parametrize('drift', [-.0001, .0001])
def test_uncommanded_held_drift_uses_the_fresh_capture(monkeypatch, factory, drift):
    h = held_harness(monkeypatch, factory, drift)
    result = asyncio.run(h.run())
    assert result.postprocess_payload['all_declared_contacts_clear']
    assert h.submits > 0
    assert h.robot.positions(h.q)['slide_b'] == pytest.approx(drift)
    assert h.refs['slide_b'] == 0.  # The exit never sends a new target to this axis.


def test_held_geometry_is_refreshed_after_an_acknowledged_command(monkeypatch, factory):
    h = held_harness(monkeypatch, factory, lambda capture: .0001 if capture == 2 else -.0001)
    result = asyncio.run(h.run())
    assert result.postprocess_payload['all_declared_contacts_clear']
    assert h.submits > 1
    assert h.robot.positions(h.q)['slide_b'] == pytest.approx(-.0001)
    assert h.refs['slide_b'] == 0.


@pytest.mark.parametrize('kind', ['revolute', 'continuous'])
def test_uncommanded_held_angular_drift_keeps_its_existing_drive_reference(monkeypatch, factory, kind):
    def make():
        return factory(rotating_second=kind == 'revolute', continuous_second=kind == 'continuous')

    h = held_harness(monkeypatch, make, .0001)
    result = asyncio.run(h.run())
    assert result.postprocess_payload['all_declared_contacts_clear']
    assert h.robot.positions(h.q)['slide_b'] == pytest.approx(.0001)
    assert h.refs['slide_b'] == 0.


def test_a_drifting_held_axis_in_the_command_target_remains_rejected(monkeypatch, factory):
    h = held_harness(monkeypatch, factory, .0001)
    h.target.joint_ids = ('slide_a', 'slide_b')
    h.target.position_units = ('m', 'm')
    with pytest.raises(p.PluginContractError, match='held_position_mismatch'):
        asyncio.run(h.run())
    assert h.submits == 0


def test_a_candidate_cannot_move_a_held_axis_away_from_the_fresh_capture(monkeypatch, factory):
    original = runtime.ContactExitPlayback.propose

    def move_held(self, state):
        candidate = original(self, state)
        if candidate is None:
            return None
        positions = self.robot.positions(candidate)
        positions['slide_b'] += .0002
        return self.robot.configuration(positions)

    monkeypatch.setattr(runtime.ContactExitPlayback, 'propose', move_held)
    h = held_harness(monkeypatch, factory, .0001)
    with pytest.raises(p.PluginContractError, match='held_position_mismatch'):
        asyncio.run(h.run())
    assert h.submits == 0
