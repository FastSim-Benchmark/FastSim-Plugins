"""Host transactions use a complete native path and fresh measured captures."""
import asyncio
from dataclasses import replace
from types import SimpleNamespace as NS

import numpy as np
import pytest

from fastsim_plugin_mission import _contact_exit_runtime as runtime
from fastsim_plugin_mission import plugin as p
from fastsim_plugin_mission.task.unisolver import FrameId, Ok, Pose
from tests.task.test_bounded_frame_plan import factory as _factory
from tests.task.test_contact_exit_plan import context

factory = _factory


def test_host_forwards_each_declared_geometry_to_the_native_complete_plan(monkeypatch,factory):
    h=Harness(monkeypatch,factory)
    original=h.capture.state
    def state(view):
        value=original(view)
        body=replace(value.obstacles[0],name='body')
        value.obstacles=(*value.obstacles,body)
        value.contact_obstacle_names=('button','body')
        value.contact_bindings=(('button',('tool_a',)),('body',('tool_a',)))
        return value
    h.capture.state=state
    asyncio.run(h.run())
    assert h.submits>0 and 'mission.contact_exit.planned' in h.events


class Harness:
    def __init__(self, monkeypatch, factory, failure=None):
        backend, numerical, robot, button, limits = context(factory)
        self.robot = robot
        self.q = robot.q0.copy()
        self.refs = robot.positions(self.q)
        if failure == 'jump':
            self.refs['slide_a'] = .5
        self.events = []
        self.closed = []
        self.captures = 0
        self.submits = 0
        self.failure = failure
        self.numerical = numerical
        self._planning = object()
        self._session = NS(session_id='session')
        self._run_id = 'run'
        self._plan_digest = 'plan'
        self._motion_timeout_s = 30.
        self._pose_entity_ids = {'microwave': 'microwave'}
        self._control_references = NS(positions=lambda *args: dict(self.refs))
        self._solver_session = NS(wholebody_backend=lambda _: Ok(NS(start=lambda: numerical)),
                                  configure_motion=lambda *args: Ok(None))
        self.declaration = NS(config=backend.config, robot_reference_link='base',
                              robot_model=NS(limits=limits),
                              motion=NS(lock_joints=(), limits=limits,
                                        capture=lambda positions: NS(
                                            held_positions={}, velocity_limits=limits['velocity'])))
        self.target = NS(descriptor='target', entity_id='robot', joint_ids=tuple(robot.independent),
                         position_units=('m','m'), group='arm', controller_id='joint.passthrough@1',
                         command_space_id='joint.position@1')
        self.motion = NS(contact_exit=NS(object='microwave',robot_frames=('tool_a',), max_measured_replans=0),
                         solver_profile='qp',name='exit',ee='tool_a')
        import pinocchio as pin
        self.capture = NS(robot=robot, physical_positions=dict, solver_positions=dict)
        def state(view):
            return NS(positions=robot.positions(self.q), q=self.q.copy(), root=pin.SE3.Identity(),
                      obstacles=(button,), contact_obstacle_names=('button',), sim_time_s=self.captures*.05,
                      contact_bindings=(('button', ('tool_a',)),))
        self.capture.state = state
        monkeypatch.setattr(runtime, 'ContactExitCapture', lambda *a: self.capture)
        # The existing Host builder/executor has its own public-contract tests;
        # keep this test on capture order, native planning and reference ACKs.
        monkeypatch.setattr(runtime, 'ControlChunk', lambda **kw: NS(**kw))

    def _motion_solver(self, motion): return self.declaration
    def _solver_carrier_for(self, *args): return ()
    def _validate_tree_holds(self, *args): pass
    def _publish(self, topic, payload): self.events.append(topic)
    def _captured_world_pose_goals(self, *args):
        x = .01 if self.failure == 'plan' else -.02
        return (NS(poses={'tool_a': Pose(FrameId.world(),(x,0.,0.),(1.,0.,0.,0.))}),)
    async def _run_retained_thread(self, label, fn, *args, **kwargs):
        return fn(*args)
    async def _capture_robot_world_step(self, *, resources, **kwargs):
        self.captures += 1
        resources.callback(self.closed.append, self.captures)
        if self.failure == 'identity' and self.captures == 2:
            self._plan_digest = 'other'
        if self.failure == 'references' and self.captures == 3:
            self.refs['slide_a'] += .001
        view = NS(run_id='run', generation=1, plan_digest='plan', targets=('target',),
                  capture_id=str(self.captures), observation_ref=NS(sequence=self.captures))
        return NS(validated_at=view, submission=object(), result=NS(dependency=None), provenance_details={})
    async def _submit_sealed_arm_control(self, session, chunk, **kwargs):
        assert self.captures >= 2 and 'mission.contact_exit.planned' in self.events
        self.submits += 1
        if self.failure == 'stale_forever' or (self.failure == 'stale' and self.submits == 1):
            raise p._UnappliedSealedCaptureStale('CAPTURE_STALE','zero frames')
        if self.failure == 'partial':
            raise RuntimeError('partial application failure')
        if self.failure == 'cancel':
            raise asyncio.CancelledError
        last = chunk.tracks[0].frames[-1]
        self.refs = dict(zip(self.target.joint_ids, last.values, strict=True))
        self.q = self.robot.configuration(self.refs)
        return NS()
    async def run(self):
        return await runtime.run_contact_exit(self,target=self.target,motion=self.motion,
                                               ordinal=1,pose_candidates=(object(),))


@pytest.mark.parametrize('failure', [None, 'stale'])
def test_real_native_plan_reacquires_and_reaches_measured_exit(monkeypatch, factory, failure):
    h=Harness(monkeypatch,factory,failure)
    result=asyncio.run(h.run())
    assert result.postprocess_payload['all_declared_contacts_clear']
    assert result.positions[0] == pytest.approx(-.02,abs=.002)
    assert h.numerical.closed and len(h.closed)==h.captures
    assert h.captures>h.submits


@pytest.mark.parametrize('failure,error,match', [
    ('identity',p.PluginContractError,'exact Run'),
    ('references',p.PluginContractError,'acknowledged drive'),
    ('partial',RuntimeError,'partial application'),
    ('cancel',asyncio.CancelledError,None),
])
def test_identity_reference_partial_and_cancellation_fail_closed(monkeypatch,factory,failure,error,match):
    h=Harness(monkeypatch,factory,failure)
    with pytest.raises(error,match=match):
        asyncio.run(h.run())
    assert h.numerical.closed and len(h.closed)==h.captures
    if failure in {'partial','cancel'}:
        assert h.submits==1
    if failure=='identity':
        assert h.submits==0
    if failure == 'references':
        assert h.submits == 1  # The injected external reference never reaches a second command.
        assert h.q[0] != pytest.approx(h.refs['slide_a'])
    else:
        np.testing.assert_allclose(h.q, h.robot.configuration(h.refs))


@pytest.mark.parametrize('failure,error,match', [
    ('plan',ValueError,'QP path rejected'),
    ('jump',p.PluginContractError,'reference increment'),
    ('stale_forever',p._UnappliedSealedCaptureStale,'zero frames'),
])
def test_failed_plan_reference_jump_and_stale_budget_never_apply(monkeypatch,factory,failure,error,match):
    h=Harness(monkeypatch,factory,failure)
    with pytest.raises(error,match=match):
        asyncio.run(h.run())
    np.testing.assert_allclose(h.q,h.robot.q0)
    assert h.numerical.closed and len(h.closed)==h.captures
    if failure in {'plan','jump'}:
        assert h.submits==0
    else:
        assert h.submits==p._CAPTURE_STALE_RETRY_LIMIT+1
