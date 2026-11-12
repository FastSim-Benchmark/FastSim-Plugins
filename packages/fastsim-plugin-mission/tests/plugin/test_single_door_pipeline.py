"""The one-step pipeline overlaps computation but never speculative authority."""
import asyncio
from contextlib import AsyncExitStack
from types import SimpleNamespace as NS

import pytest

from fastsim_plugin_mission import plugin as p
from fastsim_plugin_mission._single_door_pipeline import run_single_door_pipeline
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand


class Observation:
    def __init__(self, tick):
        self.sim_tick = tick


class Harness:
    def __init__(self, monkeypatch, *, stale=False, fail=False, change_identity=False):
        self.events = []; self.closed = []; self.refs = {'j': 0.}; self.q = 0.
        self._session = NS(session_id='session'); self._run_id = 'run'; self._plan_digest = 'plan'
        self._pose_entity_ids = {'door': 'door'}; self._playing = False; self.tick = 0
        self.acks = 0; self.captures = 0; self.stale = stale; self.fail = fail; self.change_identity = change_identity
        self._control_references = NS(positions=lambda *a: dict(self.refs))
        self.target = NS(descriptor='target', entity_id='robot', joint_ids=('j',), position_units=('rad',),
                         group='arm', controller_id='joint.passthrough@1', command_space_id='joint.position@1')
        self.execution = NS(single_grasp_tracking=True, diagnostics={})
        self.execution._checkpoint_single_command = lambda: NS(values={'command_q': {'j': self.q}})
        self.execution._command_positions = lambda q,state: dict(q)
        self.execution._restore_single_command = self.restore
        self.execution.step = self.step
        self.capture = NS(physical_positions=dict, state=lambda view: NS(positions=dict(self.refs),timestamp=view.publication.sim_tick/60))
        monkeypatch.setattr(p, 'ControlChunk', lambda **kw: NS(**kw))
        monkeypatch.setattr(p, 'ControlObservationRef', Observation)

    def _external_door_release(self, motion): return None
    def _validate_tree_holds(self, *args): pass
    def _publish(self, topic, payload): self.events.append((topic,payload))
    async def _run_retained_thread(self, label, fn, *args):
        await asyncio.sleep(0)
        return fn(*args)
    def revalidation(self):
        view=NS(run_id='run',generation=1,plan_digest='plan',targets=('target',),
                publication=NS(sim_tick=self.tick),observation_ref=Observation(self.tick))
        return NS(validated_at=view,submission=object(),result=NS(dependency=None),provenance_details={})
    async def _capture_wholebody_step(self, *, resources, **kwargs):
        self.captures += 1; n=self.captures
        self.events.append(('capture',self._playing))
        self.tick += 1
        resources.callback(self.closed.append,n)
        await asyncio.sleep(0)
        return self.revalidation()
    def restore(self, checkpoint):
        self.events.append(('restore',checkpoint.values['command_q']['j']))
        self.q=checkpoint.values['command_q']['j']
    def step(self, state, *, close_on_done):
        assert close_on_done is False
        self.events.append(('solve',self._playing))
        done=self.q>=2
        if not done:self.q+=1
        self.execution.diagnostics={'sim_time_s':state.timestamp}
        return WholeBodyCommand({'j':self.q},done,self.q,.1,0.,None)
    async def _submit_sealed_arm_control(self, session, chunk, *, on_admitted, **kwargs):
        assert not self._playing
        if self.stale and self.acks==1:
            self.stale=False
            raise p._UnappliedSealedCaptureStale('CAPTURE_STALE','test zero-applied rejection')
        self._playing=True
        self.events.append(('submit',chunk.tracks[0].frames[-1].values[0]))
        try:
            on_admitted()
            await asyncio.sleep(.02)
            if self.fail:raise RuntimeError('partial predecessor failure')
            self.tick+=10;self.acks+=1
            self.refs['j']=chunk.tracks[0].frames[-1].values[0]
            self.events.append(('ack',self.refs['j']))
            if self.change_identity:self._plan_digest='other'
            return NS(status=p.ChunkStatus.SUCCEEDED,applied_frames=2,planned_frames=2,
                      final_observation=Observation(self.tick))
        finally:self._playing=False
    async def run(self):
        initial=AsyncExitStack();initial.callback(self.closed.append,0)
        return await run_single_door_pipeline(self,execution=self.execution,capture=self.capture,target=self.target,
            motion=NS(name='door',handoff=None,secondary_ee=None,door=NS(object='door',target_angle_rad=2.),solver_profile='qp'),
            declaration=NS(motion=NS(lock_joints=())),config=NS(dt=.1,velocity_smoothing_scale=1.),
            session=self._session,ordinal=1,attempt=0,initial_revalidation=self.revalidation(),
            initial_state=NS(positions={'j':0.},timestamp=0.),initial_resources=initial,
            step_budget=10,collision_exempt_entities=())


def test_computes_during_playback_but_submits_only_after_ack(monkeypatch):
    h=Harness(monkeypatch);result=asyncio.run(h.run())
    assert h.acks==2 and result.positions==(2.,)
    assert ('solve',True) in h.events
    events=[e for e in h.events if e[0] in {'submit','ack'}]
    assert events==[('submit',1.),('ack',1.),('submit',2.),('ack',2.)]
    assert len(h.closed)==h.captures+1
    # Completion observed during playback is reacquired after the last ACK.
    assert h.events[-1][0]=='mission.revolute_door.progress'
    assert h.events[-1][1]['diagnostics']['sim_time_s']*60 > 21


def test_zero_applied_rejection_restores_only_unpublished_step(monkeypatch):
    h=Harness(monkeypatch,stale=True);asyncio.run(h.run())
    assert h.acks==2
    assert ('restore',1.) in h.events
    assert len(h.closed)==h.captures+1


def test_failed_predecessor_never_submits_prefetched_step(monkeypatch):
    h=Harness(monkeypatch,fail=True)
    with pytest.raises(RuntimeError,match='partial predecessor'):asyncio.run(h.run())
    assert len([e for e in h.events if e[0]=='submit'])==1
    assert len(h.closed)==h.captures+1


def test_identity_change_discards_prefetched_step(monkeypatch):
    h=Harness(monkeypatch,change_identity=True)
    with pytest.raises(p.PluginContractError,match='exact Run'):asyncio.run(h.run())
    assert h.acks==1
    assert len(h.closed)==h.captures+1


def test_lazy_first_step_has_no_checkpoint_until_initialized(monkeypatch):
    h=Harness(monkeypatch)
    checkpoint=h.execution._checkpoint_single_command
    h.execution._checkpoint_single_command=lambda: None if h.q==0 else checkpoint()
    h.execution._initial_command_positions={'j':0.}
    result=asyncio.run(h.run())
    assert result.positions==(2.,) and h.acks==2
    assert len(h.closed)==h.captures+1


def test_rejected_lazy_first_step_uses_original_bounded_start_retry(monkeypatch):
    h=Harness(monkeypatch)
    h.execution._checkpoint_single_command=lambda: None
    h.execution._initial_command_positions={'j':0.}
    async def reject(*args,**kwargs):
        raise p._UnappliedSealedCaptureStale('CAPTURE_STALE','never admitted')
    h._submit_sealed_arm_control=reject
    with pytest.raises(p._WholeBodyStartStale):asyncio.run(h.run())
    assert h.acks==0 and h.captures==0 and h.closed==[0]


def test_entry_seeds_previously_unauthored_axes_from_measurement(monkeypatch):
    h=Harness(monkeypatch)
    checkpoint=h.execution._checkpoint_single_command
    h.execution._checkpoint_single_command=lambda: None if h.q==0 else checkpoint()
    h.execution._initial_command_positions=None
    h.refs.clear()
    h.capture.state=lambda view: NS(positions={'j':0., **h.refs}, timestamp=view.publication.sim_tick/60)
    result=asyncio.run(h.run())
    assert result.positions==(2.,) and h.acks==2
    assert len(h.closed)==h.captures+1


def test_later_proposal_requires_predecessor_acknowledged_endpoint(monkeypatch):
    h=Harness(monkeypatch)
    submit=h._submit_sealed_arm_control
    async def altered(*args, **kwargs):
        result=await submit(*args, **kwargs)
        h.refs['j'] += .01
        return result
    h._submit_sealed_arm_control=altered
    with pytest.raises(p.PluginContractError, match="acknowledged endpoint"):
        asyncio.run(h.run())
    assert h.acks==1
    assert len(h.closed)==h.captures+1


@pytest.mark.parametrize('value', ['true', 1, None])
def test_pipeline_switch_requires_boolean(value):
    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
    with pytest.raises(ValueError, match='pipelined_execution'):
        WholeBodyQPConfig('robot.urdf', 'tool', pipelined_execution=value)


@pytest.mark.parametrize('close_on_done', [True, False])
def test_real_execution_can_defer_close_until_host_confirms_completion(close_on_done):
    from fastsim_plugin_mission.task.motions.door_execution import RevoluteDoorExecution
    closed=[]
    result=WholeBodyCommand({'j':2.},True,2.,.1,0.,None)
    execution=NS(_reference_window_transaction=None, _entry_transaction=None, diagnostics={},
                 _basic_segment_scope=lambda state:None, _step=lambda state:result,
                 close=lambda:closed.append(True))
    assert RevoluteDoorExecution.step(execution,object(),close_on_done=close_on_done) is result
    assert closed==([True] if close_on_done else [])


def test_real_execution_still_closes_on_failure_when_completion_close_is_deferred():
    from fastsim_plugin_mission.task.motions.door_execution import RevoluteDoorExecution
    closed=[]
    def fail(state):raise RuntimeError('solver failed')
    execution=NS(_reference_window_transaction=None, _entry_transaction=None, diagnostics={},
                 _basic_segment_scope=lambda state:None, _step=fail, close=lambda:closed.append(True))
    with pytest.raises(RuntimeError,match='solver failed'):
        RevoluteDoorExecution.step(execution,object(),close_on_done=False)
    assert closed==[True]


@pytest.mark.parametrize("paused", [False, True])
def test_real_submit_hook_runs_after_admission_before_playback_ack(paused):
    async def run():
        events = []
        playback = ['admitted', 'prefetch'] + (['execute'] if paused else [])

        class Submission:
            async def wait_admitted_async(self, timeout):
                events.append('admitted')

            async def wait_result_async(self, timeout):
                assert events == playback
                events.append('ack')
                return NS(status=p.ChunkStatus.SUCCEEDED)

        class Session:
            session_id = 'session'

            async def submit(self, *args, **kwargs):
                return Submission()

        class Pause:
            async def execute(self, session_id, chunk_id, timeout):
                assert (session_id, chunk_id, timeout) == ('session', 'chunk', 1.)
                assert events == ['admitted', 'prefetch']
                events.append('execute')

        host = NS(_motion_timeout_s=1., _planning_pause=Pause() if paused else None,
                  _control_references=NS(record=lambda *a: events.append('record')))
        await p.MissionPlugin._submit_sealed_arm_control(
            host, Session(), NS(chunk_id='chunk'), planning_submission=object(),
            motion_name='test', on_admitted=lambda: events.append('prefetch'))
        assert events == [*playback, 'ack', 'record']
    asyncio.run(run())


def test_cancelled_playback_drains_unpublished_proposal(monkeypatch):
    async def run():
        h=Harness(monkeypatch)
        original=h._submit_sealed_arm_control
        async def cancelled(*args,**kwargs):
            await original(*args,**kwargs)
            raise asyncio.CancelledError
        h._submit_sealed_arm_control=cancelled
        with pytest.raises(asyncio.CancelledError):await h.run()
        assert len([e for e in h.events if e[0]=='submit'])==1
        assert len(h.closed)==h.captures+1
    asyncio.run(run())
