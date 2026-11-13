"""A terminal hold keeps the admitted endpoint and waits for fresh stability."""
import asyncio
from contextlib import AsyncExitStack
from dataclasses import make_dataclass
from types import SimpleNamespace as NS
import numpy as np
import pinocchio as pin
import pytest
from fastsim_plugin_mission import plugin as p
from fastsim_plugin_mission._single_door_full_trajectory import run_single_door_full_trajectory
from fastsim_plugin_mission.task.motions import full_door_trajectory as planning
from fastsim_plugin_mission.task.motions import single_grasp_acceptance as acceptance
from fastsim_plugin_mission.task.motions import full_door_terminal as terminal


class Harness:
    def __init__(self, monkeypatch, *, drifting=False, corrupt_reference=False, hold_error=None):
        self.t=0.;self.q=0.;self.angle=0.;self.chunks=[];self.events=[];self.hold_calls=0;self.qp_calls=0
        self.drifting=drifting;self.corrupt_reference=corrupt_reference
        self._session=NS(session_id='session');self._pose_entity_ids={'door':'door'}
        self._planning = NS(capture=self._read_guard_capture)
        self._motion_timeout_s = 1.0
        self.playing_trajectory = False
        self.guard_captures = 0
        self.target=NS(descriptor=NS(max_command_rate_hz=30),entity_id='robot',joint_ids=('j',),
                       position_units=('rad',),group='arm',controller_id='joint.passthrough@1',
                       command_space_id='joint.position@1')
        self._control_references=NS(positions=lambda *a:{'j':self.q+(.01 if self.corrupt_reference and self.chunks else 0.)})
        self.capture=NS(swept_obstacle_names=('door',),state=lambda v:self.state(),
                        grasp_observation=lambda v:self.state(),physical_positions=dict,
                        prepare=self._prepare_guard_capture)
        self.config=NS(dt=.1,alignment_tolerance_m=.002,alignment_tolerance_rad=.01,
                       full_trajectory_duration_s=20.,full_trajectory_knots=5)
        self.execution=NS(single_grasp_tracking=True,robot=NS(independent=('j',)))
        self.motion=NS(name='door',secondary_ee=None,door=NS(object='door',target_angle_rad=1.),solver_profile='qp')
        chunk=make_dataclass('Chunk',[(n,object) for n in ('run_id','chunk_id','session_id','generation','dependency','observation','tracks','execution','provenance')])
        monkeypatch.setattr(p,'ControlChunk',chunk)
        monkeypatch.setattr(planning,'build_full_door_plan',lambda *a: NS(times=np.array([0.,20.]),positions=({'j':0.},{'j':1.}),diagnostics={}))
        cfg=self.config
        class Monitor:
            def __init__(self,*args):self.window=acceptance.TerminalWindow();self.last=None;self.timestamp=None
            def observe(self,s):
                if self.timestamp is not None and s.timestamp<=self.timestamp:return None
                self.timestamp=s.timestamp
                self.window,done=acceptance.update_terminal_window(self.window,timestamp=s.timestamp,
                    angle=s.measured_angle,target=1.,tolerance=acceptance.SINGLE_GRASP_ANGLE_TOLERANCE,
                    radius=.5,config=cfg)
                self.last={'terminal_ready':done,'sim_time_s':s.timestamp};return self.last
            observe_grasp = observe
        monkeypatch.setattr(acceptance,'SingleGraspMonitor',Monitor)
        real_servo=terminal.FullDoorTerminalServo;h=self
        class Servo:
            should_hold_endpoint=real_servo.should_hold_endpoint
            def __init__(self,*a):
                self.execution=NS(solver=None,motion=h.motion);self.dwell_deadline=None;self.dwell_finished=False
            def hold_endpoint(self,state,previous):
                h.hold_calls+=1
                if hold_error is not None:raise RuntimeError(hold_error)
                return NS(positions=dict(previous)), {'collision_samples':7,'endpoint_dwell_active':True}
            def step(self,state,previous):
                h.qp_calls+=1;self.execution.solver=object()
                return NS(positions=dict(previous)), {'collision_samples':7,'endpoint_dwell_active':False}
        monkeypatch.setattr(terminal,'FullDoorTerminalServo',Servo)
    def state(self):return NS(positions={'j':self.q},timestamp=self.t,measured_angle=self.angle,world_from_model=pin.SE3.Identity(),obstacles=())
    def view(self):
        return NS(validated_at=NS(run_id='run',generation=1,plan_digest='plan',targets=(self.target.descriptor,),observation_ref='observation'),submission=object(),result=NS(dependency=None),provenance_details={})
    def _external_door_release(self,*a):return None
    def _physical_joint_clock(self):return NS(physics_hz=60,rate_policy='test')
    def _select_continuous_entry_reference_period(self,*a,**kw):return 1/30
    def _publish(self,*a):self.events.append(a)
    def _validate_tree_holds(self,*a):pass
    async def _run_retained_thread(self,label,fn,*a):return fn(*a)
    async def _capture_wholebody_step(self,**kw):
        if self.playing_trajectory:
            raise p.PlanningCaptureError('CAPTURE_STALE', 'moving dependencies cannot seal a new submission')
        return self.view()
    async def _read_guard_capture(self, *, session_id, geometry, timeout):
        assert session_id == self._session.session_id and geometry
        self.guard_captures += 1
        return NS(view=self.view().validated_at)
    async def _prepare_guard_capture(self, lease):
        assert lease.view.generation == 1
    async def _heartbeat_planning_lease(self, lease):
        await asyncio.Future()
    async def _close_planning_lease(self, heartbeat, lease):
        heartbeat.cancel()
        await asyncio.gather(heartbeat, return_exceptions=True)
    async def _submit_sealed_arm_control(self,session,chunk,*,on_admitted,**kw):
        self.chunks.append(chunk);on_admitted()
        self.playing_trajectory = True
        try:
            await asyncio.sleep(.001)
        finally:
            self.playing_trajectory = False
        frames=chunk.tracks[0].frames
        self.q=frames[-1].values[0]
        self.t+=21. if len(self.chunks)==1 else .5
        self.angle=(.99+(.0005*len(self.chunks) if self.drifting else 0.))
        return NS(status=p.ChunkStatus.SUCCEEDED,applied_frames=len(frames),planned_frames=len(frames))
    async def run(self):
        return await run_single_door_full_trajectory(self,execution=self.execution,capture=self.capture,
            target=self.target,motion=self.motion,declaration=NS(robot_model=None,motion=NS(lock_joints=())),
            config=self.config,session=self._session,ordinal=1,attempt=0,initial_revalidation=self.view(),
            initial_state=self.state(),initial_resources=AsyncExitStack(),step_budget=100,collision_exempt_entities=())


def test_repeats_exact_endpoint_until_fresh_shared_stability_passes(monkeypatch):
    h=Harness(monkeypatch);result=asyncio.run(h.run())
    assert result.positions==(1.,) and len(h.chunks)==3
    assert h.guard_captures > 0
    assert len({c.chunk_id for c in h.chunks})==3
    assert all(all(f.values==(1.,) for f in c.tracks[0].frames) for c in h.chunks[1:])
    result=next(v for k,v in h.events if k=='mission.revolute_door.full_result')
    assert result['acceptance']['terminal_ready'] and result['terminal_hold_chunks']==2
    assert result['terminal_correction_chunks']==0 and h.hold_calls==2 and h.qp_calls==0


def test_terminal_hold_cannot_overwrite_changed_acknowledged_reference(monkeypatch):
    h=Harness(monkeypatch,corrupt_reference=True)
    with pytest.raises(p.PluginContractError,match='acknowledged drive endpoint'):asyncio.run(h.run())
    assert len(h.chunks)==1


def test_angle_in_band_but_persistent_drift_cannot_pass_or_hold_forever(monkeypatch):
    h=Harness(monkeypatch,drifting=True)
    with pytest.raises(p.PluginContractError,match='after terminal feedback'):asyncio.run(h.run())
    assert len(h.chunks)==21
    assert h.hold_calls==4 and h.qp_calls==16


def test_rejected_endpoint_hold_falls_back_without_submitting_it(monkeypatch):
    h=Harness(monkeypatch,hold_error='terminal correction collision validation failed: test obstacle')
    result=asyncio.run(h.run())
    assert result.positions==(1.,) and len(h.chunks)==3
    assert h.hold_calls==1 and h.qp_calls==2
    assert any(k=='mission.revolute_door.full_terminal_hold_rejected' for k,v in h.events)
    final=next(v for k,v in h.events if k=='mission.revolute_door.full_result')
    assert final['terminal_hold_chunks']==0 and final['terminal_correction_chunks']==2


def test_unexpected_hold_error_is_not_hidden_by_feedback_fallback(monkeypatch):
    h=Harness(monkeypatch,hold_error='unexpected state mapping failure')
    with pytest.raises(RuntimeError,match='unexpected state mapping failure'):asyncio.run(h.run())
    assert h.hold_calls==1 and h.qp_calls==0 and len(h.chunks)==1
