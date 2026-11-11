import asyncio
from types import SimpleNamespace
import numpy as np
import pytest
from fastsim_plugin_mission.task.motions.single_grasp_acceptance import (
    TerminalWindow, update_terminal_window, validate_grasp_observation,
    SINGLE_GRASP_ANGLE_TOLERANCE)
from fastsim_plugin_mission._door_observed_submission import observed_submission

CFG=SimpleNamespace(alignment_tolerance_m=.002, alignment_tolerance_rad=.02, dt=.05)

def legacy_step(w,t,a,target,radius):
    since,lo,hi,n=w
    if abs(target-a)>.005:since=None;n=0
    else:
        room=.1*min(.005,CFG.alignment_tolerance_rad,CFG.alignment_tolerance_m/max(CFG.alignment_tolerance_m,radius))
        low,high=min(lo,a),max(hi,a)
        if since is None or high-low>room:since=t;lo=hi=a;n=1
        else:lo,hi=low,high;n+=1
    return (since,lo,hi,n),since is not None and n>=3 and t-since+1e-12>=max(.5,5*CFG.dt)

def test_terminal_gate_matches_original_across_resets_and_noise():
    rng=np.random.default_rng(19);target=-np.pi/3;w=TerminalWindow();old=(None,0.,0.,0)
    errors=np.r_[np.linspace(.1,0,60),rng.normal(0,1e-5,60),[.006],np.zeros(80)]
    for t,error in zip(np.arange(len(errors))*.05,errors):
        old,done=legacy_step(old,t,target+error,target,.65)
        w,newdone=update_terminal_window(w,timestamp=t,angle=target+error,target=target,tolerance=.005,radius=.65,config=CFG)
        assert (w.since,w.low,w.high,w.samples)==old and newdone==done

def test_one_degree_accepts_stationary_subdegree_error_and_rejects_outside_band():
    assert SINGLE_GRASP_ANGLE_TOLERANCE == pytest.approx(np.deg2rad(1.0))
    w=TerminalWindow()
    for t in [0., .1, .2, .3, .4, .5]:
        w,done=update_terminal_window(w,timestamp=t,angle=np.deg2rad(.8),target=0,
            tolerance=SINGLE_GRASP_ANGLE_TOLERANCE,radius=.1,config=CFG)
    assert done
    w,done=update_terminal_window(w,timestamp=.6,angle=np.deg2rad(1.001),target=0,
        tolerance=SINGLE_GRASP_ANGLE_TOLERANCE,radius=.1,config=CFG)
    assert not done and w.since is None

def test_one_degree_does_not_relax_stationary_window_motion():
    w=TerminalWindow()
    for i in range(20):
        # Entire trace is within one degree, but its 0.034 degree oscillation
        # exceeds the original maximum stationary range of 0.029 degrees.
        w,done=update_terminal_window(w,timestamp=i*.1,angle=.01+(i%2)*.0006,
            target=0,tolerance=SINGLE_GRASP_ANGLE_TOLERANCE,radius=.1,config=CFG)
        assert not done

def test_angle_band_and_fresh_count_cannot_replace_stationary_duration():
    w=TerminalWindow()
    for t in [0,.1,.2]:
        w,done=update_terminal_window(w,timestamp=t,angle=.004,target=0,tolerance=.005,radius=.4,config=CFG)
        assert not done
    w,done=update_terminal_window(w,timestamp=.5,angle=.004,target=0,tolerance=.005,radius=.4,config=CFG)
    assert done
    w,done=update_terminal_window(w,timestamp=.6,angle=.006,target=0,tolerance=.005,radius=.4,config=CFG)
    assert not done and w.samples==0

def test_contact_loss_rejects_even_with_perfect_angle():
    with pytest.raises(RuntimeError,match='lost established opposing'):
        validate_grasp_observation({'established':True,'retained':False},1.,0.,CFG)
    with pytest.raises(RuntimeError,match='position drifted'):
        validate_grasp_observation({'established':False,'retained':False},1.,.003,CFG)
    validate_grasp_observation({'established':True,'retained':True},.9,.01,CFG)

def test_guard_failure_cancels_and_drains_active_submission():
    async def run():
        flags=[]
        async def submit(admit):
            admit()
            try:await asyncio.Event().wait()
            finally:await asyncio.sleep(0);flags.append('drained')
        async def observe():raise RuntimeError('lost contact')
        with pytest.raises(RuntimeError,match='lost contact'):
            await observed_submission(submit,observe,0)
        assert flags==['drained']
    asyncio.run(run())

def test_one_submission_observed_until_completed():
    async def run():
        release=asyncio.Event();seen=[];calls=[]
        async def submit(admit):calls.append(1);admit();await release.wait();return 'complete'
        async def observe():
            seen.append(1)
            if len(seen)>=3:release.set()
        assert await observed_submission(submit,observe,0)=='complete'
        assert len(calls)==1 and len(seen)>=3
    asyncio.run(run())

def test_submission_failure_before_admission_propagates():
    async def run():
        async def submit(admit):raise RuntimeError('not admitted')
        async def observe():raise AssertionError('must not observe')
        with pytest.raises(RuntimeError,match='not admitted'):await observed_submission(submit,observe,0)
    asyncio.run(run())
