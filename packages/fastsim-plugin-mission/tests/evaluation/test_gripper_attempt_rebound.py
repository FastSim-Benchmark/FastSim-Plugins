"""Physical opening must be sustained before it can split a grasp attempt."""
import pytest
from fastsim_plugin_mission.evaluation.atomic import _advance_gripper_attempt


def watch(sign=1):
    return dict(open_position_m=sign*.005215576, close_position_m=sign*.01999,
                tolerance_m=.005,ordinal=0,closed=False)


@pytest.mark.parametrize('sign',[1,-1])
def test_recorded_one_sample_finger_rebound_is_not_a_second_grasp(sign):
    w=watch(sign)
    for t,q in [(4.0,.0012403),(4.3,.0106411),(4.4,.0066362),(4.5,.0106605),(4.6,.011)]:
        _advance_gripper_attempt(w,sign*q,t)
        if t>=4.3:
            assert w['closed'] is True
            assert w['ordinal']==1
    # A deliberate, sustained physical opening does separate the next grasp.
    for t in [4.7,4.8,4.9]:
        _advance_gripper_attempt(w,0.,t)
    assert w['closed'] is False
    _advance_gripper_attempt(w,sign*.012,5.0)
    assert w['closed'] is True and w['ordinal']==2


def test_missing_interval_cannot_prove_continuous_opening():
    w=watch()
    _advance_gripper_attempt(w,.012,0.)
    _advance_gripper_attempt(w,0.,.1)
    _advance_gripper_attempt(w,0.,.5)
    assert w['closed'] is True
    _advance_gripper_attempt(w,.012,.6)
    assert w['ordinal']==1


def test_hysteresis_does_not_reopen_on_small_threshold_crossing():
    w=watch()
    _advance_gripper_attempt(w,.012,0.)
    for t in [.1,.2,.3,.4]:
        _advance_gripper_attempt(w,.009,t)
    assert w['closed'] is True and w['ordinal']==1
