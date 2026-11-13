import pytest
from fastsim_plugin_mission.evaluation.grasp_motion import GraspMotionConfig, GraspMotionDetector
from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from test_grasp_motion import snapshot
from test_relationships import compile, grasp, nav, catalog, point


def detector(lift_only=True):
    return GraspMotionDetector(GraspMotionConfig("objects.plate", "robots.g2", "right-gripper", minimum_lift_m=.03), lift_only=lift_only)


def test_brief_lift_is_latched_despite_immediate_drop_and_relative_instability():
    d=detector();d.update(snapshot(0,(0,0,0),(0,0,.2)))
    assert d.update(snapshot(1,(0,0,.031),(1,0,0),object_degrees=100))["passed"]
    assert d.update(snapshot(2,(0,0,0),(2,0,0)))["passed"]


@pytest.mark.parametrize("xyz",[(1,0,0),(0,0,.0299),(0,0,-.1)])
def test_push_jitter_or_fall_does_not_count_as_lift(xyz):
    d=detector();d.update(snapshot(0,(0,0,0),(0,0,.2)))
    assert not d.update(snapshot(1,xyz,(0,0,.2)))["passed"]


def test_frozen_standard_still_requires_transition_and_stability():
    d=detector(False);d.update(snapshot(0,(0,0,0),(0,0,.2)))
    assert not d.update(snapshot(1,(0,0,.031),(0,0,.231)))["passed"]
    assert not d.update(snapshot(2,(0,0,0),(0,0,.2)))["passed"]


def test_lift_policy_requires_positive_threshold():
    with pytest.raises(ValueError):
        GraspMotionDetector(GraspMotionConfig("a","b","c"),lift_only=True)


def test_atomic_scoring_preserves_only_lifted_pick_after_drop_not_delivery():
    a=grasp('g1','a',1);b=grasp('g2','b',2)
    for g in (a,b):
        g.update(grasp_policy='lift_once/1',grasp_rule=dict(minimum_lift_m=.03,tau_s=0,stability_duration_s=0))
    s=compile([a,b,nav('delivery',1)],groups=[['g1','g2']],activations={'delivery':{'all_of':['g1'],'payload_grasp':'g1','require_reentry':True}})
    e=AtomicEvaluator(s,catalog());e.update(point(0));e.update(point(.1,a=(0,0,.031),tool=(0,0,.031)))
    assert e.states['g1']['completion'] is not None
    for i in range(2,7):e.update(point(i*.1,x=1,a=(0,0,0),tool=(1,0,.5)))
    assert e.states['g1']['completion'] is not None
    assert e.states['g2']['completion'] is None
    assert e.states['delivery']['completion'] is None
    assert e.report()['actions']['g1']['score']==100


def test_lift_once_still_supplies_reference_for_legitimate_payload_delivery():
    a=grasp('g1','a',1)
    a.update(grasp_policy='lift_once/1',grasp_rule=dict(minimum_lift_m=.03,tau_s=0,stability_duration_s=0))
    s=compile([a,grasp('g2','b',2),nav('delivery',1)],groups=[['g1','g2']],activations={'delivery':{'all_of':['g1'],'payload_grasp':'g1','require_reentry':True}})
    e=AtomicEvaluator(s,catalog());e.update(point(0));e.update(point(.1,a=(0,0,.031),tool=(0,0,.031)))
    for t,x in [(.2,0),(.3,1),(.4,1)]:e.update(point(t,x=x,a=(x,0,.031),tool=(x,0,.031)))
    assert e.states['g1']['completion'] is not None
    assert e.states['delivery']['completion'] is not None
