from types import SimpleNamespace as NS
from dataclasses import replace
import pytest
from fastsim_plugin_mission.evaluation.place_completion import ReleasedPlaceDetector,default_rule
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot,EvidenceStamp,PoseFact,JointFact


def detector():
    atom=dict(object_entity_id='box',robot_entity_id='robot',release_joint='jaw',release_position_m=-.005215576,
              gripper_attempt=dict(close_position_m=-.01999),support_surface=dict(support_entity_id='table'),completion_rule=default_rule())
    catalog=NS(articulations=(NS(entity_id='robot',joints=(NS(authored_name='jaw',joint_id='joint',position_unit='m'),)),))
    return ReleasedPlaceDetector(atom,catalog)


def snap(t,joint=-.0125,x=0,base=0,missing=False):
    return EvaluationSnapshot(EvidenceStamp('test',1,round(t*60),t,round(t*60)+1,1,1,'a'*64,1,0),
        ('box','robot','table'),(),(PoseFact('box',None,'world',(x+base,0,0),(0,0,0,1),(0,0,0)),
        PoseFact('table',None,'world',(base,0,0),(0,0,0,1),(0,0,0))),
        () if missing else (JointFact('robot','joint',joint,'m'),),())


def update(d,t,**kwargs):
    return d.update(snap(t,**kwargs),eligible=True,region_ready=True)


def test_near_target_while_held_never_completes():
    d=detector()
    for t in [0,.2,.4,.6,.8,1.]:
        r=update(d,t)
        assert r['passed'] is False and r['reason']=='awaiting_gripper_release'


def test_release_then_full_stability_interval_required():
    d=detector();update(d,0)
    for t in [.1,.3,.5,.7,.84]:
        r=update(d,t,joint=0)
        assert r['passed'] is False
    assert update(d,.85,joint=0)['passed'] is True


def test_initial_open_is_not_an_observed_release():
    d=detector()
    for t in [0,.2,.4,.6,.8]:
        assert update(d,t,joint=0)['reason']=='release_transition_not_observed'


def test_sliding_restarts_stability_window():
    d=detector();update(d,0)
    for t in [.1,.3,.5]:update(d,t,joint=0)
    assert update(d,.6,joint=0,x=.006)['stable_s']==0
    for t in [.8,1.,1.2]:assert not update(d,t,joint=0,x=.006)['passed']
    assert update(d,1.35,joint=0,x=.006)['passed']


@pytest.mark.parametrize('fault',['reclose','gap','region','missing'])
def test_incomplete_or_broken_window_cannot_complete(fault):
    d=detector();update(d,0);update(d,.1,joint=0);update(d,.3,joint=0)
    if fault=='reclose':update(d,.4)
    elif fault=='gap':update(d,.7,joint=0)
    elif fault=='region':d.update(snap(.4,joint=0),eligible=True,region_ready=False)
    else:assert update(d,.4,joint=0,missing=True)['validity']=='unavailable'
    assert not update(d,.8,joint=0)['passed']


def test_stability_is_relative_to_moving_support_without_orientation_gate():
    d=detector();update(d,0)
    for t in [.1,.3,.5,.7]:assert not update(d,t,joint=0,base=t)['passed']
    assert update(d,.85,joint=0,base=.85)['passed']


def test_atomic_completion_and_score_wait_for_released_stability():
    from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
    from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
    from place_surface_fixtures import surface_fact
    atom=dict(id='place',kind='place',object_entity_id='box',robot_entity_id='robot',
        gripper_owner_link='tcp',release_joint='jaw',release_position_m=-.005215576,
        gripper_attempt=dict(joint='jaw',ordinal=1,open_position_m=-.005215576,
                             close_position_m=-.01999,tolerance_m=.005),
        goal_xyz_m=[0,0,0],goal_quat_xyzw=[0,0,0,1],
        support_surface=dict(support_entity_id='table',binding_source='explicit_evaluation_binding',threshold_m=.005),
        completion_rule=default_rule())
    spec=compile_spec(dict(evaluation=dict(atomic_tasks=[atom])),sample_id='release-test',duration_s=80)
    catalog=NS(links=(NS(entity_id='robot',link_id='tcp',authored_name='tcp'),),
        articulations=(NS(entity_id='robot',joints=(NS(authored_name='jaw',joint_id='joint',position_unit='m'),)),))
    engine=AtomicEvaluator(spec,catalog)
    for t,joint in [(0,-.0125),(.2,-.0125),(.4,-.0125),(.6,-.0125),(.8,-.0125),(1.,0),
                    (1.2,0),(1.4,0),(1.6,0),(1.74,0),(1.75,0)]:
        s=snap(t,joint=joint)
        s=replace(s,surface_evidence=(surface_fact(s.evidence,'place','box','table'),))
        r=engine.update(s)
        assert (r['actions']['place']['status']=='completed') is (t>=1.75)
    r=engine.report(dict(status='mission.completed',sim_duration_s=1.75))
    assert r['validity']=='valid' and r['success'] is True and r['total_score']==100
