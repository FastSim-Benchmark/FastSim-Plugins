from types import SimpleNamespace as NS
from dataclasses import replace
import pytest
from fastsim_plugin_mission.evaluation.controlled_place import ControlledContainerDetector, POLICY
from fastsim_plugin_mission.evaluation.place_completion import default_rule
from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from test_place_completion import snap
from test_container_place import region


def detector():
    atom=dict(object_entity_id='box',robot_entity_id='robot',gripper_owner_link='tcp',release_joint='jaw',release_position_m=0.,gripper_attempt=dict(close_position_m=-.02),completion_rule=default_rule())
    catalog=NS(links=(NS(entity_id='robot',link_id='tcp',authored_name='tcp'),),articulations=(NS(entity_id='robot',joints=(NS(authored_name='jaw',joint_id='joint',position_unit='m'),)),))
    return ControlledContainerDetector(atom,catalog)


def observe(d,t,*,joint=-.02,obj=0.,hand=0.,region_ready=True,grasp=True):
    s=snap(t,joint=joint,x=obj)
    s=replace(s,poses=s.poses+(replace(s.poses[0],entity_id='robot',link_id='tcp',xyz_m=(hand,0.,0.)),),link_owners=(('tcp','robot'),))
    return d.update(s,eligible=True,region_ready=region_ready,grasp_verified=grasp)


def test_carried_to_goal_then_opened_and_settled_passes():
    d=detector()
    for t in [0.,.1,.2,.3]:assert not observe(d,t)['passed']
    for t in [.4,.6,.8,1.]:assert not observe(d,t,joint=0.)['passed']
    result=observe(d,1.15,joint=0.)
    assert result['passed'] and result['controlled_release_authorized']


@pytest.mark.parametrize('kind',['drop_before_goal','slip_at_goal','unverified_grasp'])
def test_occupancy_and_opening_do_not_make_an_accidental_drop_success(kind):
    d=detector()
    for t in [0.,.1,.2,.3]:observe(d,t,region_ready=kind!='drop_before_goal',grasp=kind!='unverified_grasp')
    for t in [.4,.5,.6,.7,.8,1.,1.2,1.4]:
        result=observe(d,t,joint=0.,obj=.05 if kind=='slip_at_goal' else 0.,grasp=kind!='unverified_grasp')
        assert not result['passed']


def test_missing_pose_or_missing_pre_release_dwell_cannot_authorize():
    d=detector()
    for t in [0.,.1,.2,.3]:observe(d,t)
    result=d.update(snap(.4,joint=0.),eligible=True,region_ready=True,grasp_verified=True)
    assert not result['passed'] and not result['controlled_release_authorized']
    d=detector();observe(d,0.)
    for t in [.1,.3,.5,.7,.9,1.1]:assert not observe(d,t,joint=0.)['passed']


def test_small_opening_steps_still_bind_to_onset_not_later_dwell():
    d=detector();observe(d,0.,region_ready=False)
    for i in range(1,10):observe(d,i*.1,joint=-.02+i*.0002,region_ready=False)
    for t in [1.,1.2,1.4,1.6,1.8]:assert not observe(d,t,joint=0.)['passed']


def engine():
    attempt=dict(joint='jaw',ordinal=1,open_position_m=0.,close_position_m=-.02,tolerance_m=.005)
    grasp=dict(id='grasp',kind='grasp',object_entity_id='box',robot_entity_id='robot',gripper_owner_link='tcp',gripper_attempt=attempt)
    place=dict(id='put',kind='place',object_entity_id='box',robot_entity_id='robot',gripper_owner_link='tcp',gripper_attempt=attempt,goal_reference_entity_id='table',goal_reference_link='shelf',goal_xyz_m=[0.,0.,.04],goal_quat_xyzw=[0.,0.,0.,1.],release_joint='jaw',release_position_m=0.,completion_rule=default_rule(),placement_policy=POLICY,container_region=region())
    spec=compile_spec(dict(evaluation=dict(atomic_tasks=[grasp,place])),sample_id='controlled',duration_s=5)
    catalog=NS(links=(NS(entity_id='robot',link_id='tcp',authored_name='tcp'),NS(entity_id='table',link_id='shelf-id',authored_name='shelf')),articulations=(NS(entity_id='robot',joints=(NS(authored_name='jaw',joint_id='joint',position_unit='m'),)),))
    return AtomicEvaluator(spec,catalog)


@pytest.mark.parametrize('distance,score',[(.04,100),(.07,80),(.09,60),(.11,0)])
def test_controlled_container_preserves_true_distance_tiers(distance,score):
    e=engine()
    for i in range(51):
        t=i*.1;s=snap(t,joint=-.02 if i<24 else 0.,x=distance)
        poses=tuple(replace(p,link_id='shelf-id') if p.entity_id=='table' else replace(p,xyz_m=(distance,0.,.04 if i else 0.)) for p in s.poses)
        poses+=(replace(poses[0],entity_id='robot',link_id='tcp'),)
        e.update(replace(s,poses=poses,link_owners=(('shelf-id','table'),('tcp','robot'))))
    action=e.report(dict(status='simulation_budget_exhausted',sim_duration_s=5.))['actions']['put']
    assert action['score']==score
    assert action['metrics']['position']['value']==pytest.approx(distance)
    assert action['success'] is (score>0)


def test_measured_jaw_rebound_then_reclose_does_not_poison_later_controlled_release():
 d=detector()
 for t in [0.,.1,.2,.3]:observe(d,t,joint=-.01845,region_ready=False)
 r=observe(d,.4,joint=-.01784);assert r['opening_started'] and not r['controlled_release_authorized']
 r=observe(d,.5,joint=-.01799);assert not r['opening_started']
 for t in [.6,.7,.8,.9]:observe(d,t,joint=-.01805)
 r=observe(d,1.,joint=-.01720);assert r['controlled_release_authorized']
 for t in [1.1,1.2,1.3,1.4,1.5,1.6,1.7,1.8,1.9]:r=observe(d,t,joint=0.)
 assert r['passed']
