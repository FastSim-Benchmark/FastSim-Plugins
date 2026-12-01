from copy import deepcopy
from types import SimpleNamespace as NS
import math
import pytest
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.models import EvidenceStamp, EvaluationSnapshot, PoseFact, JointFact
from fastsim_plugin_mission.evaluation.relationships import SCHEMA, bind_relationships, RelationshipGate


def nav(key, x=0, after=None):
 a=dict(id=key,kind='navigation',robot_entity_id='robot',goal_candidates_xy_yaw=[[x,0,0]],position_tolerance_m=.3,yaw_tolerance_rad=.2,hold_s=.1,heading_required=False)
 if after is not None:a['after']=after
 return a

def grasp(key,obj,ordinal):
 return dict(id=key,kind='grasp',object_entity_id=obj,robot_entity_id='robot',gripper_owner_link='tcp',ee_frame='tool',gripper_attempt=dict(joint='jaw',ordinal=ordinal,open_position_m=0,tolerance_m=.005,close_position_m=-.02))

def place(key,obj,ordinal):
 return dict(id=key,kind='place',object_entity_id=obj,robot_entity_id='robot',gripper_owner_link='tcp',ee_frame='tool',goal_xyz_m=[1,0,0],placement_policy='position_only/2',position_only=True,gripper_attempt=dict(joint='jaw',ordinal=ordinal,open_position_m=0,tolerance_m=.005,close_position_m=-.02))

def compile(atoms, activations=None, groups=None, *, relations=True):
 raw={'evaluation':{'atomic_tasks':deepcopy(atoms)}}
 if relations:raw['evaluation']['relationships']=dict(schema=SCHEMA,activations=activations or {},unordered_object_groups=groups or [])
 before=deepcopy(raw);s=compile_spec(raw,sample_id='opaque',duration_s=10);assert raw==before;return s

def catalog():return NS(links=[NS(entity_id='robot',authored_name='tcp',link_id='tcp-id')],articulations=[NS(entity_id='robot',joints=[NS(authored_name='jaw',joint_id='jaw-id',position_unit='m',joint_type='prismatic')])])
def point(t,x=0,yaw=0,a=(0,0,0),b=(.2,0,0),tool=(0,0,0),jaw=-.02):
 stamp=EvidenceStamp('same-run',1,round(t*60),t,round(t*60)+1,round(t*60)+1,1,'a'*64,1,0)
 poses=[PoseFact('robot',None,'frame.world',(x,0,0),(0,0,math.sin(yaw/2),math.cos(yaw/2)),(0,0,0)),PoseFact('robot','tcp-id','frame.world',tool,(0,0,0,1),(0,0,0)),PoseFact('a',None,'frame.world',a,(0,0,0,1),(0,0,0)),PoseFact('b',None,'frame.world',b,(0,0,0,1),(0,0,0))]
 return EvaluationSnapshot(stamp,('robot','a','b'),(('tcp-id','robot'),),tuple(poses),(JointFact('robot','jaw-id',jaw,'m'),),())

def test_no_global_navigation_dependency_erasure_for_parallel_grasps():
 s=compile([grasp('g1','a',1),nav('out'),nav('back',after=['out']),grasp('g2','b',2)],groups=[['g1','g2']])
 assert s['relationships']['activations']['back']['all_of']==['out']
 assert all('gripper_attempt' not in a for a in s['atoms'] if a['kind']=='grasp')
 assert s['atoms'][0]['gripper_calibration']['close_position_m']==-.02

@pytest.mark.parametrize('first,other',[('a','g2'),('b','g1')])
def test_distinct_objects_either_first_and_stationary_object_never_credited(first,other):
 s=compile([grasp('g1','a',1),grasp('g2','b',2)],groups=[['g1','g2']]);e=AtomicEvaluator(s,catalog())
 for i in range(25):
  t=i*.1;kwargs={}
  if i:
   xyz=(0 if first=='a' else .2,0,.1);kwargs[first]=xyz;kwargs['tool']=xyz
  e.update(point(t,**kwargs))
 assert e.states['g1' if first=='a' else 'g2']['completion'] is not None
 assert e.states[other]['completion'] is None

def test_unversioned_frozen_spec_retains_global_ordinal_behavior():
 s=compile([grasp('g1','a',1),grasp('g2','b',2)],relations=False);e=AtomicEvaluator(s,catalog())
 for i in range(25):e.update(point(i*.1,b=(.2,0,.1) if i else (.2,0,0),tool=(.2,0,.1) if i else (0,0,0)))
 assert e.states['g2']['completion'] is None and e.relationship_gate.contract is None

def test_release_calibration_and_same_object_placement_binding_survive_unordering():
 s=compile([grasp('g1','a',1),place('p1','a',1),grasp('g2','b',2),place('p2','b',2)],groups=[['g1','g2']])
 for a in s['atoms']:
  if a['kind']=='place':
   assert a['release_close_position_m']==-.02 and 'gripper_attempt' not in a
   assert a['placement_grasp_binding']['grasp_atomic_id']==('g1' if a['object_entity_id']=='a' else 'g2')

@pytest.mark.parametrize('groups',[[['g1','g2']],[['g1','g3']]])
def test_repeated_same_object_cannot_erase_activation_epoch_protection(groups):
 with pytest.raises(ValueError,match='Repeated object|distinct object'):
  compile([grasp('g1','a',1),grasp('g2','b',2),grasp('g3','a',3)],groups=groups)

def test_any_dependency_is_alternative_activation_not_requirement_all_branches_pass():
 s=compile([nav('a',0),nav('b',5),nav('next',1)],{'next':{'any_of':['a','b']}});e=AtomicEvaluator(s,catalog())
 for t,x in [(0,0),(.1,0),(.2,1),(.3,1)]:e.update(point(t,x))
 assert e.states['a']['completion'] and not e.states['b']['completion'] and e.states['next']['completion']

def test_all_dependency_does_not_activate_when_only_one_parent_passed():
 s=compile([nav('a',0),nav('b',5),nav('next',1)],{'next':{'all_of':['a','b']}});e=AtomicEvaluator(s,catalog())
 for t,x in [(0,0),(.1,0),(.2,1),(.3,1)]:e.update(point(t,x))
 assert e.states['next']['completion'] is None

def test_distinct_arrival_cannot_reuse_inherited_goal_occupancy():
 s=compile([nav('next',0),nav('a',0)],{'next':{'all_of':['a'],'require_reentry':True}});e=AtomicEvaluator(s,catalog())
 assert s['evaluation_order']==['a','next']
 for i in range(6):e.update(point(i*.1,0))
 assert e.states['a']['completion'] and not e.states['next']['completion']
 assert e.states['next']['navigation'].last_result['state']=='waiting_for_departure'
 for t,x in [(.6,1),(.7,0),(.8,0)]:e.update(point(t,x))
 assert e.states['next']['completion']['completed_at_sim_time_s']==pytest.approx(.8)

def test_hold_time_cannot_accumulate_across_inactive_payload_intervals():
 s=compile([nav('a',1)],{'a':{'require_reentry':True}});e=AtomicEvaluator(s,catalog())
 e.update(point(0,0));e.update(point(.1,1));assert e.states['a']['completion'] is None
 e.update(point(.2,0));e.update(point(.3,1));assert e.states['a']['completion'] is None
 e.update(point(.4,1));assert e.states['a']['completion'] is not None

def test_new_payload_gate_uses_one_centimeter_instead_of_source_override():
 s=compile([grasp('pick','a',1),nav('carry',1)],{'carry':{
    'payload_grasp':'pick','payload_minimum_clearance_m':.03}})
 assert s['relationships']['activations']['carry']['payload_minimum_clearance_m']==.01

def test_place_activation_is_enforced_instead_of_silently_ignored():
 s=compile([place('p','a',1),nav('arrival',5)],{'p':{'all_of':['arrival']}});e=AtomicEvaluator(s,catalog())
 e.update(point(0,a=(1,0,0)));e.update(point(.1,a=(1,0,0)))
 assert e.states['p']['completion'] is None
 action=e.report()['actions']['p']
 assert action['status']=='pending' and action['score'] is None and action['validity']=='valid'
 final=e.report(dict(status='failed',controller_failure={'kind':'ik_rejection'},sim_duration_s=.1))
 assert final['actions']['p']['score']==0 and final['actions']['p']['validity']=='valid'

def test_missing_navigation_pose_cannot_arm_a_distinct_arrival():
 s=compile([nav('a',0)],{'a':{'require_reentry':True}});e=AtomicEvaluator(s,catalog())
 state=e.states['a'];gate=e.relationship_gate
 gate.navigation_reading(state,dict(passed=None,reason='navigation_root_pose_unavailable'))
 reading=gate.navigation_reading(state,dict(passed=True,state='at_goal'))
 assert reading['passed'] is False and reading['state']=='waiting_for_departure'

def test_later_activation_does_not_inherit_hold_time_from_an_earlier_stage():
 s=compile([nav('a',5),nav('next',0)],{'next':{'all_of':['a']}});e=AtomicEvaluator(s,catalog())
 for t in [0,.1,.2]:e.update(point(t,0))
 for t in [.3,.4]:e.update(point(t,5))
 e.update(point(.5,0));assert e.states['next']['completion'] is None
 e.update(point(.6,0));assert e.states['next']['completion'] is not None

@pytest.mark.parametrize('activations,match',[
 ({'a':{'all_of':['missing']}},'Invalid'),
 ({'missing':{}},'unknown'),
 ({'a':{'all_of':['a']}},'self-dependency'),
 ({'a':{'all_of':['b']},'b':{'all_of':['a']}},'Cyclic'),
 ({'a':{'any_of':[]}},'Invalid'),
 ({'a':{'all_of':['b','b']}},'Invalid'),
 ({'a':{'condition':'infer-from-names'}},'Unknown'),
 ({'a':{'payload_grasp':'b'}},'payload'),
 ({'a':{'require_reentry':'yes'}},'boolean')])
def test_invalid_or_ambiguous_relations_fail_closed(activations,match):
 with pytest.raises(ValueError,match=match):compile([nav('a'),nav('b')],activations)

def test_unversioned_unknown_any_dependency_cannot_be_silently_ignored():
 a=nav('a');a['after_any']=['b']
 with pytest.raises(ValueError,match='versioned'):compile([nav('b'),a],relations=False)

def test_unknown_relationship_in_direct_frozen_input_is_also_rejected():
 s=compile([nav('a'),nav('b')],relations=False);s['atoms'][1]['after_any']=['a']
 with pytest.raises(ValueError,match='unversioned'):AtomicEvaluator(s,catalog())

def test_frozen_graph_tampering_is_rejected():
 s=compile([nav('a'),nav('b',after=['a'])]);s['evaluation_order'].reverse()
 with pytest.raises(ValueError,match='inconsistent'):AtomicEvaluator(s,catalog())

def test_control_serialization_audit_is_not_a_passing_score_dependency():
 a=nav('a',5);b=nav('b',0);b['control_dependencies']=['a'];s=compile([a,b]);e=AtomicEvaluator(s,catalog())
 e.update(point(0));e.update(point(.1));assert e.states['b']['completion'] is not None

def test_source_unified_compiler_preserves_explicit_relation_contract():
 from test_source_motion_ir import source
 raw=source();robot=dict(semantics=dict(planning_frames=dict(entries={'tool':dict(owner_link='physical-tool')})))
 baseline=compile_spec(raw,sample_id='baseline',duration_s=10,robot_manifests={'robots.unit':robot})
 ids=[a['id'] for a in baseline['atoms'] if a['kind']=='grasp'];raw.setdefault('evaluation',{})['relationships']=dict(schema=SCHEMA,unordered_object_groups=[ids])
 spec=compile_spec(raw,sample_id='unordered',duration_s=10,robot_manifests={'robots.unit':robot})
 assert spec['relationships']['unordered_object_groups']==[ids]
 assert all('gripper_attempt' not in a for a in spec['atoms'] if a['kind']=='grasp')


def test_scene019_overlapping_visits_require_departure_from_both_zones():
    spec = compile([nav('prior', 0), nav('next', .2)], {
        'next': {'all_of': ['prior'], 'require_reentry': True,
                 'require_xy_departure': True, 'require_departure_from': 'prior'}})
    evaluator = AtomicEvaluator(spec, catalog())
    for t, x in [(0, 0), (.1, 0), (.2, .4), (.3, .2), (.4, .2)]:
        evaluator.update(point(t, x))
    assert evaluator.states['prior']['completion']
    assert evaluator.states['next']['completion'] is None
    for t, x in [(.5, .8), (.6, .2), (.8, .2)]:
        evaluator.update(point(t, x))
    assert evaluator.states['next']['completion'] is not None
