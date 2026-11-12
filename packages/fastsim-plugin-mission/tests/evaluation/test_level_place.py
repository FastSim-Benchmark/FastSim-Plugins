from copy import deepcopy
from dataclasses import replace
from types import SimpleNamespace as NS
import math
import numpy as np
import pytest
from fastsim_plugin_mission.evaluation.level_place import interpolate,measure_levelness,compile_normal,POLICY
from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from test_controlled_place import engine
from test_place_completion import snap

def rule():
 return dict(policy='collision_principal_plane_to_gravity/1',minimum_success_score=60,tilt_score_anchors_deg=[[0,100],[10,100],[15,90],[20,80],[25,70],[30,60],[35,50],[40,40],[45,30],[50,20],[55,10],[60,0]],distance_score_anchors_m=[[0,100],[.01,100],[.02,95],[.03,90],[.04,85],[.05,80],[.06,75],[.07,70],[.08,65],[.09,60],[.10,50]])

def level_engine(weighted=False):
 old=engine();atoms=deepcopy(old.spec['atoms']);a=atoms[1];a['placement_policy']=POLICY;a['container_region'].update(placement_policy=POLICY,levelness=rule(),levelness_normal_local=[0,0,1],levelness_geometry={'method':'synthetic_test_flat_plate'})
 if weighted:
  a['placement_policy']='controlled_container_level_distance/4';a['container_region'].update(placement_policy=a['placement_policy']);a['container_region']['levelness'].update(combination='weighted_distance_levelness/1',distance_weight=.7,levelness_weight=.3,maximum_tilt_deg=45)
 spec=compile_spec(dict(evaluation=dict(atomic_tasks=atoms)),sample_id='level',duration_s=5)
 catalog=NS(links=(NS(entity_id='robot',link_id='tcp',authored_name='tcp'),NS(entity_id='table',link_id='shelf-id',authored_name='shelf')),articulations=(NS(entity_id='robot',joints=(NS(authored_name='jaw',joint_id='joint',position_unit='m'),)),))
 return AtomicEvaluator(spec,catalog)

@pytest.mark.parametrize('angle,expected',[(0,100),(10,100),(12.5,95),(30,60),(35,50),(60,0),(90,0)])
def test_tilt_is_continuous_and_ignores_yaw(angle,expected):
 from scipy.spatial.transform import Rotation
 region=dict(levelness=rule(),levelness_normal_local=[0,0,1],levelness_geometry={})
 for yaw in [0,77,180]:
  q=Rotation.from_euler('zx',[yaw,angle],degrees=True).as_quat()
  m=measure_levelness(region,NS(quat_xyzw=q));assert m['score']==pytest.approx(expected,abs=1e-7)

def test_geometry_normal_comes_from_thin_plane_not_root_z():
 p=np.array([[x,y,z] for x in [-1,1] for y in [-.02,.02] for z in [-1,1]])
 normal,proof=compile_normal(p);assert abs(normal[1])==pytest.approx(1);assert proof['method']=='collision_convex_hull_principal_plane/1'

@pytest.mark.parametrize('distance,angle,expected,success',[(.01,0,100,True),(.05,20,64,True),(.05,25,56,False),(.09,0,60,True),(.091,0,59,False),(.04,40,34,False),(.11,0,0,False)])
def test_task_total_is_product_not_mean_and_success_cutoff_is_60(distance,angle,expected,success):
 e=level_engine();q=(math.sin(math.radians(angle)/2),0,0,math.cos(math.radians(angle)/2))
 for i in range(51):
  s=snap(i*.1,joint=-.02 if i<24 else 0.,x=distance)
  poses=tuple(replace(p,link_id='shelf-id') if p.entity_id=='table' else replace(p,xyz_m=(distance,0.,.04 if i else 0.),quat_xyzw=q) for p in s.poses)
  poses+=(replace(poses[0],entity_id='robot',link_id='tcp'),)
  e.update(replace(s,poses=poses,link_owners=(('shelf-id','table'),('tcp','robot'))))
 r=e.report(dict(status='simulation_budget_exhausted',sim_duration_s=5.));assert r['validity']=='valid';assert r['total_score']==pytest.approx(expected,abs=1e-6);assert r['success'] is success;assert r['actions']['grasp']['score']==100


@pytest.mark.parametrize('distance,angle,expected,success',[(.01,45,79,True),(.01,45.01,78.994,False),(.01,60,70,False),(.07,30,67,True),(.08,40,57.5,False),(.10,0,65,True)])
def test_weighted_task_total_and_absolute_45deg_failure(distance,angle,expected,success):
 e=level_engine(weighted=True);q=(math.sin(math.radians(angle)/2),0,0,math.cos(math.radians(angle)/2))
 for i in range(51):
  s=snap(i*.1,joint=-.02 if i<24 else 0.,x=distance)
  poses=tuple(replace(p,link_id='shelf-id') if p.entity_id=='table' else replace(p,xyz_m=(distance,0.,.04 if i else 0.),quat_xyzw=q) for p in s.poses)
  poses+=(replace(poses[0],entity_id='robot',link_id='tcp'),)
  e.update(replace(s,poses=poses,link_owners=(('shelf-id','table'),('tcp','robot'))))
 r=e.report(dict(status='simulation_budget_exhausted',sim_duration_s=5.));assert r['validity']=='valid';assert r['total_score']==pytest.approx((100+expected)/2,abs=1e-6);assert r['actions']['put']['score']==pytest.approx(expected,abs=1e-6);assert r['success'] is success
 if angle>45:assert r['actions']['put']['reason']=='tilt_exceeds_45deg'
