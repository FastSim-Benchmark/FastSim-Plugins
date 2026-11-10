from types import SimpleNamespace as NS
from dataclasses import replace
import pytest
from fastsim_plugin_mission.evaluation.container_place import POLICY,validate
from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.place_completion import default_rule
from test_place_completion import snap


def region():
    return dict(object_entity_id='box',target_entity_id='table',target_link='shelf',min_xyz_m=[-.2,-.2,-.2],max_xyz_m=[.2,.2,.2],minimum_inside_fraction=.8,object_points_m=[[-.02,-.02,0],[.02,-.02,0],[-.02,.02,0],[.02,.02,0]],provenance=dict(source='unit_collision_geometry'))


def engine(with_grasp=False, retry=False, fraction=.8, points=None, projection=False, grasp_policy=None):
    atom=dict(id='put',kind='place',object_entity_id='box',robot_entity_id='robot',goal_reference_entity_id='table',goal_reference_link='shelf',goal_xyz_m=[1,0,0],goal_quat_xyzw=[0,0,0,1],gripper_owner_link='tcp',release_joint='jaw',release_position_m=0.,gripper_attempt=dict(joint='jaw',ordinal=1,open_position_m=0.,close_position_m=-.01999,tolerance_m=.005),completion_rule=default_rule(),placement_policy=POLICY,container_region=region())
    atom['container_region']['minimum_inside_fraction']=fraction
    if points is not None:atom['container_region']['object_points_m']=points
    if projection:
        atom['container_region'].update(projection_policy='gravity_xy_and_floor_height/1',below_floor_tolerance_m=.02,max_floor_gap_m=.05,min_xyz_m=[-.2,-.2,-.01],max_xyz_m=[.2,.2,.1])
    grasp=dict(id='grasp',kind='grasp',object_entity_id='box',robot_entity_id='robot',gripper_owner_link='tcp',gripper_attempt=atom['gripper_attempt'])
    if grasp_policy is not None:grasp['grasp_policy']=grasp_policy
    if retry:grasp['grasp_retry_policy']='until_source_place/1'
    spec=compile_spec(dict(evaluation=dict(atomic_tasks=([grasp,atom] if with_grasp else [atom]))),sample_id='container',duration_s=5)
    catalog=NS(links=(NS(entity_id='robot',link_id='tcp',authored_name='tcp'),NS(entity_id='table',link_id='shelf-id',authored_name='shelf')),articulations=(NS(entity_id='robot',joints=(NS(authored_name='jaw',joint_id='joint',position_unit='m'),)),))
    return AtomicEvaluator(spec,catalog)


def update(e,t,x=0,joint=0,missing=False,rotate=False,z=0):
    s=snap(t,joint=joint,x=x)
    s=replace(s,poses=tuple(replace(p,xyz_m=(p.xyz_m[0],p.xyz_m[1],z)) if p.entity_id=='box' else p for p in s.poses))
    poses=tuple(replace(p,link_id='shelf-id') if p.entity_id=='table' else replace(p,quat_xyzw=(1.,0.,0.,0.)) if rotate else p for p in s.poses)
    if any(a['kind']=='grasp' for a in e.spec['atoms']):
        obj=poses[0];poses=poses+(replace(obj,entity_id='robot',link_id='tcp'),)
    if missing:poses=tuple(p for p in poses if p.entity_id!='table')
    return e.update(replace(s,poses=poses,link_owners=(('shelf-id','table'),('tcp','robot'))))['actions']['put']


def test_drop_inside_away_from_expert_point_requires_release_and_rest():
    e=engine()
    for t in [0,.2,.4,.6,.8]:assert not update(e,t,joint=-.01999)['success']
    for t in [1.,1.2,1.4,1.6,1.74]:assert not update(e,t)['success']
    r=update(e,1.75,rotate=True)
    assert r['success'] and r['score']==100
    assert r['metrics']['container_containment']['inside_fraction']==1


def test_outside_or_rim_and_missing_pose_never_pass():
    for x in [.195,.3]:
        e=engine();update(e,0,joint=-.01999)
        for t in [.1,.3,.5,.7,.9,1.1]:r=update(e,t,x=x)
        assert not r['success']
    e=engine();update(e,0,joint=-.01999)
    assert not update(e,.2,missing=True)['success']


def test_moving_drop_restarts_stability():
    e=engine();update(e,0,joint=-.01999)
    for t in [.1,.3,.5]:update(e,t)
    assert not update(e,.6,x=.01)['success']
    for t in [.8,1.,1.2]:assert not update(e,t,x=.01)['success']
    assert update(e,1.35,x=.01)['success']


def test_invalid_container_is_rejected():
    r=region();r['minimum_inside_fraction']=.4
    with pytest.raises(ValueError):validate(r)


def test_container_success_confirms_failed_grasp_without_surface_gap():
    e=engine(with_grasp=True,grasp_policy='relative_stability/2');update(e,0,joint=-.01999)
    for t in [.1,.3,.5,.7,.9]:update(e,t)
    r=e.report()['actions']
    assert r['put']['success'] and r['grasp']['success']
    assert r['grasp']['score']==100 and r['grasp']['success_basis']=='placement_confirmation'
    assert 'surface_proximity' not in r['put']['metrics']


def test_semantic_grasp_can_retry_before_its_source_place():
    e=engine(with_grasp=True,retry=True,grasp_policy='relative_stability/2');update(e,0,joint=-.01999)
    update(e,.1);update(e,.3)
    update(e,.4,joint=-.01999)
    for i in range(5,25):update(e,i/10,x=.01,joint=-.01999)
    r=e.report()['actions']['grasp']
    assert r['success'] and r['success_basis']=='independent_relative_pose_stability'
    assert r['observed_grasp_attempt']==2


def test_majority_accepts_partial_protrusion_but_not_exactly_half_or_outside_root():
    inside=[[-.02,0,0],[.02,0,0],[0,.02,0]]
    e=engine(fraction=.5,points=inside+[[.3,0,0]])
    update(e,0,joint=-.01999)
    for t in [.1,.3,.5,.7,.9]:r=update(e,t)
    assert r['success'] and r['metrics']['container_containment']['inside_fraction']==.75
    e=engine(fraction=.5,points=inside[:2]+[[.3,0,0],[.4,0,0]])
    update(e,0,joint=-.01999)
    for t in [.1,.3,.5,.7,.9]:r=update(e,t)
    assert not r['success']
    e=engine(fraction=.5)
    update(e,0,joint=-.01999)
    for t in [.1,.3,.5,.7,.9]:r=update(e,t,x=.3)
    assert not r['success']


@pytest.mark.parametrize('height,success',[(.15,True),(-1.,False),(1.,False)])
def test_upright_projection_accepts_inside_but_rejects_below_and_above(height,success):
    from itertools import product
    e=engine(fraction=.5,points=list(product([-.05,.05],[-.01,.01],[-.15,.15])),projection=True)
    update(e,0,joint=-.01999,z=height)
    for t in [.1,.3,.5,.7,.9]:r=update(e,t,z=height)
    assert (r['success'] is True) == success
    if success:
        c=r['metrics']['container_containment'];assert c['inside_fraction']==1 and c['projection_frame']=='world_XY_along_gravity'
    else:assert not r['metrics']['container_containment']['passed']
