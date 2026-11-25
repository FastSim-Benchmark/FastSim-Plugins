"""Compile the user's 2c/3c Mission graph against the frozen production cases."""
import hashlib
import math
from pathlib import Path

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
import yaml

from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.fruit_geometry import _collision_mesh_data
from fastsim_plugin_mission.evaluation.place_completion import default_rule
from fastsim_plugin_mission.evaluation.container_place import POLICY
from .fridge_source_flow import bind_source_flow
from .relationships import bind_relationships

PROFILE = 'source_fridge_handoff/1'
BUDGETS = {'2c': 360., '3c': 300.}
CARTON = 'objects.boxed_beverage_a'
G2 = 'robots.g2'
FRIDGE = 'articulations.refrigerator_a'
ENV = 'environment'
JOINTS = ['joint_mobile_forward','joint_mobile_side','joint_mobile_yaw']


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def component(index, ref):
    key, sep, version = ref.partition('@')
    assert sep, ref
    row = index['components'][key]['releases'][version]
    manifest = Path(row['manifest'])
    assert sha(manifest)==row['sha256']
    d = yaml.safe_load(manifest.read_bytes())
    resource = d['variants']['isaaclab']['resources']['model']
    path = (manifest.parent/resource['uri']).resolve(strict=True)
    assert sha(path)==resource['sha256']
    return d, path


def project_transform(definition, points):
    scale = np.array(definition.get('scale',[1,1,1]))
    pose = definition['pose']
    return Rotation.from_quat(pose['quat_xyzw']).apply(points*scale)+pose['xyz_m']


def get_support(model, definition, *, island):
    stage = Usd.Stage.Open(str(model))
    expected = 'HandoffIsland' if island else 'FixedShelf4'
    prim, = [p for p in stage.Traverse(Usd.TraverseInstanceProxies()) if p.GetName()==expected]
    assert prim.HasAPI(UsdPhysics.CollisionAPI) and UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
    if island:
        assert prim.IsA(UsdGeom.Cube)
        size = float(UsdGeom.Cube(prim).GetSizeAttr().Get())/2
        points = np.array([[-size,-size,size],[size,-size,size],[size,size,size],[-size,size,size]])
        indexes = [[0,1,2],[0,2,3]]
    else:
        assert prim.IsA(UsdGeom.Mesh)
        m = UsdGeom.Mesh(prim)
        assert all(v==3 for v in m.GetFaceVertexCountsAttr().Get())
        points = np.asarray(m.GetPointsAttr().Get(),dtype=float)
        indexes = np.asarray(m.GetFaceVertexIndicesAttr().Get(),dtype=int).reshape(-1,3)
    transform = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(prim))
    posed = project_transform(definition,(np.c_[points,np.ones(len(points))]@transform)[:,:3])
    triangles = posed[indexes]
    cross = np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
    top = float(posed[:,2].max())
    selected = triangles[(cross[:,2]>1e-10) & (triangles[:,:,2].min(axis=1)>=top-.002)]
    if not len(selected):
        raise ValueError('Source has no enabled upward support patch')
    return dict(entity_id=ENV if island else FRIDGE,prim_path=str(prim.GetPath()),
                z_m=top,threshold_m=.005,triangles_xy_m=selected[:,:,:2].tolist(),
                root_xyz_m=definition['pose']['xyz_m'],root_quat_xyzw=definition['pose']['quat_xyzw'],
                source_sha256=sha(model))


def compile_fridge_case(case, index_path, urdf_path, *, revised=True):
    task = case['task']
    raw_path = Path(case['score_source'])
    assert sha(raw_path)==case['score_source_sha256']
    raw = yaml.safe_load(raw_path.read_bytes())
    declared = raw['scenario']['behavior']['task']
    scene = raw['scenario']['scene']
    index = Path(index_path)
    index = yaml.safe_load(index.read_bytes())
    robot_ref,_,version = scene['robots']['g2']['use'].partition('@')
    robot_manifest = Path(index['components'][robot_ref]['releases'][version]['manifest'])
    robot = yaml.safe_load(robot_manifest.read_bytes())
    _, carton = component(index,scene['objects']['boxed_beverage_a']['use'])
    p,_,_,_ = _collision_mesh_data(Usd.Stage.Open(str(carton)),
        np.array(scene['objects']['boxed_beverage_a'].get('scale',[1,1,1])))
    hull = p[ConvexHull(p).vertices]
    _, fridge = component(index,scene['articulations']['refrigerator_a']['use'])
    shelf_rule = get_support(fridge,scene['articulations']['refrigerator_a'],island=False)
    if task=='3c':
        _, env = component(index,scene['environment']['use'])
        island_rule = get_support(env,scene['environment'],island=True)
    atoms = []
    activations = {}

    def add(atom,payload=None):
        gate = {'all_of':[atoms[-1]['id']] if atoms else []}
        if payload is not None:
            gate['payload_grasp']=payload
            atom['carry_minimum_lift_m']=.01
        activations[atom['id']]=gate
        atom['after']=gate['all_of']
        atoms.append(atom)

    def act(name):
        return declared[name]['action']

    def grasp(key,label,name,release):
        pick = act(name)
        joint,close = next(iter(pick['gripper']['close'].items()))
        opened = act(release)['motions'][0]['joints'][joint]
        assert pick['pose']['pose']['object']=='boxed_beverage_a' and close<opened
        ee=pick['ee']
        owner=robot['semantics']['planning_frames']['entries'][ee]['owner_link']
        atom=dict(id=key,kind='grasp',label=label,source_nodes=[name],object_entity_id=CARTON,
                  robot_entity_id=G2,ee_frame=ee,gripper_owner_link=owner,
                  grasp_policy='lifted_relative_stability/1',
                  grasp_rule=dict(minimum_lift_m=.03,position_tolerance_m=.05,
                                  rotation_tolerance_rad=math.radians(30),stability_duration_s=.5,tau_s=0.),
                  gripper_attempt=dict(joint=joint,ordinal=1,open_position_m=opened,
                                       close_position_m=close,tolerance_m=.0025))
        add(atom)
        return atom

    def nav(key,label,name,payload=None):
        action=act(name)
        if action['type']=='navigate':
            x,y=action['position']
            yaw=action['yaw']
        else:
            from fastsim_plugin_mission.task.planar import PlanarMapping
            root=scene['robots']['g2']['pose']
            from fastsim_plugin_mission.evaluation.action_graph import _yaw
            local=action['joints']
            x,y,yaw=PlanarMapping((*root['xyz_m'][:2],_yaw(root['quat_xyzw']))).to_parent(
                (local[JOINTS[0]],local[JOINTS[1]],local.get(JOINTS[2],0.)))
        add(dict(id=key,kind='navigation',label=label,source_nodes=[name],robot_entity_id=G2,
                 goal_candidates_xy_yaw=[[float(x),float(y),float(yaw)]],position_tolerance_m=.50,heading_required=False,
                 hold_s=.10,base_joints=JOINTS),payload=payload)

    def hinge(key,label,name,tolerance,hold):
        door=act(name)['motions'][0]['door']
        assert door['object']=='refrigerator_a'
        add(dict(id=key,kind='metrics',label=label,source_nodes=[name],hold_s=hold,transition=True,
                 metrics={'hinge_angle':dict(kind='joint_error',entity_id=FRIDGE,joint_id=door['joint'],unit='rad',
                    target=door['target_angle_rad'],tolerance=math.radians(tolerance))}))

    def place(key,label,release,approach,pick,support,hold):
        joint=pick['gripper_attempt']['joint']
        open_command=act(release)['motions'][0]['joints'][joint]
        triangles=np.asarray(support['triangles_xy_m'])
        points=triangles.reshape(-1,2)
        center=points.mean(axis=0)
        region=dict(object_entity_id=CARTON,target_entity_id=support['entity_id'],target_link=support['prim_path'],
                    min_xyz_m=[*points.min(axis=0),support['z_m']-.005],
                    max_xyz_m=[*points.max(axis=0),support['z_m']+.005],
                    minimum_inside_fraction=.5,object_points_m=hull.tolist(),object_hull_points_m=hull.tolist(),
                    fixed_support=support,provenance=dict(source_support_collision_sha256=support['source_sha256'],
                                                          object_collision_usd_sha256=sha(carton)))
        rule=default_rule()
        rule['hold_s']=hold
        add(dict(id=key,kind='place',label=label,source_nodes=[approach,release],object_entity_id=CARTON,
                 robot_entity_id=G2,ee_frame=pick['ee_frame'],gripper_owner_link=pick['gripper_owner_link'],
                 goal_xyz_m=[*center.tolist(),support['z_m']],goal_quat_xyzw=[0.,0.,0.,1.],
                 release_joint=joint,release_position_m=open_command,
                 release_close_position_m=pick['gripper_attempt']['close_position_m'],
                 gripper_attempt=dict(pick['gripper_attempt']),completion_rule=rule,
                 placement_policy=POLICY,position_only=True,place_tiers_m=[[.1,100]],container_region=region))

    if task=='3c':
        right=grasp('pick_right','右手抓取饮料','pick-right-original-counter','island-release-right')
        nav('carry_island','右手携饮料到岛台','island-navigate-with-carton','pick_right')
        place('place_island','饮料稳定放在岛台','island-release-right','island-set-carton-on-surface',right,island_rule,2.)
    pick=grasp('pick_left','左手从岛台重新抓取饮料' if task=='3c' else '左手抓取饮料',
               'island-pick-left' if task=='3c' else 'pick-left','release-left-beverage')
    nav('carry_open','左手携饮料到开门位','navigate-directly-to-right-opening-station','pick_left')
    hinge('open_fridge','右手打开冰箱','open-fridge-right-qp',10,.10)
    nav('carry_place','左手携饮料到放置位','navigate-opening-to-placement','pick_left')
    place('place_fridge','饮料放到冰箱固定隔板','release-left-beverage','place-beverage',pick,shelf_rule,.75)
    nav('navigate_close','到关门位','navigate-placement-to-closing')
    hinge('close_fridge','左手关冰箱','close-left-door110-qp',5,.50)
    raw['evaluation']=dict(atomic_tasks=atoms,grasp_retry_policy='until_source_place/1',
        relationships=dict(schema='mission-evaluation-relations/1',activations=activations))
    spec=compile_spec(raw,sample_id=case['sample'],duration_s=BUDGETS[task],
                      robot_manifests={G2:robot},source_uri=case['source_uri'])
    assert len(spec['atoms'])==(7 if task=='2c' else 10)
    spec.update(fridge_profile=PROFILE,fridge_task=task,
                max_sim_duration_s=BUDGETS[task],evaluation_deadline_s=BUDGETS[task],
                provenance=dict(profile=PROFILE,source_yaml_sha256=case['score_source_sha256'],
                    support_authority='source collision mesh and same-tick native object/fixture poses',
                    source_task_document='2c-3c本地评测交接.md'))
    spec = bind_source_flow(spec, raw['scenario'])
    if not revised:
        return spec
    from xml.etree import ElementTree
    urdf = ElementTree.parse(urdf_path)
    for atom in spec['atoms']:
        if atom['kind'] != 'grasp':
            continue
        joint, = [j for j in urdf.findall('joint') if j.find('child').get('link') == atom['ee_frame']]
        if joint.get('type') != 'fixed' or joint.find('parent').get('link') != atom['gripper_owner_link']:
            raise ValueError('Unverified gripper-center mounting')
        origin = [float(x) for x in joint.find('origin').get('xyz').split()]
        atom['grasp_transport_evidence'] = dict(tcp_from_owner_m=origin, tcp_radius_m=.045,
            horizontal_travel_m=.50, max_drift_m=.01, max_drift_rad=.1745329252)
    return revised_specification(spec)


def revised_specification(spec):
    contract = spec['relationships']
    navigation_predecessors = {
        'carry_island': [],
        'carry_open': ['place_island'] if spec['fridge_task'] == '3c' else [],
        'carry_place': ['open_fridge'],
        'navigate_close': ['place_fridge'],
    }
    for atom in spec['atoms']:
        key = atom['id']
        if atom['kind'] == 'grasp':
            atom['grasp_rule']['minimum_lift_m'] = .01
        elif atom['kind'] == 'navigation':
            contract['activations'][key] = dict(
                all_of=navigation_predecessors[key], require_reentry=True, require_xy_departure=True)
            atom.pop('carry_minimum_lift_m', None)
        elif key == 'open_fridge':
            contract['activations'][key] = {'all_of': ['carry_open']}
        elif key == 'place_island':
            contract['activations'][key] = {'all_of': ['pick_right', 'carry_island']}
        elif key == 'place_fridge':
            contract['activations'][key] = {'all_of': ['pick_left', 'open_fridge', 'carry_place']}
        elif key == 'close_fridge':
            contract['activations'][key] = {'all_of': ['place_fridge', 'navigate_close']}
    return bind_relationships(spec, contract)

