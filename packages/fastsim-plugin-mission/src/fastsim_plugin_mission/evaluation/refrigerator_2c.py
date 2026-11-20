"""Bind 2c source actions and the physical shelf receiving region."""
from copy import deepcopy
import math

from .place_completion import default_rule

BASE_AXES = ['joint_mobile_forward', 'joint_mobile_side', 'joint_mobile_yaw']


def source_atoms(raw):
    scene = raw['scenario']['scene']
    nodes = raw['scenario']['behavior']['task']
    pick = nodes['pick-left']['action']
    object_alias = pick['pose']['pose']['object']
    obj = 'objects.' + object_alias
    assert object_alias in scene['objects'] and pick['type'] == 'pick'
    left = pick['ee']
    release = nodes['release-left-beverage']['action']['motions'][0]['joints']
    joint, = release
    open_q = release[joint]
    close_q = pick['gripper']['close'][joint]
    common = dict(object_entity_id=obj, robot_entity_id='robots.g2', ee_frame=left,
                  gripper_attempt=dict(joint=joint, ordinal=1, open_position_m=open_q,
                                       close_position_m=close_q, tolerance_m=.005))

    def nav(key, label, node):
        action = nodes[node]['action']
        assert action['type'] == 'navigate' and action['robot'] == 'g2'
        return dict(id=key, kind='navigation', label=label, robot_entity_id='robots.g2',
                    base_joints=BASE_AXES, source_nodes=[node],
                    hold_s=.1,
                    goal_candidates_xy_yaw=[[ *action['position'], action['yaw'] ]])

    def door(key, label, phases, tolerance, hold):
        motion = nodes[phases[2]]['action']['motions'][0]
        assert motion['kind'] == 'revolute_door'
        target = motion['door']
        assert target['joint'] in scene['articulations'][target['object']]['initial_state']['joints']
        metrics = dict(door_angle=dict(kind='joint_error', entity_id='articulations.'+target['object'],
                       joint_id=target['joint'], target=target['target_angle_rad'],
                       tolerance=math.radians(tolerance), unit='rad'))
        return dict(id=key, kind='metrics', label=label, source_nodes=phases,
                    metrics=metrics, transition=True, hold_s=hold)

    placement = nodes['place-beverage']['action']['motions'][0]['target']
    assert placement['trans'][0]['from_object'] == object_alias
    target, = placement['pose']['data']
    assert placement['pose']['source'] == 'inline' and placement['pose']['frame'] == 'world'
    quat = target['quaternion']
    opened = door('open_refrigerator','打开冰箱门',
                  ['approach-fridge-handle-right','close-right-on-fridge-handle',
                   'open-fridge-right-qp','release-right-fridge-handle'], 10, .10)
    closed = door('close_refrigerator','关闭冰箱门',
                  ['approach-left-handle110','grasp-left-handle110','close-left-door110-qp',
                   'release-left-handle-after-close','settle-closed-door'], 5, .50)
    assert opened['metrics']['door_angle']['joint_id'] == closed['metrics']['door_angle']['joint_id']
    return [
        dict(id='grasp_beverage', kind='grasp', label='抓取饮料', source_nodes=['pick-left','lift-left'],
             grasp_policy='lifted_relative_stability/1',
             grasp_rule=dict(minimum_lift_m=.03, tau_s=.05, stability_duration_s=.50,
                             position_tolerance_m=.05, rotation_tolerance_rad=math.radians(30)),
             **deepcopy(common)),
        nav('carry_to_opening','携饮料到开门位','navigate-directly-to-right-opening-station'),
        opened,
        nav('carry_to_placement','携饮料到放置位','navigate-opening-to-placement'),
        dict(id='place_beverage', kind='place', label='饮料放入冰箱隔板',
             source_nodes=['preplace-beverage','insert-beverage-high','place-beverage',
                           'release-left-beverage','settle-released-beverage'],
             goal_xyz_m=target['position'], goal_quat_xyzw=[quat[1],quat[2],quat[3],quat[0]],
             position_only=True, placement_policy='container_released_stable/1', completion_rule=default_rule(),
             release_joint=joint, release_position_m=open_q, release_close_position_m=close_q,
             goal_reference_entity_id=opened['metrics']['door_angle']['entity_id'],
             **deepcopy(common)),
        nav('navigate_to_closing','走到关门位','navigate-placement-to-closing'),
        closed,
    ]


def bind_shelf(raw, *, source, project):
    """Compile fixed shelf and beverage collision geometry in the runtime body frame."""
    from itertools import product
    from pathlib import Path
    from urllib.parse import unquote, urlsplit

    import numpy as np
    from fastsim.config import load_project
    from pxr import Usd, UsdGeom, UsdPhysics
    from scipy.spatial import ConvexHull
    from scipy.spatial.transform import Rotation

    from .artifacts import plain
    from .container_place import validate
    from .fruit_geometry import _collision_mesh_data

    scene = raw['scenario']['scene']
    atom = next(a for a in raw['evaluation']['atomic_tasks'] if a['id'] == 'place_beverage')
    context = load_project(source, project_file=project)

    def component(entity):
        kind, alias = entity.split('.', 1)
        definition = scene[kind][alias]
        bound = context.registry.resolve(definition['use'], raw['backend'])
        model_resource = plain(bound.manifest.variants[bound.variant_name])['resources']['model']
        model = context.resolver.resolve(model_resource['uri'], base_dir=Path(unquote(urlsplit(bound.resource_source).path)).parent,
                                         expected_sha256=model_resource['sha256'])
        stage = Usd.Stage.Open(str(model.local_path))
        if stage is None or not stage.GetDefaultPrim().IsValid():
            raise ValueError(f'2c component has no composed collision stage: {definition["use"]}')
        return definition, stage, dict(reference=definition['use'], model_sha256=model.sha256)

    fridge, stage, fridge_receipt = component(atom['goal_reference_entity_id'])
    beverage, item_stage, item_receipt = component(atom['object_entity_id'])
    if fridge.get('scale', [1,1,1]) != [1,1,1]:
        raise ValueError('Scaled 2c refrigerator shelf requires an explicit scale binding')

    root = stage.GetDefaultPrim()
    body = root.GetChild('Refrigerator015_Body')
    shelf = body.GetChild('FixedShelf4')
    if not body.HasAPI(UsdPhysics.RigidBodyAPI) or not shelf.IsA(UsdGeom.Mesh) or not shelf.HasAPI(UsdPhysics.CollisionAPI):
        raise ValueError('Published 2c fridge must provide its fixed collision shelf on the rigid body')
    if UsdPhysics.CollisionAPI(shelf).GetCollisionEnabledAttr().Get() is False:
        raise ValueError('2c receiving shelf collision is disabled')
    cache = UsdGeom.XformCache()
    body_transform = np.asarray(cache.GetLocalToWorldTransform(body), float)
    shelf_transform = np.asarray(cache.GetLocalToWorldTransform(shelf), float)
    if not np.allclose(np.asarray(cache.GetLocalToWorldTransform(root)), np.eye(4), atol=1e-8):
        raise ValueError('2c asset root has an additional authored transform')
    # USD references are composed into the simulator's metre-stage; the
    # published component already authors its local sizes in metre values.
    pose = fridge['pose']
    spawn_rotation = Rotation.from_quat(pose['quat_xyzw'])
    spawn_translation = np.asarray(pose['xyz_m'])
    axis = body_transform[:3,:3].T
    if not np.allclose(axis.T @ axis, np.eye(3), atol=1e-6) or np.linalg.det(axis) < 0:
        raise ValueError('2c rigid shelf body frame is not a proper rigid transform')
    body_rotation = spawn_rotation * Rotation.from_matrix(axis)
    body_translation = spawn_rotation.apply(body_transform[3,:3]) + spawn_translation
    matrix = body_rotation.as_matrix()
    if not np.allclose(np.abs(matrix), np.rint(np.abs(matrix)), atol=1e-6):
        raise ValueError('2c refrigerator shelf region requires axis-aligned placement')
    vertices = np.asarray(UsdGeom.Mesh(shelf).GetPointsAttr().Get(), float)
    shelf_asset = (np.c_[vertices, np.ones(len(vertices))] @ shelf_transform)[:,:3]
    shelf_world = spawn_rotation.apply(shelf_asset) + spawn_translation
    lo, hi = shelf_world.min(axis=0), shelf_world.max(axis=0)
    deck_top, deck_thickness = hi[2], hi[2]-lo[2]
    if not .001 < deck_thickness < .02 or np.any((hi-lo)[:2] < .1):
        raise ValueError('2c FixedShelf4 lacks the expected flat collision deck geometry')
    horizontal_center = np.asarray(atom['goal_xyz_m'])
    if np.any(horizontal_center[:2] <= lo[:2]) or np.any(horizontal_center[:2] >= hi[:2]):
        raise ValueError('YAML places the beverage outside its published refrigerator shelf')
    world_bounds = [(lo[0],hi[0]),(lo[1],hi[1]),(deck_top,deck_top+deck_thickness)]
    local = body_rotation.inv().apply(np.asarray(list(product(*world_bounds)))-body_translation)

    points, triangles, _, _ = _collision_mesh_data(item_stage, np.asarray(beverage.get('scale',[1,1,1]),float))
    areas = np.linalg.norm(np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0]), axis=1)/2
    if areas.sum() <= 0:
        raise ValueError('Beverage collision geometry has no surface area')
    sampled = np.searchsorted(np.cumsum(areas)/areas.sum(), (np.arange(512)+.5)/512)
    region = dict(object_entity_id=atom['object_entity_id'], target_entity_id=atom['goal_reference_entity_id'],
        target_link=body.GetName(), min_xyz_m=local.min(axis=0).tolist(),max_xyz_m=local.max(axis=0).tolist(),
        minimum_inside_fraction=.5, projection_policy='gravity_xy_and_floor_height/1',below_floor_tolerance_m=.005,
        object_points_m=triangles[sampled].mean(axis=1).tolist(),
        object_hull_points_m=points[ConvexHull(points).vertices].tolist(),
        provenance=dict(receiver=fridge_receipt, object=item_receipt, shelf_prim=str(shelf.GetPath()),
                        nominal_shelf_world_min_m=lo.tolist(), nominal_shelf_world_max_m=hi.tolist(),
                        rigid_body_world_xyz_m=body_translation.tolist(),
                        rigid_body_world_quat_xyzw=body_rotation.as_quat().tolist(),
                        region_authority='fixed_shelf_collision_deck_top_and_footprint'))
    validate(region)
    atom.update(goal_reference_link=body.GetName(),container_region=region,
                goal_xyz_m=body_rotation.inv().apply(horizontal_center-body_translation).tolist(),
                goal_quat_xyzw=(body_rotation.inv()*Rotation.from_quat(atom['goal_quat_xyzw'])).as_quat().tolist())
