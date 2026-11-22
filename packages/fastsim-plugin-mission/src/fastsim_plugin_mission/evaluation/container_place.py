"""Explicit source-bound container volumes; measured occupancy, release and rest.

A volume is an authored evaluation region, never an appliance's outer bounds.
Collision samples represent surface area; the configured majority and root must be inside.
"""
from dataclasses import replace
import math
import numpy as np

POLICY = 'container_released_stable/1'


def validate(region):
    required = {'object_entity_id','target_entity_id','target_link','min_xyz_m','max_xyz_m','minimum_inside_fraction'}
    if not isinstance(region,dict) or not required <= region.keys():
        raise ValueError('Container region requires explicit object, target link and interior bounds')
    lo,hi=np.asarray(region['min_xyz_m'],float),np.asarray(region['max_xyz_m'],float)
    fraction=region['minimum_inside_fraction']
    if lo.shape!=(3,) or hi.shape!=(3,) or not np.isfinite([lo,hi]).all() or np.any(hi<=lo):
        raise ValueError('Container bounds must be finite ordered local XYZ metres')
    if type(fraction) not in (int,float) or not .5 <= fraction <= 1:
        raise ValueError('Container main geometry fraction must be at least one half')
    points=np.asarray(region.get('object_points_m',[]),float)
    if points.ndim!=2 or points.shape[1:]!=(3,) or len(points)<4 or not np.isfinite(points).all():
        raise ValueError('Container evaluation requires compiled collision surface samples')
    if region.get('placement_policy') in {'controlled_container_level_distance/3', 'controlled_container_level_distance/4'}:
        from .level_place import validate_levelness
        validate_levelness(region)
    if not region.get('provenance'):
        raise ValueError('Container geometry requires source provenance')
    if region.get('projection_policy'):
        if region['projection_policy'] != 'gravity_xy_and_floor_height/1':
            raise ValueError('Unsupported container projection policy')
        policy = region.get('receiving_floor_policy', 'lowest_collision_point/1')
        if policy not in {'lowest_collision_point/1', 'open_wire_rack_root_height/1'}:
            raise ValueError('Unsupported receiving floor policy')
        if policy == 'open_wire_rack_root_height/1' and region.get('provenance', {}).get('receiver_type') != 'open_wire_rack':
            raise ValueError('Open-wire-rack height requires an explicitly authored rack receiver')
        for name in ('below_floor_tolerance_m',):
            value=region.get(name)
            if type(value) not in (int,float) or not math.isfinite(value) or value < 0:
                raise ValueError('Projection height gates require finite nonnegative metres')


def compile_regions(raw,regions,*,source,project):
    """Read only declared component geometry through Core; no simulator/asset preparation."""
    from pathlib import Path
    from copy import deepcopy
    from fastsim.config import load_project
    from pxr import Usd,UsdGeom
    from .artifacts import plain
    from .fruit_geometry import _collision_mesh_data
    ctx=load_project(source,project_file=project);scene=raw['scenario']['scene'];result=[]
    def component(entity):
        group,name=entity.split('.',1);definition=scene[group][name]
        selected=ctx.registry.resolve(definition['use'],raw.get('backend','isaaclab'))
        variant=plain(selected.manifest.variants[selected.variant_name]);resource=variant['resources']['model']
        if not resource.get('sha256'):raise ValueError('Container component model requires SHA256')
        owner=Path(selected.resource_source);model=ctx.resolver.resolve(resource['uri'],base_dir=owner.parent,expected_sha256=resource['sha256'])
        stage=Usd.Stage.Open(str(model.local_path))
        if stage is None:raise ValueError('Container component USD unavailable')
        return definition,stage,dict(component_reference=definition['use'],model_sha256=resource['sha256'],manifest_sha256=selected.manifest.digest)
    for declaration in regions:
        region=deepcopy(declaration)
        definition,stage,obj_provenance=component(region['object_entity_id'])
        vertices,triangles,_,_= _collision_mesh_data(stage,np.asarray(definition.get('scale',[1,1,1]),float))
        area=np.linalg.norm(np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0]),axis=1)/2
        if area.sum()<=0:raise ValueError('Container object has no collision surface area')
        # Deterministic area-weighted quadrature, independent of vertex density.
        indices=np.searchsorted(np.cumsum(area)/area.sum(),(np.arange(512)+.5)/512)
        region['object_points_m']=triangles[indices].mean(axis=1).tolist()
        if region.get('projection_policy'):
            from scipy.spatial import ConvexHull
            region['object_hull_points_m']=vertices[ConvexHull(vertices).vertices].tolist()
        if region.get('placement_policy') in {'controlled_container_level_distance/3', 'controlled_container_level_distance/4'}:
            from .level_place import compile_normal
            region['levelness_normal_local'], region['levelness_geometry'] = compile_normal(vertices)
        definition,stage,target_provenance=component(region['target_entity_id'])
        candidates=[p for p in stage.Traverse(Usd.TraverseInstanceProxies()) if p.GetName()==region['target_link']]
        if len(candidates)!=1:raise ValueError('Container target link must resolve uniquely')
        if region.get('bind_source_root'):
            from pxr import UsdPhysics
            transform=np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(candidates[0]))
            incoming=[p for p in stage.Traverse(Usd.TraverseInstanceProxies())
                      if p.IsA(UsdPhysics.Joint) and candidates[0].GetPath() in UsdPhysics.Joint(p).GetBody1Rel().GetTargets()]
            if not np.allclose(transform,np.eye(4),atol=1e-9) or any(not p.IsA(UsdPhysics.FixedJoint) or UsdPhysics.Joint(p).GetBody0Rel().GetTargets() for p in incoming):
                raise ValueError('Source-root region requires an identity body fixed to the source root')
            region['root_reference_binding']='identity_fixed_root_body/1'
        if definition.get('scale',[1,1,1])!=[1,1,1]:raise ValueError('Scaled container link requires an explicit scaled region compiler')
        bounds=UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_,UsdGeom.Tokens.render,UsdGeom.Tokens.proxy]).ComputeLocalBound(candidates[0]).ComputeAlignedRange()
        lo,hi=np.asarray(bounds.GetMin()),np.asarray(bounds.GetMax())
        if np.any(np.asarray(region['min_xyz_m'])<lo-1e-6) or np.any(np.asarray(region['max_xyz_m'])>hi+1e-6):
            raise ValueError('Authored container interior leaves the source target link bounds')
        region['provenance']=dict(object=obj_provenance,target=target_provenance,target_prim=str(candidates[0].GetPath()),region_authority='explicit_container_interior_local_box',sampling='512_area_weighted_collision_triangle_centroids')
        validate(region);result.append(region)
    return result


def measure(atom,state,snapshot,values):
    from .action_graph import _compose,_inverse,_rotate
    region=atom['container_region']
    obj=next((p for p in snapshot.poses if p.entity_id==atom['object_entity_id'] and p.link_id is None and p.frame_id in {'world','frame.world'}),None)
    ref=next((p for p in snapshot.poses if p.entity_id==region['target_entity_id'] and p.link_id==state['goal_reference_link_id'] and p.frame_id in {'world','frame.world'}),None)
    evidence=dict(policy=POLICY,validity='unavailable',passed=None,reason='container_or_object_pose_unavailable')
    output=dict(values)
    if obj is not None and ref is not None:
        relative=_compose(_inverse((ref.xyz_m,ref.quat_xyzw)),(obj.xyz_m,obj.quat_xyzw))
        points=np.asarray([np.asarray(_rotate(relative[1],tuple(p)))+relative[0] for p in region['object_points_m']])
        lo,hi=np.asarray(region['min_xyz_m']),np.asarray(region['max_xyz_m'])
        root=np.asarray(relative[0]);fraction=float(np.mean(np.all((points>=lo)&(points<=hi),axis=1)))
        threshold=region['minimum_inside_fraction']
        if region.get('projection_policy'):
            # Project physical geometry along world gravity, never camera pixels.
            from itertools import product
            hull_points=region.get('object_hull_points_m', region['object_points_m'])
            world=np.asarray([np.asarray(_rotate(obj.quat_xyzw,tuple(p)))+obj.xyz_m for p in hull_points])
            corners=np.asarray([np.asarray(_rotate(ref.quat_xyzw,tuple(p)))+ref.xyz_m
                                for p in product(*zip(lo,hi))])
            fraction,root_inside=projected_overlap(world[:,:2],corners[:,:2],np.asarray(obj.xyz_m[:2]))
            floor=float(corners[:,2].min());bottom=float(world[:,2].min());gap=bottom-floor
            # A vertical plate may rest anywhere within the receiving basket's
            # vertical envelope. Do not mistake its walls' lowest bound for a
            # precise contact plane, nor impose a new arbitrary 5cm gap gate.
            max_gap=float(corners[:,2].max()-floor)+region['below_floor_tolerance_m']
            tolerance = region['below_floor_tolerance_m']
            floor_policy = region.get('receiving_floor_policy', 'lowest_collision_point/1')
            vertical_reference = (float(obj.xyz_m[2])-floor
                                  if floor_policy == 'open_wire_rack_root_height/1' else gap)
            height_ok = -tolerance <= vertical_reference <= max_gap
            enough=fraction > .5 if threshold == .5 else fraction >= threshold
            passed=bool(root_inside and enough and height_ok)
            reason=(None if passed else 'object_below_container_floor' if vertical_reference < -tolerance
                    else 'object_above_container_receiving_height' if vertical_reference > max_gap
                    else 'object_projection_not_inside_container')
            evidence.update(validity='valid',passed=passed,reason=reason,inside_fraction=fraction,
                required_inside_fraction=threshold,inside_comparison='greater' if threshold == .5 else 'greater_equal',
                projection_policy=region['projection_policy'],projection_frame='world_XY_along_gravity',
                root_projection_inside=root_inside,receiving_floor_world_z_m=floor,object_bottom_world_z_m=bottom,
                bottom_to_floor_m=gap,below_floor_tolerance_m=tolerance,max_floor_gap_m=max_gap,
                receiving_floor_policy=floor_policy,root_to_floor_m=float(obj.xyz_m[2])-floor,
                orientation_is_a_gate=False)
            for key in (() if atom.get('placement_policy') in {'controlled_container_distance/2', 'controlled_container_level_distance/3', 'controlled_container_level_distance/4'} else ('position','place_region')):
                if key in output:
                    output[key]=replace(output[key],value=0. if passed else 1.,passed=passed,validity='valid',error=reason)
            if atom.get('placement_policy') in {'controlled_container_level_distance/3', 'controlled_container_level_distance/4'}:
                from .level_place import measure_levelness
                evidence['levelness'] = measure_levelness(region, obj)
            return output,evidence
        enough = fraction > .5 if threshold == .5 else fraction >= threshold
        passed=bool(np.all(root>=lo) and np.all(root<=hi) and enough)
        evidence.update(validity='valid',passed=passed,reason=None if passed else 'object_not_mainly_inside_container',inside_fraction=fraction,required_inside_fraction=threshold,inside_comparison='greater' if threshold == .5 else 'greater_equal',root_local_xyz_m=root.tolist(),min_xyz_m=lo.tolist(),max_xyz_m=hi.tolist(),target_entity_id=region['target_entity_id'],target_link=region['target_link'],orientation_is_a_gate=False)
    for key in (() if atom.get('placement_policy') in {'controlled_container_distance/2', 'controlled_container_level_distance/3', 'controlled_container_level_distance/4'} else ('position','place_region')):
        if key in output:
            metric=output[key]
            output[key]=replace(metric,value=0. if evidence['passed'] is True else 1.,passed=evidence['passed'],validity=evidence['validity'],error=evidence['reason'])
    if atom.get('placement_policy') in {'controlled_container_level_distance/3', 'controlled_container_level_distance/4'}:
        from .level_place import measure_levelness
        evidence['levelness'] = measure_levelness(region, obj)
    return output,evidence


def projected_overlap(points, region_points, root):
    """Convex collision footprint area clipped against the receiving footprint."""
    from scipy.spatial import ConvexHull,QhullError
    def hull(points):
        try:return points[ConvexHull(points).vertices]
        except QhullError:raise ValueError('Degenerate projected collision footprint')
    subject,boundary=hull(np.asarray(points)),hull(np.asarray(region_points))
    def cross(a,b):return float(a[0]*b[1]-a[1]*b[0])
    def area(poly):
        return abs(sum(cross(a,b) for a,b in zip(poly,np.roll(poly,-1,axis=0)))/2) if len(poly)>=3 else 0.
    inside=True;clipped=list(subject)
    for a,b in zip(boundary,np.roll(boundary,-1,axis=0)):
        edge=b-a;inside=inside and cross(edge,root-a)>=-1e-10
        source=clipped;clipped=[]
        if not source:continue
        for start,end in zip(source,[*source[1:],source[0]]):
            ds,de=cross(edge,start-a),cross(edge,end-a)
            if (ds>=0)!=(de>=0):clipped.append(start+(end-start)*ds/(ds-de))
            if de>=0:clipped.append(end)
    return min(1.,max(0.,area(clipped)/area(subject))),bool(inside)
