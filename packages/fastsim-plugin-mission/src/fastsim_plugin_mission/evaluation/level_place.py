"""Source-geometry plane tilt to gravity and continuous placement quality.

Only explicit level-distance specifications opt in; historical specs are frozen.
Yaw and the sign of the geometric plane normal do not affect levelness.
"""
from __future__ import annotations
import math
import numpy as np

POLICY = 'controlled_container_level_distance/3'

def interpolate(value, anchors):
    if value <= anchors[0][0]: return float(anchors[0][1])
    if value >= anchors[-1][0]: return float(anchors[-1][1])
    for (a,x),(b,y) in zip(anchors,anchors[1:]):
        if value <= b:return float(x+(y-x)*(value-a)/(b-a))
    raise ValueError('Unreachable score interpolation')

def validate_levelness(region):
    rule=region.get('levelness',{})
    if rule.get('policy')!='collision_principal_plane_to_gravity/1':
        raise ValueError('Levelness requires source collision principal plane to gravity')
    normal=np.asarray(region.get('levelness_normal_local'),float)
    if normal.shape!=(3,) or not np.isfinite(normal).all() or not np.isclose(np.linalg.norm(normal),1,atol=1e-6):
        raise ValueError('Compiled unit plane normal is required')
    for key in ['tilt_score_anchors_deg','distance_score_anchors_m']:
        rows=np.asarray(rule.get(key),float)
        if rows.ndim!=2 or rows.shape[1]!=2 or len(rows)<2 or not np.isfinite(rows).all():
            raise ValueError('Finite score anchors required')
        if np.any(np.diff(rows[:,0])<=0) or np.any(np.diff(rows[:,1])>0) or np.any(rows[:,1]<0) or np.any(rows[:,1]>100):
            raise ValueError('Score anchors must increase in distance/angle and not increase in score')
    if rule.get('minimum_success_score')!=60:
        raise ValueError('This version uses minimum task score 60')
    if region.get('placement_policy') == 'controlled_container_level_distance/4':
        if rule.get('combination') != 'weighted_distance_levelness/1' or rule.get('distance_weight') != .7 or rule.get('levelness_weight') != .3 or rule.get('maximum_tilt_deg') != 45:
            raise ValueError('Weighted v4 requires 70/30 and maximum tilt 45deg')
    if not region.get('levelness_geometry'):
        raise ValueError('Compiled source geometry plane provenance required')

def compile_normal(vertices):
    from scipy.spatial import ConvexHull
    points=np.asarray(vertices,float);points=points[ConvexHull(points).vertices]
    eigenvalues,axes=np.linalg.eigh(np.cov(points.T))
    if eigenvalues[1]<=0 or eigenvalues[0]/eigenvalues[1]>.25:
        raise ValueError('Object has no unambiguous thin principal plane; explicit geometry binding required')
    return axes[:,0].tolist(),dict(method='collision_convex_hull_principal_plane/1',eigenvalues_m2=eigenvalues.tolist(),yaw_scored=False,normal_sign_scored=False)

def measure_levelness(region, pose):
    if pose is None:return dict(validity='unavailable',score=None,tilt_deg=None,reason='object_pose_unavailable')
    from .action_graph import _rotate
    normal=np.asarray(_rotate(pose.quat_xyzw,tuple(region['levelness_normal_local'])),float)
    if not np.isfinite(normal).all() or np.linalg.norm(normal)<1e-9:
        return dict(validity='invalid',score=None,tilt_deg=None,reason='object_plane_unavailable')
    angle=math.degrees(math.acos(float(np.clip(abs(normal[2])/np.linalg.norm(normal),0,1))))
    rule=region['levelness'];return dict(validity='valid',tilt_deg=angle,score=interpolate(angle,rule['tilt_score_anchors_deg']),normal_local=region['levelness_normal_local'],normal_world=normal.tolist(),gravity_axis_world=[0,0,1],yaw_scored=False,normal_sign_scored=False,score_anchors_deg=rule['tilt_score_anchors_deg'],geometry=region['levelness_geometry'])


def combine_quality(distance_score, levelness_score, rule):
    if rule.get('combination') == 'weighted_distance_levelness/1':
        return rule['distance_weight'] * distance_score + rule['levelness_weight'] * levelness_score
    return distance_score * levelness_score / 100.
