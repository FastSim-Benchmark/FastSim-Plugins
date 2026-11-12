"""Release followed by continuous position/support admission and positional rest.

Only reads measured joints and poses. A near-surface pass while held is not a
completed place. No orientation or measured-contact-force gate is introduced.
"""
from __future__ import annotations
import math
from .grasp_motion import _relative


def default_rule():
    return dict(policy='released_stable/1',hold_s=.75,
                position_stability_tolerance_m=.005,release_tolerance_m=.0025,max_gap_s=.25)


class ReleasedPlaceDetector:
    def __init__(self,atom,catalog,*,support_link_id=None):
        self.atom=atom;self.rule=atom['completion_rule']
        self.has_closed=False;self.since=None;self.anchor=None;self.previous=None
        self.support_link_id=support_link_id
        matches=[j for a in catalog.articulations if a.entity_id==atom['robot_entity_id']
                 for j in a.joints if j.authored_name==atom.get('release_joint') and j.position_unit=='m']
        self.joint_id=matches[0].joint_id if len(matches)==1 else None
        self.last_result=dict(passed=False,validity='valid',reason='awaiting_release_and_stability',
                              released=False,stable_s=0.,hold_s=self.rule['hold_s'])

    def _reset(self):
        self.since=None;self.anchor=None

    def update(self,snapshot,*,eligible,region_ready):
        now=snapshot.evidence.sim_time_s
        if self.previous is not None and now-self.previous>self.rule['max_gap_s']+1e-9:self._reset()
        self.previous=now
        def result(reason,*,validity='valid',released=False,error=None,stable=0.,position_error=None,passed=False):
            self.last_result=dict(passed=passed,validity=validity,reason=reason,released=released,
                release_error_m=error,release_joint_position_m=value,stable_s=stable,hold_s=self.rule['hold_s'],
                object_stability_error_m=position_error,
                position_stability_tolerance_m=self.rule['position_stability_tolerance_m'],
                release_tolerance_m=self.rule['release_tolerance_m'],closing_observed=self.has_closed)
            return self.last_result
        value=next((j.position for j in snapshot.joints if j.entity_id==self.atom['robot_entity_id']
                    and j.joint_id==self.joint_id and j.unit=='m'),None)
        close=self.atom.get('release_close_position_m', (self.atom.get('gripper_attempt') or {}).get('close_position_m'))
        opening=self.atom.get('release_position_m')
        if value is None or not math.isfinite(value) or close is None or opening is None or close==opening:
            self._reset();return result('release_joint_or_direction_unavailable',validity='unavailable')
        if not eligible:
            self._reset();self.has_closed=False;return result('awaiting_source_placement_cycle')
        travel=(value-opening)*(1 if close>opening else -1)
        if travel>self.rule['release_tolerance_m']:self.has_closed=True
        released=travel<=self.rule['release_tolerance_m'];error=max(0.,travel)
        if not self.has_closed:
            self._reset();return result('release_transition_not_observed',released=released,error=error)
        if not released:
            self._reset();return result('awaiting_gripper_release',error=error)
        if not region_ready:
            self._reset();return result('goal_or_support_surface_not_met',released=True,error=error)
        obj=next((p for p in snapshot.poses if p.entity_id==self.atom['object_entity_id']
                  and p.link_id is None and p.frame_id in {'world','frame.world'}),None)
        if obj is None:
            self._reset();return result('object_pose_unavailable',validity='unavailable',released=True,error=error)
        support=(self.atom.get('support_surface') or {}).get('support_entity_id')
        if support is None:support=self.atom.get('goal_reference_entity_id')
        if support:
            reference=next((p for p in snapshot.poses if p.entity_id==support and p.link_id==self.support_link_id
                            and p.frame_id in {'world','frame.world'}),None)
            relative=_relative(reference,obj) if reference else None
            if relative is None:
                self._reset();return result('support_pose_unavailable',validity='unavailable',released=True,error=error)
            xyz=relative[0]
        else:xyz=obj.xyz_m
        if not all(math.isfinite(x) for x in xyz):
            self._reset();return result('nonfinite_position',validity='unavailable',released=True,error=error)
        drift=math.dist(xyz,self.anchor) if self.anchor is not None else 0.
        if self.since is None or drift>self.rule['position_stability_tolerance_m']+1e-9:
            self.since=now;self.anchor=xyz
        elapsed=now-self.since
        passed=elapsed+1e-9>=self.rule['hold_s']
        return result(None if passed else 'awaiting_released_object_stability',released=True,error=error,
                      stable=elapsed,position_error=drift,passed=passed)
