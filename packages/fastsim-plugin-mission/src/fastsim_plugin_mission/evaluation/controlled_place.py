"""Measured carry-to-goal and gripper-opening proof before container settlement.

Historical occupancy-only container specifications retain their original meaning.
The new policy preserves the actual source-goal root distance for tier scoring.
"""
from __future__ import annotations
import math
from .grasp_motion import _relative, _rotation_distance
from .place_completion import ReleasedPlaceDetector

POLICY = 'controlled_container_distance/2'


class ControlledContainerDetector(ReleasedPlaceDetector):
    """Require verified grasp and a continuous in-goal carry before opening."""
    carry_hold_s = .25
    carry_position_tolerance_m = .01
    carry_rotation_tolerance_rad = math.radians(15)
    opening_delta_m = .0005
    reclose_delta_m = .0001

    def __init__(self, atom, catalog, **kwargs):
        super().__init__(atom, catalog, **kwargs)
        links = [link.link_id for link in catalog.links
                 if link.entity_id == atom['robot_entity_id']
                 and atom.get('gripper_owner_link') in (link.link_id, link.authored_name)]
        if len(links) != 1:
            raise ValueError('Controlled placement needs one measured gripper link')
        self.gripper_link = links[0]
        self.carry_since = self.carry_reference = self.previous_travel = None
        self.opening_peak_travel = None
        self.opening_started = self.release_authorized = False
        self.last_seen = None

    def update(self, snapshot, *, eligible, region_ready, grasp_verified=False):
        now = snapshot.evidence.sim_time_s
        pose = lambda entity, link: next((p for p in snapshot.poses if p.entity_id == entity
            and p.link_id == link and p.frame_id in {'world', 'frame.world'}), None)
        obj = pose(self.atom['object_entity_id'], None)
        hand = pose(self.atom['robot_entity_id'], self.gripper_link)
        value = next((j.position for j in snapshot.joints if j.entity_id == self.atom['robot_entity_id']
                      and j.joint_id == self.joint_id and j.unit == 'm'), None)
        relation = _relative(hand, obj) if hand is not None and obj is not None else None
        available = (value is not None and math.isfinite(value) and relation is not None
                     and all(math.isfinite(x) for x in (*relation[0], *relation[1])))
        gap = self.last_seen is not None and now - self.last_seen > self.rule['max_gap_s'] + 1e-9
        self.last_seen = now
        if not available or not eligible or gap:
            self.carry_since = self.carry_reference = self.previous_travel = None
            self.opening_peak_travel = None
            self.opening_started = self.release_authorized = False
        travel = None
        ready = False
        drift = angle = None
        if available:
            close = self.atom['gripper_attempt']['close_position_m']
            opening = self.atom['release_position_m']
            travel = (value - opening) * (1 if close > opening else -1)
            closed = travel > self.rule['release_tolerance_m']
            # A genuinely new closing phase permits another attempt. It cannot
            # reuse a previous failed release's carry qualification.
            if (self.opening_started and closed and self.previous_travel is not None
                    and travel - self.previous_travel > self.reclose_delta_m):
                self.opening_started = self.release_authorized = False
                self.carry_since = self.carry_reference = None
                self.opening_peak_travel = None
            if eligible and closed and not self.opening_started:
                if self.opening_peak_travel is None:
                    self.opening_peak_travel = travel
                self.opening_peak_travel = max(self.opening_peak_travel, travel)
                # Accumulate small physical opening increments as well as one
                # large increment; a slow jaw opening must not evade the gate.
                begins_opening = self.opening_peak_travel - travel >= self.opening_delta_m
                if self.carry_reference is not None:
                    drift = math.dist(relation[0], self.carry_reference[0])
                    angle = _rotation_distance(relation[1], self.carry_reference[1])
                stable = (drift is not None and drift <= self.carry_position_tolerance_m
                          and angle <= self.carry_rotation_tolerance_rad)
                ready = bool(grasp_verified and region_ready and stable and self.carry_since is not None
                             and now - self.carry_since + 1e-9 >= self.carry_hold_s)
                if begins_opening:
                    self.opening_started = True
                    self.release_authorized = ready
                elif grasp_verified and region_ready:
                    if self.carry_since is None or not stable:
                        self.carry_since, self.carry_reference = now, relation
                else:
                    self.carry_since = self.carry_reference = None
            # A one-sample transition straight to open also needs carry proof
            # from the preceding closed phase, valid at this same observation.
            elif eligible and not closed and not self.opening_started:
                if self.carry_reference is not None:
                    drift = math.dist(relation[0], self.carry_reference[0])
                    angle = _rotation_distance(relation[1], self.carry_reference[1])
                ready = bool(grasp_verified and region_ready and self.carry_since is not None
                             and now - self.carry_since + 1e-9 >= self.carry_hold_s
                             and drift is not None and drift <= self.carry_position_tolerance_m
                             and angle <= self.carry_rotation_tolerance_rad)
                self.opening_started, self.release_authorized = True, ready
            self.previous_travel = travel
        result = super().update(snapshot, eligible=eligible,
                                region_ready=bool(region_ready and self.release_authorized))
        result.update(policy=self.atom.get("placement_policy", POLICY), controlled_release_authorized=self.release_authorized,
            independent_grasp_verified=grasp_verified, opening_started=self.opening_started,
            carry_hold_s=self.carry_hold_s, carry_stable_s=max(0., now-self.carry_since) if self.carry_since is not None else 0.,
            carry_position_error_m=drift, carry_rotation_error_rad=angle,
            carry_position_tolerance_m=self.carry_position_tolerance_m,
            carry_rotation_tolerance_rad=self.carry_rotation_tolerance_rad,
            opening_delta_m=self.opening_delta_m, reclose_delta_m=self.reclose_delta_m)
        if not self.release_authorized:
            result['reason'] = ('awaiting_independent_grasp' if not grasp_verified
                                else 'controlled_carry_to_goal_before_opening_not_verified')
        self.last_result = result
        return result
