"""Position-triggered grasp evidence for Mission evaluation.

Grasp succeeds only after the object moves from its initial root position,
waits through the configured transition, and maintains a stable gripper-relative
pose for the required interval. Lift-aware specifications additionally require
continuous world-Z elevation above the initial observed object root height.
Linear velocity is not a trigger or criterion. The explicit lift_once/1 opt-in
latches success on the first above-threshold lift without a stable-pose interval;
the default detector keeps its former transition and stability requirements.
Bottom-lift evidence uses the lowest point of the world-transformed collision hull.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .models import EvaluationSnapshot, PoseFact


DEFAULT_GRASP_POSITION_TOLERANCE_M = 0.050
DEFAULT_GRASP_ROTATION_TOLERANCE_RAD = math.radians(30.0)
DEFAULT_GRASP_POLICY = "lifted_relative_stability/1"
DEFAULT_MINIMUM_LIFT_M = 0.01
DEFAULT_LIFT_ONCE_MINIMUM_M = 0.03
BOTTOM_LIFT_POLICY = "bottom_lift_once/1"
LIFT_POLICIES = ("lifted_relative_stability/1", "lift_once/1", BOTTOM_LIFT_POLICY)


@dataclass(frozen=True, slots=True)
class GraspMotionConfig:
    object_entity_id: str
    gripper_entity_id: str
    gripper_link_id: str
    motion_position_threshold_m: float = 0.005
    tau_s: float = 1.0
    stability_duration_s: float = 0.75
    position_tolerance_m: float = DEFAULT_GRASP_POSITION_TOLERANCE_M
    rotation_tolerance_rad: float = DEFAULT_GRASP_ROTATION_TOLERANCE_RAD
    max_gap_s: float = 0.25
    # Zero preserves frozen relative_stability/2 results. New lift-aware
    # specifications set a positive world-Z clearance at compilation.
    minimum_lift_m: float = 0.0

    def __post_init__(self) -> None:
        for name in ("object_entity_id", "gripper_entity_id", "gripper_link_id"):
            if type(getattr(self, name)) is not str or not getattr(self, name).strip():
                raise ValueError(f"{name} must be a nonempty string")
        for name in (
            "motion_position_threshold_m", "tau_s", "stability_duration_s",
            "position_tolerance_m", "rotation_tolerance_rad", "max_gap_s", "minimum_lift_m",
        ):
            value = getattr(self, name)
            if type(value) not in (float, int) or not math.isfinite(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative")
        if self.motion_position_threshold_m <= 0 or self.max_gap_s <= 0:
            raise ValueError("motion_position_threshold_m and max_gap_s must be positive")


def _mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _unit(q):
    n = math.hypot(*q)
    return None if not math.isfinite(n) or n < 1e-12 else tuple(x / n for x in q)


def _rotate(q, v):
    return _mul(_mul(q, (*v, 0.0)), (-q[0], -q[1], -q[2], q[3]))[:3]


def _relative(gripper: PoseFact, obj: PoseFact):
    qg, qo = _unit(gripper.quat_xyzw), _unit(obj.quat_xyzw)
    if qg is None or qo is None:
        return None
    inv = (-qg[0], -qg[1], -qg[2], qg[3])
    delta = tuple(a - b for a, b in zip(obj.xyz_m, gripper.xyz_m, strict=True))
    return _rotate(inv, delta), _unit(_mul(inv, qo))


def _rotation_distance(a, b):
    dot = min(1.0, abs(sum(x * y for x, y in zip(a, b, strict=True))))
    return 2.0 * math.acos(dot)


class StableGripperTransport:
    """Confirm a carton transported rigidly inside a partially closed jaw."""

    def __init__(self, rule):
        self.rule = rule
        self.reference = None
        self.previous_time = None

    def update(self, snapshot, detector, jaw):
        cfg = detector.config
        obj = detector._pose(snapshot, cfg.object_entity_id, None)
        hand = detector._pose(snapshot, cfg.gripper_entity_id, cfg.gripper_link_id)
        relative = _relative(hand, obj) if obj is not None and hand is not None else None
        now = snapshot.evidence.sim_time_s
        rule = self.rule
        if (relative is None or not jaw['available'] or not jaw['closed']
                or jaw['position_m'] is None or jaw['close_position_m'] is None):
            self.reference = None
            return None
        opening = jaw['open_position_m']
        closing = jaw['close_position_m']
        width = abs(closing-opening)
        clamped = (jaw['position_m']-opening)/(closing-opening)
        tcp_distance = math.dist(relative[0],rule['tcp_from_owner_m'])
        if (not math.isfinite(tcp_distance) or tcp_distance > rule['tcp_radius_m']
                or not jaw['tolerance_m'] <= clamped*width <= width-jaw['tolerance_m']):
            self.reference = None
            return None
        if self.previous_time is not None and now-self.previous_time > cfg.max_gap_s+1e-9:
            self.reference = None
        self.previous_time = now
        if self.reference is not None:
            start, object_xyz, hand_xyz, previous = self.reference
            drift_m = math.dist(relative[0],previous[0])
            drift_rad = _rotation_distance(relative[1],previous[1])
            if drift_m > rule['max_drift_m'] or drift_rad > rule['max_drift_rad']:
                self.reference = None
        if self.reference is None:
            self.reference = now,obj.xyz_m,hand.xyz_m,relative
            return None
        distance = math.dist(object_xyz[:2],obj.xyz_m[:2])
        hand_distance = math.dist(hand_xyz[:2],hand.xyz_m[:2])
        if min(distance,hand_distance) < rule['horizontal_travel_m'] or now-start+1e-9 < cfg.stability_duration_s:
            return None
        return dict(state='passed', passed=True, evidence_mode='stable_clamped_transport',
                    transport_start_s=start, verify_elapsed_s=now-start, horizontal_travel_m=distance,
                    hand_horizontal_travel_m=hand_distance, relative_position_error_m=drift_m,
                    relative_rotation_error_rad=drift_rad, tcp_distance_m=tcp_distance,
                    jaw_position_m=jaw['position_m'], lift_m=detector.lift_m(obj),
                    minimum_lift_m=cfg.minimum_lift_m)


class GraspMotionDetector:
    """Observe object translation followed by stable relative pose."""

    def __init__(self, config: GraspMotionConfig, *, lift_only: bool = False, bottom_points=()):
        if type(lift_only) is not bool or (lift_only and config.minimum_lift_m <= 0):
            raise ValueError("lift-only grasp requires a positive lift threshold")
        self.lift_only = lift_only
        if bottom_points and (not lift_only or any(len(v) != 3 or not all(
                type(x) in (int, float) and math.isfinite(x) for x in v) for v in bottom_points)):
            raise ValueError("Bottom lift requires finite object-local collision hull points")
        self.bottom_points = tuple(tuple(p) for p in bottom_points)
        self.config = config
        self.state = "waiting_for_motion"
        self.previous_time = None
        self.initial_object_position = None
        self.initial_bottom_z = None
        self.motion_time = None
        self.t0 = None
        self.reference = None
        self.max_position_error_m = 0.0
        self.max_rotation_error_rad = 0.0
        self.last_result = {"state": self.state, "passed": False}

    @staticmethod
    def _pose(snapshot, entity_id, link_id):
        return next((p for p in snapshot.poses
                     if p.entity_id == entity_id and p.link_id == link_id
                     and p.frame_id in ("world", "frame.world")), None)

    def _result(self, **values):
        result = {"state": self.state, "passed": self.state == "passed", **values}
        self.last_result = result
        return result

    def _bottom_z(self, obj):
        q = _unit(obj.quat_xyzw)
        if q is None:
            return math.nan
        return obj.xyz_m[2] + min(_rotate(q, p)[2] for p in self.bottom_points)

    def observe_baseline(self, snapshot):
        if self.initial_object_position is None:
            obj = self._pose(snapshot, self.config.object_entity_id, None)
            if obj is not None and all(math.isfinite(x) for x in obj.xyz_m):
                self.initial_object_position = obj.xyz_m
                if self.bottom_points:
                    self.initial_bottom_z = self._bottom_z(obj)

    def lift_m(self, obj):
        if self.bottom_points:
            return self._bottom_z(obj) - self.initial_bottom_z
        return obj.xyz_m[2] - self.initial_object_position[2]

    def update(self, snapshot: EvaluationSnapshot):
        if self.state in ("passed", "failed"):
            return self.last_result
        now = snapshot.evidence.sim_time_s
        obj = self._pose(snapshot, self.config.object_entity_id, None)
        gripper = self._pose(snapshot, self.config.gripper_entity_id, self.config.gripper_link_id)
        if obj is None or (gripper is None and not self.bottom_points):
            if self.state in ("grace", "verifying"):
                self.state = "failed"
            self.previous_time = now
            return self._result(reason="required_pose_unavailable")
        object_pose_valid = all(math.isfinite(x) for x in (*obj.xyz_m, *obj.quat_xyzw))
        gripper_pose_valid = gripper is not None and all(
            math.isfinite(x) for x in (*gripper.xyz_m, *gripper.quat_xyzw))
        if not object_pose_valid or (not gripper_pose_valid and not self.bottom_points):
            if self.state in ("grace", "verifying"):
                self.state = "failed"
            self.previous_time = now
            return self._result(reason="nonfinite_pose")
        if self.previous_time is not None and now - self.previous_time > self.config.max_gap_s:
            self.state = "failed"
            self.previous_time = now
            return self._result(reason="sample_gap")
        self.previous_time = now
        self.observe_baseline(snapshot)
        displacement = math.dist(obj.xyz_m, self.initial_object_position)
        lift = self.lift_m(obj)
        if not math.isfinite(lift):
            self.state = "failed"
            return self._result(reason="invalid_quaternion")
        lift_evidence = (dict(initial_bottom_z_m=self.initial_bottom_z, bottom_z_m=self.initial_bottom_z + lift,
                              lift_reference="lowest_world_z_of_collision_hull") if self.bottom_points else {})
        if self.config.minimum_lift_m > 0 and lift < self.config.minimum_lift_m:
            # A push followed by a stationary object and hand is not a lift.
            # Nor can a brief bounce accumulate time toward a stable grasp.
            self.state = "waiting_for_lift"
            self.motion_time = self.t0 = self.reference = None
            self.max_position_error_m = self.max_rotation_error_rad = 0.0
            return self._result(displacement_m=displacement, lift_m=lift,
                                minimum_lift_m=self.config.minimum_lift_m,
                                reason="plate_bottom_lift_not_observed" if self.bottom_points else "sustained_lift_not_observed",
                                **lift_evidence)
        if self.lift_only:
            # Capture one pose for subsequent payload-navigation admission.
            # This does not wait for, or impose, relative-pose stability on pick.
            self.reference = _relative(gripper, obj) if gripper_pose_valid else None
            if self.reference is None and not self.bottom_points:
                self.state = "failed"
                return self._result(reason="invalid_quaternion", displacement_m=displacement)
            self.motion_time = self.t0 = now
            self.state = "passed"
            return self._result(displacement_m=displacement, lift_m=lift,
                                minimum_lift_m=self.config.minimum_lift_m,
                                completion_policy=BOTTOM_LIFT_POLICY if self.bottom_points else "lift_once/1",
                                stability_required=False, **lift_evidence)
        if self.state == "waiting_for_lift":
            self.state = "waiting_for_motion"
        if self.state == "waiting_for_motion" and displacement >= self.config.motion_position_threshold_m:
            self.state = "grace"
            self.motion_time = now
        if self.state == "grace" and now - self.motion_time + 1e-9 >= self.config.tau_s:
            self.reference = _relative(gripper, obj)
            if self.reference is None:
                self.state = "failed"
                return self._result(reason="invalid_quaternion", displacement_m=displacement)
            self.state = "verifying"
            self.t0 = now
        pos_error = rot_error = None
        elapsed = None
        if self.state in ("verifying", "passed"):
            current = _relative(gripper, obj)
            if current is None:
                self.state = "failed"
                return self._result(reason="invalid_quaternion", displacement_m=displacement)
            pos_error = math.dist(current[0], self.reference[0])
            rot_error = _rotation_distance(current[1], self.reference[1])
            self.max_position_error_m = max(self.max_position_error_m, pos_error)
            self.max_rotation_error_rad = max(self.max_rotation_error_rad, rot_error)
            elapsed = now - self.t0
            if (pos_error > self.config.position_tolerance_m
                    or rot_error > self.config.rotation_tolerance_rad):
                self.state = "failed"
            elif elapsed + 1e-9 >= self.config.stability_duration_s:
                self.state = "passed"
        return self._result(
            displacement_m=displacement,
            motion_time_s=self.motion_time,
            t0_s=self.t0,
            relative_position_error_m=pos_error,
            relative_rotation_error_rad=rot_error,
            max_relative_position_error_m=self.max_position_error_m,
            max_relative_rotation_error_rad=self.max_rotation_error_rad,
            verify_elapsed_s=elapsed,
            **({"lift_m": lift, "minimum_lift_m": self.config.minimum_lift_m}
               if self.config.minimum_lift_m > 0 else {}),
        )
