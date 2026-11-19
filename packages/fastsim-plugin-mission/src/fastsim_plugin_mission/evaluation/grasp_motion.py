"""Position-triggered grasp evidence for Mission evaluation.

Grasp succeeds only after the object moves from its initial root position,
waits through the configured transition, and maintains a stable gripper-relative
pose for the required interval. Lift-aware specifications additionally require
continuous world-Z elevation above the initial observed object root height.
Linear velocity is not a trigger or criterion. The explicit lift_once/1 opt-in
latches success on the first above-threshold lift without a stable-pose interval;
the default detector keeps its former transition and stability requirements.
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


class GraspMotionDetector:
    """Observe object translation followed by stable relative pose."""

    def __init__(self, config: GraspMotionConfig, *, lift_only: bool = False):
        if type(lift_only) is not bool or (lift_only and config.minimum_lift_m <= 0):
            raise ValueError("lift-only grasp requires a positive lift threshold")
        self.lift_only = lift_only
        self.config = config
        self.state = "waiting_for_motion"
        self.previous_time = None
        self.initial_object_position = None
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

    def update(self, snapshot: EvaluationSnapshot):
        if self.state in ("passed", "failed"):
            return self.last_result
        now = snapshot.evidence.sim_time_s
        obj = self._pose(snapshot, self.config.object_entity_id, None)
        gripper = self._pose(snapshot, self.config.gripper_entity_id, self.config.gripper_link_id)
        if obj is None or gripper is None:
            if self.state in ("grace", "verifying"):
                self.state = "failed"
            self.previous_time = now
            return self._result(reason="required_pose_unavailable")
        if not all(math.isfinite(x) for x in (*obj.xyz_m, *obj.quat_xyzw, *gripper.xyz_m, *gripper.quat_xyzw)):
            if self.state in ("grace", "verifying"):
                self.state = "failed"
            self.previous_time = now
            return self._result(reason="nonfinite_pose")
        if self.previous_time is not None and now - self.previous_time > self.config.max_gap_s:
            self.state = "failed"
            self.previous_time = now
            return self._result(reason="sample_gap")
        self.previous_time = now
        if self.initial_object_position is None:
            self.initial_object_position = obj.xyz_m
        displacement = math.dist(obj.xyz_m, self.initial_object_position)
        lift = obj.xyz_m[2] - self.initial_object_position[2]
        if self.config.minimum_lift_m > 0 and lift < self.config.minimum_lift_m:
            # A push followed by a stationary object and hand is not a lift.
            # Nor can a brief bounce accumulate time toward a stable grasp.
            self.state = "waiting_for_lift"
            self.motion_time = self.t0 = self.reference = None
            self.max_position_error_m = self.max_rotation_error_rad = 0.0
            return self._result(displacement_m=displacement, lift_m=lift,
                                minimum_lift_m=self.config.minimum_lift_m,
                                reason="sustained_lift_not_observed")
        if self.lift_only:
            # Capture one pose for subsequent payload-navigation admission.
            # This does not wait for, or impose, relative-pose stability on pick.
            self.reference = _relative(gripper, obj)
            if self.reference is None:
                self.state = "failed"
                return self._result(reason="invalid_quaternion", displacement_m=displacement)
            self.motion_time = self.t0 = now
            self.state = "passed"
            return self._result(displacement_m=displacement, lift_m=lift,
                                minimum_lift_m=self.config.minimum_lift_m,
                                completion_policy="lift_once/1", stability_required=False)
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
