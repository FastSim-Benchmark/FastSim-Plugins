"""State-only boundary observations used by the existing Mission stage tracker.

No action IDs, reference-trajectory timestamps, controller results or future samples.
Regions are in the reference object's local frame (metres, after asset scaling).
"""

from __future__ import annotations

import math

from .config import _fields, _mapping, _number, _text
from .grasp_motion import GraspMotionConfig, GraspMotionDetector


class StateObservations:
    def __init__(self, program, document, links=()):
        self.program = program
        self.specs = _mapping(document, "observations")
        self.baselines = {}
        self.peaks = {}
        self.details = {}
        self.grasp_detectors = {}
        for key, raw in self.specs.items():
            s = _mapping(raw, key)
            kind = s.get("kind")
            if kind == "height_gain":
                _fields(s, {"kind", "entity_id", "threshold_m"}, set(), key)
                _text(s["entity_id"], key)
                _number(s["threshold_m"], key, nonnegative=True)
            elif kind == "relative_region":
                _fields(s, {"kind", "entity_id", "reference_entity_id", "bounds"}, set(), key)
                _text(s["entity_id"], key)
                _text(s["reference_entity_id"], key)
                b = s["bounds"]
                if not isinstance(b, (list, tuple)) or len(b) != 6:
                    raise ValueError(f"{key}: six local bounds required")
                for x in b:
                    _number(x, key)
                if any(b[i] > b[i + 3] for i in range(3)):
                    raise ValueError(f"{key}: reversed bounds")
            elif kind in ("joint_displacement", "joint_rebound"):
                _fields(s, {"kind", "metric", "threshold_m"}, set(), key)
                m = program.metrics.get(s["metric"])
                if m is None or m.kind != "joint_error" or m.unit != "m":
                    raise ValueError(f"{key}: requires a bound prismatic joint metric")
                _number(s["threshold_m"], key, nonnegative=True)
            elif kind == "grasp_motion":
                optional = {
                    "gripper_link", "gripper_link_id", "motion_position_threshold_m", "tau_s",
                    "stability_duration_s", "position_tolerance_m", "rotation_tolerance_deg", "max_gap_s",
                }
                _fields(s, {"kind", "object_entity_id", "gripper_entity_id"}, optional, key)
                _text(s["object_entity_id"], key)
                _text(s["gripper_entity_id"], key)
                if ("gripper_link" in s) == ("gripper_link_id" in s):
                    raise ValueError(f"{key}: provide exactly one of gripper_link or gripper_link_id")
                if "gripper_link" in s:
                    authored = _text(s["gripper_link"], key)
                    matches = [x for x in links if x.entity_id == s["gripper_entity_id"]
                               and (x.authored_name == authored or x.link_id == authored)]
                    if len(matches) != 1:
                        raise ValueError(f"{key}: gripper_link must resolve to exactly one catalog link")
                    link_id = matches[0].link_id
                else:
                    link_id = _text(s["gripper_link_id"], key)
                params = {
                    "object_entity_id": s["object_entity_id"],
                    "gripper_entity_id": s["gripper_entity_id"],
                    "gripper_link_id": link_id,
                }
                for name in ("motion_position_threshold_m", "tau_s", "stability_duration_s",
                             "position_tolerance_m", "max_gap_s"):
                    if name in s:
                        params[name] = _number(s[name], f"{key}.{name}", nonnegative=True)
                if "rotation_tolerance_deg" in s:
                    params["rotation_tolerance_rad"] = math.radians(
                        _number(s["rotation_tolerance_deg"], f"{key}.rotation_tolerance_deg", nonnegative=True)
                    )
                self.grasp_detectors[key] = GraspMotionDetector(GraspMotionConfig(**params))
            else:
                raise ValueError(f"{key}: unsupported observation {kind}")

    @staticmethod
    def pose(snapshot, entity):
        if entity not in snapshot.entities:
            return None
        p = next((p for p in snapshot.poses if p.entity_id == entity and p.link_id is None), None)
        if p is None or p.frame_id not in ("world", "frame.world"):
            return None
        if not all(math.isfinite(x) for x in (*p.xyz_m, *p.quat_xyzw)):
            return None
        if abs(math.hypot(*p.quat_xyzw) - 1) > 1e-4:
            return None
        return p

    @staticmethod
    def local_position(p, reference):
        # Inverse rotation by the current reference quaternion, xyzw.
        x, y, z, w = reference.quat_xyzw
        v = tuple(a - b for a, b in zip(p.xyz_m, reference.xyz_m, strict=True))
        u = (-x, -y, -z)

        def cross(a, b):
            return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])

        uv = cross(u, v)
        uuv = cross(u, uv)
        return tuple(v[i] + 2 * w * uv[i] + 2 * uuv[i] for i in range(3))

    def update(self, snapshot):
        values = {}
        self.details = {}
        for key, s in self.specs.items():
            kind = s["kind"]
            value = None
            passed = None
            if kind == "grasp_motion":
                result = self.grasp_detectors[key].update(snapshot)
                value = result
                passed = result["passed"]
            elif kind in ("height_gain", "relative_region"):
                p = self.pose(snapshot, s["entity_id"])
                if p is not None and kind == "height_gain":
                    baseline = self.baselines.setdefault(key, p.xyz_m[2])
                    value = p.xyz_m[2] - baseline
                    passed = value >= s["threshold_m"]
                elif p is not None:
                    ref = self.pose(snapshot, s["reference_entity_id"])
                    if ref is not None:
                        value = self.local_position(p, ref)
                        b = s["bounds"]
                        passed = all(b[i] <= value[i] <= b[i + 3] for i in range(3))
            else:
                spec = self.program.metrics[s["metric"]]
                j = next(
                    (
                        j
                        for j in snapshot.joints
                        if j.entity_id == spec.entity_id and j.joint_id == spec.joint_id and j.unit == "m"
                    ),
                    None,
                )
                if spec.entity_id in snapshot.entities and j is not None and math.isfinite(j.position):
                    baseline = self.baselines.setdefault(key, j.position)
                    displacement = abs(j.position - baseline)
                    peak = self.peaks[key] = max(self.peaks.get(key, 0), displacement)
                    value = displacement if kind == "joint_displacement" else peak - displacement
                    passed = value >= s["threshold_m"]
            values[key] = passed
            self.details[key] = {"value": value, "passed": passed}
        return values
