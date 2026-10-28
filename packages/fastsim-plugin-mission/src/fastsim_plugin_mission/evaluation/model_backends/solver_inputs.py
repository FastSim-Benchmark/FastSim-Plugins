"""Traceable solver inputs for a backend that explicitly disables collisions."""

from __future__ import annotations

import fcntl
import hashlib
import json
import math
import os
import shutil
import tempfile
from pathlib import Path
from xml.etree import ElementTree as ET

import yaml

from ..artifacts import sha256, write_json

_SCHEMA = "fastsim-kinematics-only-solver-inputs/2"
_FILES = ("robot.yaml", "profiles.yaml", "solvers/curobo.yaml")
_KINEMATICS_ONLY = {
    "collision_link_names": [],
    "collision_spheres": {},
    "self_collision_ignore": {},
    "self_collision_buffer": {},
    "mesh_link_names": [],
    "load_meshes": False,
    "extra_links": {},
    "extra_collision_spheres": {},
}


def _complete_kinematic_profiles(original, required, urdf):
    """Fill a missing named chain from explicit caller joints and URDF topology.

    Acceleration/jerk are not URDF quantities: copy them only through an explicit
    ordered mapping to an existing equal-DOF profile. Existing profiles are
    authoritative and are never replaced by a derived profile.
    """
    robot = yaml.safe_load(original["robot.yaml"])
    document = yaml.safe_load(original["profiles.yaml"])
    if not isinstance(robot, dict) or not isinstance(robot.get("joints"), dict):
        raise ValueError("Profile derivation needs explicit robot.joints")
    if (not isinstance(document, dict) or document.get("schema") not in
            {"fastsim-solve-profiles/1", "fastsim-solve-profiles/2"}
            or not isinstance(document.get("profiles"), dict)):
        raise ValueError("Profile derivation needs an explicit solve-profile library")
    profiles = document["profiles"]
    if not (set(required) - set(profiles)):
        return original["profiles.yaml"], []
    root = ET.parse(urdf).getroot()
    joints = {item.get("name"): item for item in root.findall("joint")}
    by_child = {item.find("child").get("link"): item for item in joints.values()}
    known = set(robot["joints"])
    changes = []
    for name, declaration in required.items():
        if name in profiles:
            continue
        if (not isinstance(declaration, dict) or set(declaration) !=
                {"base_link", "ee", "active_joints", "limits_from_profile"}):
            raise ValueError("A derived profile needs explicit frames, active_joints and limits_from_profile")
        active = declaration["active_joints"]
        if (not isinstance(active, list) or not active or any(not isinstance(item, str) for item in active)
                or len(set(active)) != len(active) or not set(active) <= known):
            raise ValueError("Derived profile active_joints must be unique known robot joints")
        current, chain, seen = declaration["ee"], [], set()
        while current != declaration["base_link"]:
            if current in seen or current not in by_child:
                raise ValueError("Derived profile end effector does not descend from its base_link")
            seen.add(current)
            joint = by_child[current]
            chain.append(joint.get("name"))
            current = joint.find("parent").get("link")
        ordered = [joint for joint in reversed(chain) if joint in active]
        if ordered != active or any(joints[joint].get("type") == "fixed" for joint in active):
            raise ValueError("Derived profile active joint order must match the URDF chain")
        template_name = declaration["limits_from_profile"]
        template = profiles.get(template_name)
        if not isinstance(template, dict) or len(template.get("joints", [])) != len(active):
            raise ValueError("Derived profile limit source must have the same explicit joint count")
        source_joints = template["joints"]
        if any(joints.get(left) is None or joints[left].get("type") != joints[right].get("type")
               for left, right in zip(source_joints, active, strict=True)):
            raise ValueError("Derived profile limit mapping must preserve joint coordinate types")
        limits = {}
        for quantity in ("velocity", "acceleration", "jerk"):
            declared = template.get("limits", {}).get(quantity)
            if not isinstance(declared, dict) or set(declared) != set(source_joints):
                raise ValueError("Derived profile limit source must explicitly cover every active joint")
            limits[quantity] = {}
            for left, right in zip(source_joints, active, strict=True):
                value = declared[left]
                if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                    raise ValueError("Derived profile limits must be positive finite numbers")
                if quantity == "velocity":
                    native = joints[right].find("limit")
                    maximum = float(native.get("velocity", "nan")) if native is not None else float("nan")
                    if not math.isfinite(maximum) or maximum <= 0 or value > maximum:
                        raise ValueError("Derived profile velocity cannot exceed its URDF limit")
                limits[quantity][right] = value
        derived = dict(joints=list(active), base_link=declaration["base_link"], ee=declaration["ee"],
                       lock_joints=[joint for joint in robot["joints"] if joint not in active], limits=limits)
        profiles[name] = derived
        changes.append(dict(path="profiles." + name, operation="derive_missing_kinematic_profile",
                            authority="derived_runtime_projection_not_official_asset",
                            topology_source=dict(urdf_sha256=sha256(urdf), base_link=declaration["base_link"],
                                                 ee=declaration["ee"]),
                            limit_source_profile=template_name,
                            ordered_limit_mapping=[dict(source=left, derived=right)
                                                   for left, right in zip(source_joints, active, strict=True)],
                            derived_value=derived))
    return yaml.safe_dump(document, sort_keys=False).encode(), changes


def prepare_kinematics_only_solver_inputs(source, output, *, collision_check, required_profiles=None, urdf=None):
    """Derive reusable inputs without touching source YAMLs or the source URDF.

    The published RPL backend disables collision checking and retains only its
    selected arm's kinematics. Payload and mesh branches must therefore not add
    unused joints to that solver's native tree. This projection is inapplicable
    to collision-aware planning and refuses that use explicitly.
    """
    if collision_check is not False:
        raise ValueError("Kinematics-only solver inputs require collision_check=False")
    source, output = Path(source).resolve(), Path(output).resolve()
    original = {name: (source / name).read_bytes() for name in _FILES}
    files = [{"path": name, "sha256": hashlib.sha256(original[name]).hexdigest()} for name in _FILES]
    identity = {"schema": _SCHEMA, "collision_check": False, "source_files": files}
    if required_profiles is not None:
        if not isinstance(required_profiles, dict) or urdf is None:
            raise ValueError("Required kinematic profiles need a mapping and the selected URDF")
        urdf = Path(urdf).resolve()
        expected = yaml.safe_load(original["robot.yaml"]).get("urdf_sha256")
        if expected is not None and sha256(urdf) != expected:
            raise ValueError("Derived profile URDF SHA256 conflicts with the source robot")
        identity.update(required_profiles=required_profiles, urdf_sha256=sha256(urdf))
    digest = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()
    parent = output / "solver-inputs"
    parent.mkdir(parents=True, exist_ok=True)
    destination = parent / digest
    with (parent / (digest + ".lock")).open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if destination.exists():
            audit = json.loads((destination / "projection-audit.json").read_text())
            if any(audit.get(key) != value for key, value in identity.items()):
                raise ValueError("Cached kinematics-only solver input identity differs")
            for row in audit["derived_files"]:
                if sha256(destination / row["path"]) != row["sha256"]:
                    raise ValueError("Cached kinematics-only solver input SHA256 mismatch")
            return destination

        solver = yaml.safe_load(original["solvers/curobo.yaml"])
        if not isinstance(solver, dict) or solver.get("backend") != "curobo":
            raise ValueError("Kinematics-only projection requires a curobo solver YAML")
        profile_bytes, changes = (original["profiles.yaml"], []) if required_profiles is None else (
            _complete_kinematic_profiles(original, required_profiles, urdf))
        if "attachments" in solver:
            changes.append({"path": "attachments", "operation": "remove", "original_value": solver.pop("attachments")})
        kinematics = solver.setdefault("kinematics", {})
        if not isinstance(kinematics, dict):
            raise ValueError("Solver kinematics must be a mapping")
        for name, value in _KINEMATICS_ONLY.items():
            if name not in kinematics or kinematics[name] != value:
                change = {"path": "kinematics." + name, "operation": "set", "derived_value": value}
                if name in kinematics:
                    change["original_value"] = kinematics[name]
                changes.append(change)
            kinematics[name] = value

        temporary = Path(tempfile.mkdtemp(prefix=".preparing-", dir=parent))
        try:
            (temporary / "solvers").mkdir()
            (temporary / "robot.yaml").write_bytes(original["robot.yaml"])
            (temporary / "profiles.yaml").write_bytes(profile_bytes)
            (temporary / "solvers/curobo.yaml").write_text(yaml.safe_dump(solver, sort_keys=False))
            write_json(temporary / "projection-audit.json", dict(
                identity,
                source_directory=str(source),
                derived_directory=str(destination),
                source_identity_sha256=digest,
                reason="Explicit collision_check=False backend; omit unused collision, mesh and payload branches",
                transformations=changes,
                derived_files=[{"path": name, "sha256": sha256(temporary / name)} for name in _FILES],
                urdf_modified=False,
            ))
            os.replace(temporary, destination)
        finally:
            if temporary.exists():
                shutil.rmtree(temporary)
    return destination
