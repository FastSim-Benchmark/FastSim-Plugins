"""Traceable solver inputs for a backend that explicitly disables collisions."""

from __future__ import annotations

import fcntl
import hashlib
import json
import os
import shutil
import tempfile
from pathlib import Path

import yaml

from ..artifacts import sha256, write_json

_SCHEMA = "fastsim-kinematics-only-solver-inputs/1"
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


def prepare_kinematics_only_solver_inputs(source, output, *, collision_check):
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
        changes = []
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
            for name in ("robot.yaml", "profiles.yaml"):
                (temporary / name).write_bytes(original[name])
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
