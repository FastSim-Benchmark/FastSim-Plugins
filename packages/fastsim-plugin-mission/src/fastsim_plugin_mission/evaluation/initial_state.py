"""Optional UniRoboSim initialization; never used by the read-only scoring plugin."""

from __future__ import annotations

import json
from contextlib import contextmanager
from pathlib import Path

from .artifacts import write_json


@contextmanager
def initialize_backend(path, *, static_entities=(), audit_path=None, render_quality=None):
    if path is None:
        yield
        return
    # Restore only once, during World construction and before policy observations.
    # Other backends can prepare their initial state in run_yaml instead.
    import numpy as np
    from unirobosim import ArrayValue, EntityPath, RenderArticulationState, RenderRigidBodyState, RenderStateFrame
    from unirobosim_isaaclab.provider import IsaacLabSession

    snapshot = json.loads(Path(path).read_text())
    if snapshot.get("particle_fluids") or snapshot.get("geometry_transforms") is not None:
        raise ValueError("Unsupported initial state sections")
    original = IsaacLabSession.build
    restored = set()

    def array(values):
        if values is None:
            return None
        value = np.asarray(values, dtype=float)
        if value.ndim != 1 or not np.isfinite(value).all():
            raise ValueError("Initial state requires finite SI vectors")
        return ArrayValue((1, len(values)), tuple(values), dtype="float64")

    def build(session, spec, *, build_input=None):
        world = original(session, spec, build_input=build_input)
        if id(world) in restored:
            return world
        if render_quality:
            world.configure_render_quality(**render_quality)

        def handle(name):
            return world.resolve(EntityPath("/" + name.replace(".", "/")))

        arts = []
        for item in snapshot.get("articulations", []):
            entity = handle(item["entity_id"])
            report = world.read_articulation(entity)
            if len(item["joint_names"]) != len(set(item["joint_names"])) or set(item["joint_names"]) != set(
                report.joint_names
            ):
                raise ValueError("Initial state joint coverage differs")
            indices = tuple(report.joint_names.index(name) for name in item["joint_names"])
            if item["joint_position_units"] != [report.joint_position_units[i] for i in indices]:
                raise ValueError("Initial state joint units differ")
            if item["joint_velocity_units"] != [{"m": "m/s", "rad": "rad/s"}[u] for u in item["joint_position_units"]]:
                raise ValueError("Initial velocity units differ")
            arts.append(
                RenderArticulationState(
                    entity,
                    array(item["joint_positions"]),
                    array(item["joint_velocities"]),
                    environment_indices=(0,),
                    degree_of_freedom_indices=indices,
                    root_positions_m=array(item.get("root_position_m")),
                    root_orientations_xyzw=array(item.get("root_orientation_xyzw")),
                    root_linear_velocities_m_s=array(item.get("root_linear_velocity_m_s")),
                    root_angular_velocities_rad_s=array(item.get("root_angular_velocity_rad_s")),
                )
            )
        rigids = []
        for item in snapshot.get("rigids", []):
            if item["entity_id"] in static_entities:
                if any(abs(v) > 1e-12 for key in ("linear_velocity_m_s", "angular_velocity_rad_s") for v in item[key]):
                    raise ValueError("Static initial object has nonzero velocity")
                continue
            rigids.append(
                RenderRigidBodyState(
                    handle(item["entity_id"]),
                    array(item["position_m"]),
                    array(item["orientation_xyzw"]),
                    array(item["linear_velocity_m_s"]),
                    array(item["angular_velocity_rad_s"]),
                    environment_indices=(0,),
                )
            )
        world.apply_render_state(RenderStateFrame(articulations=tuple(arts), rigid_bodies=tuple(rigids)))
        restored.add(id(world))
        if audit_path:
            write_json(
                audit_path,
                dict(
                    applications=1,
                    articulations=len(arts),
                    rigids=len(rigids),
                    source=str(path),
                    scope="initialization_only_before_policy_observation",
                ),
            )
        return world

    IsaacLabSession.build = build
    try:
        yield
    finally:
        IsaacLabSession.build = original
