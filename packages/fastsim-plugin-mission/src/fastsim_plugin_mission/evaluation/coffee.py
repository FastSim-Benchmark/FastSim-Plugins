"""Physical coffee-button scoring and read-only cup-fluid lifecycle evidence.

The button alone earns the score. Particle growth only gates natural Run
completion; it never operates an emitter or substitutes source graph success.
"""

from __future__ import annotations

import hashlib
import math
from copy import deepcopy
from dataclasses import replace
from pathlib import Path

import numpy as np

from .models import EvaluationError, EvaluationReadError, FluidContainmentFact, PoseFact

BUTTON_ONLY = "physical_button_press"
FLUID_LIFECYCLE = "physical_press_then_positive_cup_growth_then_no_growth_plateau"

PARTICLE_SAMPLE_NOT_DUE = "particle_sample_not_at_scene_stamp"


def _digest(value):
    """Hash physical content independently of Core's native asset locations.

    Native library binding resolves each composed layer's ``asset://`` URI to
    a local path. Those locators are retained for provenance, while the pinned
    layer SHA identifies its bytes. Every geometry value, layer content hash
    and other provenance field remains protected by the canonical checksum.
    """
    from fastsim.plan import content_digest, freeze, thaw

    payload = thaw(freeze(value))
    provenance = payload.get("provenance")
    if provenance is not None:
        if type(provenance) is not dict:
            raise ValueError("Cup collision provenance must be a mapping")
        layers = provenance.get("composed_layers", [])
        if type(layers) is not list:
            raise ValueError("Cup composed layers must be a sequence")
        for layer in layers:
            if (type(layer) is not dict or type(layer.get("uri")) is not str
                    or not layer["uri"] or type(layer.get("sha256")) is not str
                    or len(layer["sha256"]) != 64
                    or any(c not in "0123456789abcdef" for c in layer["sha256"])):
                raise ValueError("Cup composed layers require a locator and SHA-256 content identity")
            del layer["uri"]
    return content_digest(payload)


def _positive(value, name):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError(name + " must be finite and positive")
    return float(value)


def validate_atom(atom):
    """Return a validated coffee atom; generic button defaults are untouched."""
    result = deepcopy(atom)
    if result.get("kind") != "coffee":
        raise ValueError("Expected a coffee atomic task")
    for key in ("entity_id", "joint_id", "object_entity_id", "fluid_entity_id"):
        if type(result.get(key)) is not str or not result[key].strip():
            raise ValueError("Coffee requires an explicit " + key)
    result["press_threshold_m"] = _positive(result.get("press_threshold_m", .0002), "press_threshold_m")
    result["press_direction"] = result.get("press_direction", 1)
    if type(result["press_direction"]) is not int or result["press_direction"] not in {-1, 1}:
        raise ValueError("press_direction must be an exact integer +1 or -1")
    if result.get("coffee_completion_policy", FLUID_LIFECYCLE) not in (BUTTON_ONLY, FLUID_LIFECYCLE):
        raise ValueError("Unsupported coffee completion policy")
    result["plateau_hold_s"] = _positive(result.get("plateau_hold_s", 1.), "plateau_hold_s")
    result["min_growth_particles"] = result.get("min_growth_particles", 1)
    if type(result["min_growth_particles"]) is not int or result["min_growth_particles"] < 1:
        raise ValueError("min_growth_particles must be a positive exact integer")
    validate_cup_region(result.get("cup_region"))
    if result["cup_region"]["entity_id"] != result["object_entity_id"]:
        raise ValueError("Coffee cup geometry must bind the declared physical cup")
    return result


def validate_cup_region(region):
    if not isinstance(region, dict) or region.get("schema") != "mission-cup-fluid-region/1":
        raise ValueError("Coffee requires source-derived cup collision geometry")
    payload = {k: v for k, v in region.items() if k != "geometry_sha256"}
    if region.get("geometry_sha256") != _digest(payload):
        raise ValueError("Cup region geometry checksum differs")
    rotation = np.asarray(region.get("local_to_region_rotation"), dtype=float)
    polygon = np.asarray(region.get("inner_polygon_xy_m"), dtype=float)
    grid = region.get("support_grid", {})
    floor = np.asarray([[np.nan if v is None else v for v in row]
                        for row in grid.get("values_z_m", [])], dtype=float)
    if (rotation.shape != (3, 3) or not np.isfinite(rotation).all()
            or not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-8)
            or not math.isclose(float(np.linalg.det(rotation)), 1., abs_tol=1e-8)
            or polygon.ndim != 2 or polygon.shape[1:] != (2,) or len(polygon) < 3
            or not np.isfinite(polygon).all() or floor.ndim != 2 or not floor.size
            or not np.isfinite(floor).any()):
        raise ValueError("Invalid compiled cup collision region")
    for name in ("origin_xy_m", "spacing_xy_m"):
        values = np.asarray(grid.get(name), dtype=float)
        if values.shape != (2,) or not np.isfinite(values).all():
            raise ValueError("Invalid cup collision support grid")
        if name == "spacing_xy_m" and np.any(values <= 0):
            raise ValueError("Cup support spacing must be positive")
    _positive(region.get("section_below_rim_m"), "section_below_rim_m")
    if type(region.get("rim_height_m")) not in (int, float) or not math.isfinite(region["rim_height_m"]):
        raise ValueError("Invalid cup collision rim")


def compile_cup_region(source, *, project, source_path, cup_entity_id, asset_library=None):
    """Derive an upward-open cup interior from its actual enabled collision mesh.

    Source initial orientation defines gravity, rather than assuming an object
    name, radius or a particular local up-axis. This reads semantic geometry
    only, through Core's normal resolver; it does not prepare simulation assets.
    """
    from fastsim.config import load_project
    from pxr import Usd

    from .artifacts import plain, sha256
    from .fruit import _rotation
    from .fruit_geometry import _collision_mesh_data, _logical_path, _section_polygon, _support_grid

    if not cup_entity_id.startswith("objects."):
        raise ValueError("Coffee container must be a source-declared object")
    definition = source["scenario"]["scene"]["objects"][cup_entity_id.removeprefix("objects.")]
    context = load_project(source_path, project_file=project)
    selected = context.registry.resolve(definition["use"], source.get("backend", "isaaclab"))
    variant = plain(selected.manifest.variants[selected.variant_name])
    resource = variant.get("resources", {}).get("model", {})
    if not resource.get("sha256"):
        raise ValueError("Cup collision geometry requires a SHA-pinned source model")
    owner = Path(selected.resource_source)
    if not owner.is_absolute():
        owner = Path(selected.manifest.source)
    model = context.resolver.resolve(resource["uri"], base_dir=owner.parent,
                                     expected_sha256=resource["sha256"])
    stage = Usd.Stage.Open(str(model.local_path))
    if stage is None:
        raise ValueError("Cannot read the source cup collision model")
    scale = np.asarray(definition.get("scale", [1., 1., 1.]), dtype=float)
    if scale.shape != (3,) or not np.isfinite(scale).all() or np.any(scale <= 0):
        raise ValueError("Cup Run scale must contain three positive finite values")
    points, triangles, meshes, _parts = _collision_mesh_data(stage, scale)
    if any(m["collision_approximation"] not in (None, "none", "sdf") for m in meshes):
        raise ValueError("Cup interior requires triangle or SDF collision; convex hull closes the cavity")
    rotation = _rotation(definition.get("pose", {}).get("quat_xyzw", [0., 0., 0., 1.]))
    points, triangles = points @ rotation.T, triangles @ rotation.T
    height, below = float(points[:, 2].max()), .0025
    # A source cup may start slightly tilted. A horizontal section immediately
    # below its highest rim vertex can still lie above the opposite rim, so it
    # is open. Find the highest real closed cavity section at the existing grid
    # resolution; never replace collision evidence with a guessed cylinder.
    last_error = None
    section_height = height-below
    minimum = float(points[:, 2].min())+below
    for depth in range(min(4096, max(1, int((section_height-minimum)/below)+1))):
        selected_height = section_height-depth*below
        try:
            polygon, section = _section_polygon(triangles, selected_height)
            below = height-selected_height
            section['rim_section_search'] = 'highest_closed_gravity_aligned_collision_section'
            section['rim_section_search_step_m'] = .0025
            break
        except ValueError as error:
            last_error = error
    else:
        raise ValueError('Cup collision geometry has no closed supported interior section') from last_error
    layers = [dict(uri=_logical_path(layer.realPath, asset_library), sha256=sha256(layer.realPath))
              for layer in sorted(stage.GetUsedLayers(), key=lambda x: x.identifier) if layer.realPath]
    region = dict(
        schema="mission-cup-fluid-region/1", entity_id=cup_entity_id,
        local_to_region_rotation=rotation.tolist(), inner_polygon_xy_m=polygon.tolist(),
        rim_height_m=height-below, section_below_rim_m=below,
        support_grid=_support_grid(triangles, polygon, spacing=.0025),
        provenance=dict(component_reference=definition["use"], manifest_sha256=selected.manifest.digest,
                        model_sha256=resource["sha256"], composed_layers=layers, collision_meshes=meshes,
                        run_scale=scale.tolist(), source_initial_quat_xyzw=definition.get("pose", {}).get("quat_xyzw"),
                        coordinate_frame="source_initial_gravity_aligned_cup_local",
                        algorithm="collision inner rim section and highest real collision support surface; "
                                  "particle centres inside cup, nearest 2.5mm support-grid samples; "
                                  "not a visual bounding box or a measured millilitre volume",
                        **section),
    )
    region["geometry_sha256"] = _digest(region)
    validate_cup_region(region)
    return region


class CupParticleCounter:
    def __init__(self, region):
        validate_cup_region(region)
        self.region = region
        self.rotation = np.asarray(region["local_to_region_rotation"], dtype=float)
        self.polygon = np.asarray(region["inner_polygon_xy_m"], dtype=float)
        grid = region["support_grid"]
        self.origin = np.asarray(grid["origin_xy_m"], dtype=float)
        self.spacing = np.asarray(grid["spacing_xy_m"], dtype=float)
        self.floor = np.asarray([[np.nan if x is None else x for x in row]
                                 for row in grid["values_z_m"]], dtype=float)

    def count(self, positions, pose):
        from .fruit import _inside, _rotation

        points = np.asarray(positions, dtype=float)
        if points.ndim != 2 or points.shape[1:] != (3,) or not np.isfinite(points).all():
            raise ValueError("Cup particle positions must be finite world XYZ values")
        local = (points-np.asarray(pose.xyz_m)) @ _rotation(pose.quat_xyzw) @ self.rotation.T
        indexes = np.rint((local[:, :2]-self.origin)/self.spacing).astype(np.int64)
        valid = ((indexes[:, 0] >= 0) & (indexes[:, 0] < self.floor.shape[1])
                 & (indexes[:, 1] >= 0) & (indexes[:, 1] < self.floor.shape[0]))
        valid &= _inside(local[:, :2], self.polygon)
        rows = np.flatnonzero(valid)
        heights = self.floor[indexes[rows, 1], indexes[rows, 0]]
        inside = (np.isfinite(heights) & (local[rows, 2] >= heights)
                  & (local[rows, 2] <= self.region["rim_height_m"]))
        return int(np.count_nonzero(inside))


class CoffeeSnapshotSource:
    """Join public SceneQuery with the existing read-only render-state stream.

    The independent subscription does not claim ordered Record ownership or
    alter a Record stream. Every used particle buffer and cup pose comes from
    one public capture frame whose stamp must also match the scene snapshot.
    Non-capture ticks retain SceneQuery joint evidence without inventing a
    liquid count; this preserves brief real button presses at the native rate.
    """

    def __init__(self, source, render_capture, atoms, *, rate_hz=10.):
        self.source = source
        self.bindings = {}
        for raw in atoms:
            if raw.get("kind") != "coffee":
                continue
            atom = validate_atom(raw)
            identity = atom["fluid_entity_id"], atom["object_entity_id"]
            previous = self.bindings.get(identity)
            if previous and previous.region["geometry_sha256"] != atom["cup_region"]["geometry_sha256"]:
                raise ValueError("One physical cup/fluid cannot have conflicting collision regions")
            self.bindings[identity] = CupParticleCounter(atom["cup_region"])
        self.frames = {}
        self.closed = False
        self.subscription = render_capture.subscribe(capacity=64, rate_hz=rate_hz)

    def close(self):
        if not self.closed:
            self.closed = True
            self.subscription.close()

    def _drain(self):
        for _ in range(128):
            try:
                frame = self.subscription.get(timeout=0.)
            except TimeoutError:
                break
            self.frames[(frame.run_id, frame.generation, frame.sim_tick)] = frame
        # Bounded cache, in arrival order, including a frame that raced ahead
        # of the scene publication. No stale frame is relabelled as current.
        while len(self.frames) > 64:
            self.frames.pop(next(iter(self.frames)))

    async def snapshot(self):
        if self.closed:
            raise EvaluationReadError(EvaluationError("COFFEE_CAPTURE_CLOSED", "coffee capture is closed"))
        self._drain()
        snapshot = await self.source.snapshot()
        facts = []
        stamp = snapshot.evidence
        frame = self.frames.get((stamp.run_id, stamp.generation, stamp.sim_tick))
        for (fluid, container), counter in self.bindings.items():
            geometry_sha = counter.region["geometry_sha256"]
            if frame is None:
                facts.append(FluidContainmentFact(fluid, container, geometry_sha, error=PARTICLE_SAMPLE_NOT_DUE))
                continue
            try:
                scene_pose = next((p for p in snapshot.poses if p.entity_id == container and p.link_id is None
                                   and p.frame_id in {"world", "frame.world"}), None)
                rigid = next((x for x in frame.rigids if x.entity_id == container), None)
                if rigid is None or scene_pose is None:
                    raise ValueError("cup_pose_unavailable")
                reading = next((x for x in frame.particle_fluids if x.entity_id == fluid), None)
                if reading is None:
                    raise ValueError("fluid_particle_buffer_unavailable")
                if (not math.isfinite(frame.sim_time_s)
                        or abs(frame.sim_time_s-stamp.sim_time_s) > 1e-9):
                    raise ValueError("particle_and_cup_pose_stamp_mismatch")
                if (not np.allclose(scene_pose.xyz_m, rigid.position_m, rtol=0., atol=1e-6)
                        or abs(float(np.dot(scene_pose.quat_xyzw, rigid.orientation_xyzw))) < 1.-1e-6):
                    raise ValueError("capture_and_scene_cup_pose_mismatch")
                pose = PoseFact(container, None, "world", tuple(rigid.position_m), tuple(rigid.orientation_xyzw),
                                tuple(rigid.linear_velocity_m_s))
                positions = np.frombuffer(reading.positions_f32le, dtype="<f4").reshape(reading.particle_count, 3)
                if positions.shape != (reading.particle_count, 3):
                    raise ValueError("particle_buffer_shape_invalid")
                count = counter.count(positions, pose)
                facts.append(FluidContainmentFact(fluid, container, geometry_sha,
                             reading.particle_count, count,
                             hashlib.sha256(reading.positions_f32le).hexdigest()))
            except Exception as error:
                # Joint scoring remains available, but an unobserved or mixed-
                # stamp liquid count can never release the completion gate.
                facts.append(FluidContainmentFact(fluid, container, geometry_sha,
                             error=type(error).__name__ + ":" + str(error)))
        return replace(snapshot, fluid_containments=tuple(facts))


class CoffeeDetector:
    def __init__(self, atom, catalog):
        self.atom = validate_atom(atom)
        joints = [j for art in catalog.articulations if art.entity_id == atom["entity_id"]
                  for j in art.joints if atom["joint_id"] in (j.joint_id, j.authored_name)]
        if len(joints) != 1 or joints[0].joint_type != "prismatic" or joints[0].position_unit != "m":
            raise ValueError("Coffee button requires a unique physical prismatic joint")
        self.completion_policy = self.atom.get("coffee_completion_policy", FLUID_LIFECYCLE)
        self.joint_id = joints[0].joint_id
        self.baseline = None
        self.peak = 0.
        self.pressed_at = None
        self.previous_count = None
        self.count_at_press = None
        self.max_count = None
        self.growth_seen = False
        self.last_growth = None
        self.previous_time = None
        self.last_fluid_time = None
        self.fluid_interrupted = False
        self.last_result = dict(passed=False, completion_ready=False, reason="awaiting_physical_button_press")

    def update(self, snapshot):
        now = snapshot.evidence.sim_time_s
        value = next((j.position for j in snapshot.joints if j.entity_id == self.atom["entity_id"]
                      and j.joint_id == self.joint_id and j.unit == "m"), None)
        button_valid = value is not None and math.isfinite(value)
        if button_valid:
            if self.baseline is None:
                self.baseline = value
            self.peak = max(self.peak, (value-self.baseline)*self.atom["press_direction"])
            if self.pressed_at is None and self.peak >= self.atom["press_threshold_m"]:
                self.pressed_at = now
                self.count_at_press = self.previous_count
        if self.completion_policy == BUTTON_ONLY:
            passed = self.pressed_at is not None
            self.last_result = dict(
                passed=passed, button_evidence_valid=button_valid,
                reason=None if passed else "awaiting_physical_button_press" if button_valid else "button_joint_unavailable",
                joint_id=self.joint_id, joint_position_m=value, baseline_m=self.baseline,
                peak_displacement_m=self.peak, press_threshold_m=self.atom["press_threshold_m"],
                press_direction=self.atom["press_direction"], pressed_at_sim_time_s=self.pressed_at,
                rebound_required=False, completion_ready=passed, completion_gate=BUTTON_ONLY,
            )
            return self.last_result
        fact = next((f for f in snapshot.fluid_containments
                     if (f.fluid_entity_id, f.container_entity_id)
                     == (self.atom["fluid_entity_id"], self.atom["object_entity_id"])), None)
        fluid_error = "cup_particle_count_unavailable" if fact is None else fact.error
        if fact is not None and fact.geometry_sha256 != self.atom["cup_region"]["geometry_sha256"]:
            fluid_error = "cup_region_geometry_mismatch"
        count = None if fluid_error else fact.contained_particles
        if count is not None:
            if self.fluid_interrupted or (self.last_fluid_time is not None
                                          and now-self.last_fluid_time > .25+1e-9):
                self.last_growth = now if self.growth_seen else None
            self.fluid_interrupted = False
            self.last_fluid_time = now
            if self.pressed_at is not None:
                if self.count_at_press is None:
                    self.count_at_press = count
                if count-self.count_at_press >= self.atom["min_growth_particles"]:
                    self.growth_seen = True
                if (self.previous_count is not None and count > self.previous_count
                        and self.growth_seen):
                    self.last_growth = now
                self.max_count = count if self.max_count is None else max(self.max_count, count)
            self.previous_count = count
        elif fluid_error != PARTICLE_SAMPLE_NOT_DUE:
            # An observation gap must not be counted as a stable plateau.
            self.last_growth = now if self.growth_seen else None
            self.fluid_interrupted = True
        elapsed = 0. if self.last_growth is None else max(0., now-self.last_growth)
        ready = (self.pressed_at is not None and self.growth_seen and count is not None and count > 0
                 and self.last_growth is not None and elapsed+1e-9 >= self.atom["plateau_hold_s"])
        self.previous_time = now
        passed = self.pressed_at is not None
        self.last_result = dict(
            passed=passed, button_evidence_valid=button_valid,
            reason=None if passed else "awaiting_physical_button_press" if button_valid else "button_joint_unavailable",
            joint_id=self.joint_id, joint_position_m=value, baseline_m=self.baseline,
            peak_displacement_m=self.peak, press_threshold_m=self.atom["press_threshold_m"],
            press_direction=self.atom["press_direction"],
            pressed_at_sim_time_s=self.pressed_at, rebound_required=False,
            contained_particles=count, count_at_press=self.count_at_press, max_contained_particles=self.max_count,
            last_observed_contained_particles=self.previous_count,
            last_observed_fluid_sim_time_s=self.last_fluid_time,
            actual_growth_observed=self.growth_seen, last_growth_sim_time_s=self.last_growth,
            no_growth_elapsed_s=elapsed, plateau_hold_s=self.atom["plateau_hold_s"],
            completion_ready=bool(ready), fluid_evidence_error=fluid_error,
            geometry_sha256=self.atom["cup_region"]["geometry_sha256"],
            fluid_evidence=(dict(particle_count=fact.particle_count, positions_sha256=fact.positions_sha256,
                                 positions_encoding="f32le-xyz", source="render.state.capture")
                            if fact is not None and not fluid_error else None),
            completion_gate=FLUID_LIFECYCLE,
        )
        return self.last_result
