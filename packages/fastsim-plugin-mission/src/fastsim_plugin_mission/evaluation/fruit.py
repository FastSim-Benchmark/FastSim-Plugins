"""Named fruit containment task over current physical poses and source collision geometry."""

from __future__ import annotations

import base64
import hashlib
import json
import math
import re
import zlib
from collections import Counter
from urllib.parse import urlparse

import numpy as np

from .completion_policy import FRUIT_CURRENT_SUCCESS
from .time_budget import MAX_SIM_DURATION_S

FRUIT_EQUAL_SHARE = "equal_share_100/1"
FRUIT_DYNAMIC_PARSER = "fruit_plate_containment/3"


def source_fruit_entities(source, plate_entity_id):
    """The named fruit task declares its targets in the source object table."""
    objects = source.get("scenario", {}).get("scene", {}).get("objects")
    if not isinstance(objects, dict) or not objects or any(not isinstance(name, str) or not name for name in objects):
        raise ValueError("Fruit evaluation requires the source scene object declarations")
    entities = {"objects." + name for name in objects}
    if plate_entity_id not in entities:
        raise ValueError("Fruit plate geometry is not bound to a source object")
    fruits = entities - {plate_entity_id}
    if not fruits:
        raise ValueError("Fruit evaluation requires at least one source fruit and one plate")
    return sorted(fruits)


def validate_score_contract(spec):
    """Validate dynamic equal shares; legacy frozen specs keep four times 25."""
    atoms = spec["atoms"]
    if (not atoms or any(a.get("kind") != "containment" for a in atoms)
            or spec.get("aggregation", {}).get("max_score") != 100):
        raise ValueError("Fruit containment requires declared physical contributions totaling 100")
    if spec.get("parser") != FRUIT_DYNAMIC_PARSER:
        if (spec.get("fruit_score_contract") is not None or len(atoms) != 4
                or any(a.get("max_score") != 25 for a in atoms)):
            raise ValueError("Historical fruit specifications require four 25-point atoms")
        return None
    contract = spec.get("fruit_score_contract", {})
    count = len(atoms)
    entities = [a.get("object_entity_id") for a in atoms]
    plate = contract.get("plate_entity_id")
    if (contract.get("schema") != "fruit-equal-share-score/1" or contract.get("policy") != FRUIT_EQUAL_SHARE
            or type(contract.get("fruit_count")) is not int or contract["fruit_count"] != count
            or contract.get("total_score") != 100 or contract.get("points_per_fruit") != 100. / count
            or contract.get("display_decimals") != 1 or not plate
            or any(not isinstance(entity, str) or not entity for entity in entities)
            or len(set(entities)) != count or plate in entities
            or contract.get("source_entities") != sorted(entities)
            or any(a.get("plate_entity_id") != plate or a.get("max_score") != 100. / count
                   or a.get("score_fraction") != dict(numerator=100, denominator=count) for a in atoms)):
        raise ValueError("Invalid source-bound equal-share fruit score contract")
    return contract


def _pack_geometry(geometry):
    """Keep one lossless geometry value outside the compiler's scalar-node tree."""
    values = dict(plate=geometry["plate"], fruits=geometry["fruits"])
    raw = json.dumps(values, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8")
    return dict(
        schema="fruit-shared-collision-geometry/1", encoding="json+zlib+base64",
        decoded_sha256=hashlib.sha256(raw).hexdigest(), decoded_bytes=len(raw),
        payload=base64.b64encode(zlib.compress(raw, level=9)).decode("ascii"),
        geometry_sha256=geometry.get("geometry_sha256"),
        provenance=dict(plate=values["plate"].get("provenance"), fruits={
            entity: fruit.get("provenance") for entity, fruit in values["fruits"].items()}),
    )


def hydrate_shared_geometry(shared):
    """Decode Fruit-only portable geometry; reject corrupt or oversized payloads."""
    if not shared or shared.get("schema") != "fruit-shared-collision-geometry/1":
        raise ValueError("invalid shared fruit collision geometry schema")
    if shared.get("encoding") != "json+zlib+base64":
        raise ValueError("unsupported shared fruit collision geometry encoding")
    try:
        expected_bytes = shared["decoded_bytes"]
        if type(expected_bytes) is not int or not 0 < expected_bytes <= 64 * 1024 * 1024:
            raise ValueError("invalid shared fruit collision geometry size")
        compressed = base64.b64decode(shared["payload"], validate=True)
        decoder = zlib.decompressobj()
        raw = decoder.decompress(compressed, expected_bytes + 1)
        if (len(raw) != expected_bytes or not decoder.eof or decoder.unused_data
                or decoder.unconsumed_tail or hashlib.sha256(raw).hexdigest() != shared["decoded_sha256"]):
            raise ValueError("shared fruit collision geometry checksum or size mismatch")
        values = json.loads(raw)
        if not isinstance(values, dict) or set(values) != {"plate", "fruits"}:
            raise ValueError("invalid shared fruit collision geometry table")
    except (KeyError, TypeError, zlib.error, UnicodeError) as error:
        raise ValueError("invalid shared fruit collision geometry payload") from error
    return dict(schema=shared["schema"], **values)


def source_identity(source, source_uri=None):
    name = source.get("name")
    named = isinstance(name, str) and bool(re.match(r"^fruit(?:$|[-_/])", name))
    segments = set(urlparse(source_uri or "").path.split("/"))
    other_tasks = {"flip_box", "move_box", "cosmetics"}
    other_name = isinstance(name, str) and any(re.match(r"^" + task + r"(?:$|[-_/])", name)
                                              for task in other_tasks)
    if (named and other_tasks.intersection(segments)) or ("fruit" in segments and other_name):
        raise ValueError("fruit source URI and authored Run name identify different tasks")
    if named:
        return dict(field="name", value=name)
    return dict(field="source_uri", value=source_uri) if "fruit" in segments else None


def compile_fruit_spec(source, *, sample_id, duration_s, identity, geometry_inputs):
    if not geometry_inputs or not isinstance(geometry_inputs.get("fruits"), dict):
        raise ValueError("fruit containment requires source-declared collision geometry from the native Core project")
    plate = geometry_inputs["plate"]
    fruits = geometry_inputs["fruits"]
    declared = source_fruit_entities(source, plate["entity_id"])
    if set(fruits) != set(declared):
        raise ValueError("Fruit collision geometry must match every source-declared fruit exactly")
    count = len(declared)
    contract = dict(schema="fruit-equal-share-score/1", policy=FRUIT_EQUAL_SHARE, fruit_count=count,
                    total_score=100., points_per_fruit=100. / count, display_decimals=1,
                    source_entities=declared, plate_entity_id=plate["entity_id"])
    atoms = [dict(
        id="fruit." + entity.removeprefix("objects.") + ".in_plate", kind="containment",
        label=entity.removeprefix("objects.") + " · 在盘中", object_entity_id=entity,
        plate_entity_id=plate["entity_id"], max_score=100. / count, source_nodes=[],
        score_fraction=dict(numerator=100, denominator=count),
        source_pointer="scenario.scene.objects." + entity.removeprefix("objects."),
        geometry_ref=dict(plate="plate", fruit=entity),
        rule=dict(boundary_margin_m=.002, support_gap_min_m=-.005, support_gap_max_m=.010,
                  support_exit_gap_min_m=-.010, support_exit_gap_max_m=.012,
                  support_policy="plate_connected_collision_surfaces/1",
                  interfruit_gap_min_m=-.010, interfruit_gap_max_m=.003,
                  hold_s=.75, max_gap_s=.25),
    ) for entity in sorted(fruits)]
    nodes = [dict(
        node_id=key, action_type=node["action"]["type"], source_pointer="scenario.behavior.task." + key,
        disposition="replaced_by_named_physical_rule", atomic_ids=[],
        reason="named fruit rule scores current plate containment; production actions are not separate atoms",
    ) for key, node in source.get("scenario", {}).get("behavior", {}).get("task", {}).items()
        if isinstance(node, dict) and node.get("kind") == "action"]
    return dict(
        schema="atomic-task-evaluation/1", parser=FRUIT_DYNAMIC_PARSER, sample_id=sample_id,
        atoms=atoms, atomic_task_count=count, source_graph_node_count=len(nodes), provenance={},
        fruit_score_contract=contract,
        shared_geometry=_pack_geometry(geometry_inputs),
        source_action_audit=dict(
            schema="fruit-source-routing/1", identity=identity, nodes=nodes,
            source_action_node_count=len(nodes), atomic_task_count=count, task_kind_counts={"containment": count},
            source_action_type_counts=dict(Counter(node["action_type"] for node in nodes)),
            silently_omitted_nodes=[], runtime_llm_required=False,
            object_bindings=[dict(entity_id=a["object_entity_id"], source_pointer=a["source_pointer"]) for a in atoms],
            policy="current physical containment replaces action-library decomposition; no permanent score latch",
        ),
        expected_duration_s=float(duration_s), max_sim_duration_s=MAX_SIM_DURATION_S,
        evaluation_deadline_s=min(float(duration_s), MAX_SIM_DURATION_S),
        aggregation=dict(
            score="sum", max_score=100., success=FRUIT_CURRENT_SUCCESS,
            atomic_completion="current_physical_state",
            controller_failure="preserve_current_containment_and_settle_other_atoms_as_failed",
            simulation_time_limit="preserve_current_containment_and_settle_other_atoms_as_failed",
        ),
    )


def _rotation(q):
    q = np.asarray(q, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or abs(np.linalg.norm(q) - 1) > 1e-4:
        raise ValueError("invalid physical unit quaternion")
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def _hull(points):
    points = sorted(set(map(tuple, points)))
    if len(points) < 3:
        raise ValueError("fruit projection has no area")
    def cross(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    lower, upper = [], []
    for point in points:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    for point in reversed(points):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return np.asarray(lower[:-1]+upper[:-1], dtype=float)


def _point_distances(points, polygon):
    start, end = polygon, np.roll(polygon, -1, axis=0)
    delta = end-start
    relative = points[:, None, :]-start[None, :, :]
    fraction = np.clip(np.sum(relative*delta, axis=2)/np.sum(delta*delta, axis=1), 0, 1)
    return np.linalg.norm(relative-fraction[:, :, None]*delta, axis=2)


def _inside(points, polygon):
    a, b = polygon, np.roll(polygon, -1, axis=0)
    x, y = points[:, 0, None], points[:, 1, None]
    crossing = ((a[:, 1] > y) != (b[:, 1] > y))
    denominator = b[:, 1]-a[:, 1]
    boundary_x = (b[:, 0]-a[:, 0])*(y-a[:, 1])/np.where(abs(denominator) > 1e-15, denominator, 1)+a[:, 0]
    return np.sum(crossing & (x < boundary_x), axis=1) % 2 == 1


def _projection_clearance(points, polygon):
    hull = _hull(points)
    a, b = hull[:, None, :], np.roll(hull, -1, axis=0)[:, None, :]
    c, d = polygon[None, :, :], np.roll(polygon, -1, axis=0)[None, :, :]
    def cross(u, v):
        return u[..., 0]*v[..., 1]-u[..., 1]*v[..., 0]
    crossed = np.any((cross(b-a, c-a)*cross(b-a, d-a) < -1e-18)
                     & (cross(d-c, a-c)*cross(d-c, b-c) < -1e-18))
    distance = float(min(_point_distances(hull, polygon).min(), _point_distances(polygon, hull).min()))
    return -distance if crossed or not _inside(hull, polygon).all() else distance


def _surface_intervals(triangles, xy):
    """Vertical lower/upper intersections of the actual independent part mesh."""
    bottom, top = np.full(len(xy), np.inf), np.full(len(xy), -np.inf)
    for triangle in triangles:
        a, b, c = triangle
        u, v = b[:2]-a[:2], c[:2]-a[:2]
        denominator = u[0]*v[1]-u[1]*v[0]
        if abs(denominator) < 1e-14:
            continue
        selected = np.flatnonzero(np.all(xy >= triangle[:, :2].min(0)-1e-10, axis=1)
                                  & np.all(xy <= triangle[:, :2].max(0)+1e-10, axis=1))
        delta = xy[selected]-a[:2]
        s = (delta[:, 0]*v[1]-delta[:, 1]*v[0])/denominator
        t = (u[0]*delta[:, 1]-u[1]*delta[:, 0])/denominator
        inside = (s >= -1e-9) & (t >= -1e-9) & (s+t <= 1+1e-9)
        indexes = selected[inside]
        z = a[2]+s[inside]*(b[2]-a[2])+t[inside]*(c[2]-a[2])
        bottom[indexes] = np.minimum(bottom[indexes], z)
        top[indexes] = np.maximum(top[indexes], z)
    return bottom, top


def _projected_edges(vertices, faces):
    pairs = np.concatenate((faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]))
    pairs = np.unique(np.sort(pairs, axis=1), axis=0)
    return vertices[pairs, :2]


def _surface_candidates(upper, lower):
    """Vertices of the two projected surface arrangements, without a grid.

    The vertical surface difference is affine between these vertices, so
    this preserves small contact patches and the empty bend between parts.
    """
    a, b = upper["vertices"], lower["vertices"]
    lo = np.maximum(a[:, :2].min(0), b[:, :2].min(0))
    hi = np.minimum(a[:, :2].max(0), b[:, :2].max(0))
    if np.any(hi-lo <= 1e-9):
        return np.empty((0, 2))
    seeds = np.concatenate((a[:, :2], b[:, :2]))
    seeds = seeds[np.all(seeds >= lo-1e-10, axis=1) & np.all(seeds <= hi+1e-10, axis=1)]
    ae = _projected_edges(a, upper["faces"])
    be = _projected_edges(b, lower["faces"])
    p, r = ae[:, 0, None, :], (ae[:, 1]-ae[:, 0])[:, None, :]
    q, s = be[None, :, 0, :], (be[:, 1]-be[:, 0])[None, :, :]
    cross = lambda x, y: x[..., 0]*y[..., 1]-x[..., 1]*y[..., 0]
    denominator = cross(r, s)
    usable = abs(denominator) > 1e-14
    divisor = np.where(usable, denominator, 1.)
    t, u = cross(q-p, s)/divisor, cross(q-p, r)/divisor
    hits = usable & (t >= -1e-9) & (t <= 1+1e-9) & (u >= -1e-9) & (u <= 1+1e-9)
    i, j = np.nonzero(hits)
    points = np.concatenate((seeds, ae[i, 0]+t[i, j, None]*(ae[i, 1]-ae[i, 0])))
    return np.unique(points, axis=0)


def _part_support(upper, lower, rule):
    """Geometric upward support witness; this is not a force measurement."""
    a, b = upper["vertices"], lower["vertices"]
    if (a[:, 2].min()-b[:, 2].max() > rule["interfruit_gap_max_m"]+1e-9
            or a[:, 2].mean() <= b[:, 2].mean()+.002):
        return None
    xy = _surface_candidates(upper, lower)
    if not len(xy):
        return None
    bottom, _ = _surface_intervals(upper["triangles"], xy)
    _, top = _surface_intervals(lower["triangles"], xy)
    finite = np.isfinite(bottom) & np.isfinite(top)
    # A support must act under the upper body's middle and over the lower
    # body's middle. Same-height side contact cannot create an upward edge.
    upward = (bottom <= a[:, 2].mean()+1e-9) & (top >= b[:, 2].mean()-1e-9)
    usable = finite & upward
    if not np.any(usable):
        return None
    gap = bottom-top
    contact = usable & (gap >= rule["interfruit_gap_min_m"]-1e-9) & (gap <= rule["interfruit_gap_max_m"]+1e-9)
    if not np.any(contact):
        return None
    indexes = np.flatnonzero(contact)
    chosen = indexes[np.argmin(abs(gap[indexes]))]
    return dict(gap_m=float(gap[chosen]), witness_xy_m=xy[chosen].tolist(),
                upper_bottom_m=float(bottom[chosen]), lower_top_m=float(top[chosen]),
                upper_part=upper["provenance"], lower_part=lower["provenance"],
                evidence="source_collision_surfaces_and_current_root_poses", contact_force_measured=False)


class PlateSupportScene:
    """One same-snapshot support graph shared by all fruit detectors."""
    def __init__(self, detectors):
        self.detectors = {d.atom["object_entity_id"]: d for d in detectors}
        self.previous_snapshot = None
        self.results = {}

    def update(self, snapshot):
        if snapshot is self.previous_snapshot:
            return self.results
        self.previous_snapshot = snapshot
        readings = {entity: d._measure(snapshot) for entity, d in self.detectors.items()}
        members = set(self.detectors) | {d.atom["plate_entity_id"] for d in self.detectors.values()}
        attached = {a.child_entity_id for a in snapshot.attachments if a.parent_entity_id not in members}
        for _ in range(len(snapshot.attachments)):
            attached.update(a.child_entity_id for a in snapshot.attachments if a.parent_entity_id in attached)
        for entity, reading in readings.items():
            reading["externally_attached"] = entity in attached
        reached, parts = {}, {}
        for entity, reading in readings.items():
            if reading.get("error") or not reading["lateral_inside"] or reading.get("externally_attached"):
                continue
            detector = self.detectors[entity]
            now = snapshot.evidence.sim_time_s
            retention = (detector.since is not None and detector.previous_time is not None
                         and 0 <= now-detector.previous_time <= detector.rule["max_gap_s"]+1e-9)
            rule = detector.rule
            lower = rule.get("support_exit_gap_min_m", rule["support_gap_min_m"]) if retention else rule["support_gap_min_m"]
            upper = rule.get("support_exit_gap_max_m", rule["support_gap_max_m"]) if retention else rule["support_gap_max_m"]
            reading.update(active_support_gap_min_m=lower, active_support_gap_max_m=upper,
                           support_hysteresis_active=retention)
            if lower-1e-9 <= reading["support_gap_m"] <= upper+1e-9:
                reached[entity] = dict(support_mode="direct_plate", support_path=[detector.atom["plate_entity_id"], entity],
                                       support_contact=None)
        for entity, reading in readings.items():
            if reading.get("error") or not reading["lateral_inside"] or reading.get("externally_attached"):
                continue
            detector = self.detectors[entity]
            parts[entity] = detector._parts(reading)
        # Only expand from a real plate anchor. An unanchored cycle of
        # touching/floating fruits can never supply evidence of containment.
        for _ in range(len(readings)):
            added = False
            for entity, reading in readings.items():
                detector = self.detectors[entity]
                if (entity in reached or reading.get("error") or not reading["lateral_inside"]
                        or reading.get("externally_attached")
                        or detector.rule.get("support_policy") != "plate_connected_collision_surfaces/1"
                        or reading["support_gap_m"] < detector.rule.get("support_exit_gap_min_m", -.005)-1e-9):
                    continue
                for supporter in sorted(reached):
                    if reading["body_center_z_m"] <= readings[supporter]["body_center_z_m"]+.002:
                        continue
                    witness = next((contact for a in parts.get(entity, ()) for b in parts.get(supporter, ())
                                    if (contact := _part_support(a, b, detector.rule)) is not None), None)
                    if witness is not None:
                        reached[entity] = dict(support_mode="stacked_fruit", support_path=reached[supporter]["support_path"]+[entity],
                                               support_contact=witness)
                        added = True
                        break
            if not added:
                break
        for entity, reading in readings.items():
            reading.update(reached.get(entity, dict(support_mode="unsupported", support_path=[], support_contact=None)))
            reading["supported"] = entity in reached
        self.results = readings
        return readings


class ContainmentDetector:
    def __init__(self, atom, shared_geometry=None):
        self.atom = atom
        self.rule = atom["rule"]
        if "geometry_ref" in atom:
            reference = atom["geometry_ref"]
            if (not shared_geometry or shared_geometry.get("schema") != "fruit-shared-collision-geometry/1"
                    or reference != {"plate": "plate", "fruit": atom["object_entity_id"]}):
                raise ValueError("invalid shared fruit collision geometry reference")
            try:
                self.geometry = dict(plate=shared_geometry["plate"],
                                     fruit=shared_geometry["fruits"][reference["fruit"]])
            except KeyError as error:
                raise ValueError("shared fruit collision geometry reference unavailable") from error
        else:
            # Keep already-authored embedded geometry specifications readable.
            self.geometry = atom["geometry"]
        self.vertices = np.asarray(self.geometry["fruit"]["collision_vertices_m"], dtype=float)
        plate = self.geometry["plate"]
        if plate.get("entity_id") != atom["plate_entity_id"]:
            raise ValueError("shared fruit plate geometry entity does not match the atom")
        self.polygon = np.asarray(plate["inner_polygon_xy_m"], dtype=float)
        grid = plate["support_grid"]
        self.origin = np.asarray(grid["origin_xy_m"], dtype=float)
        self.spacing = np.asarray(grid["spacing_xy_m"], dtype=float)
        self.heights = np.asarray(grid["values_z_m"], dtype=float)
        if (self.vertices.ndim != 2 or self.vertices.shape[1] != 3 or len(self.vertices) < 4
                or not np.isfinite(self.vertices).all() or len(self.polygon) < 3
                or not np.isfinite(self.polygon).all() or self.heights.ndim != 2
                or self.heights.shape[0] < 2 or self.heights.shape[1] < 2 or np.any(self.spacing <= 0)):
            raise ValueError("invalid compiled fruit collision/support geometry")
        self.since = None
        self.previous_time = None
        self.support_scene = None
        self.local_parts = []
        for part in self.geometry["fruit"].get("support_parts", ()):
            vertices = np.asarray(part["vertices_m"], dtype=float)
            faces = np.asarray(part["triangles"], dtype=int)
            if (vertices.ndim != 2 or vertices.shape[1] != 3 or not np.isfinite(vertices).all()
                    or faces.ndim != 2 or faces.shape[1] != 3 or not len(faces)
                    or faces.min() < 0 or faces.max() >= len(vertices)):
                raise ValueError("invalid fruit collision support part")
            self.local_parts.append(dict(vertices=vertices, faces=faces, provenance=part.get("provenance", {})))
        if self.rule.get("support_policy") and not self.local_parts:
            raise ValueError("plate-connected fruit support requires independent collision support parts")
        self.last_result = dict(passed=False, inside=False, stable_s=0., reason="awaiting_physical_poses")

    def _parts(self, reading):
        parts = []
        for part in self.local_parts:
            faces = part["faces"]
            vertices = part["vertices"] @ reading["rotation"].T+reading["relative"]
            parts.append(dict(vertices=vertices, faces=faces, triangles=vertices[faces],
                              provenance=part.get("provenance", {})))
        return parts

    def _support(self, points):
        index = (points[:, :2]-self.origin)/self.spacing
        lower = np.floor(index).astype(int)
        x, y = lower[:, 0], lower[:, 1]
        if (np.any(x < 0) or np.any(y < 0) or np.any(x+1 >= self.heights.shape[1])
                or np.any(y+1 >= self.heights.shape[0])):
            raise ValueError("compiled plate support surface does not cover the contained fruit")
        fx, fy = (index-lower).T
        sampled = np.array([self.heights[y, x], self.heights[y, x+1],
                            self.heights[y+1, x], self.heights[y+1, x+1]])
        if not np.isfinite(sampled).all():
            raise ValueError("compiled plate support surface has unavailable cells")
        return ((1-fx)*(1-fy)*sampled[0]+fx*(1-fy)*sampled[1]
                +(1-fx)*fy*sampled[2]+fx*fy*sampled[3])

    def _measure(self, snapshot):
        try:
            poses = []
            for entity in (self.atom["object_entity_id"], self.atom["plate_entity_id"]):
                matches = [p for p in snapshot.poses if p.entity_id == entity and p.link_id is None
                           and p.frame_id in {"world", "frame.world"}]
                if len(matches) != 1 or not all(math.isfinite(v) for v in matches[0].xyz_m):
                    raise ValueError("required unique world root pose unavailable: " + entity)
                poses.append(matches[0])
            fruit, plate = poses
            inverse = _rotation(plate.quat_xyzw).T
            relative = inverse @ (np.asarray(fruit.xyz_m)-plate.xyz_m)
            points = self.vertices @ (inverse @ _rotation(fruit.quat_xyzw)).T+relative
            clearance = _projection_clearance(points[:, :2], self.polygon)
            lateral = clearance+1e-9 >= self.rule["boundary_margin_m"]
            gap = float(np.min(points[:, 2]-self._support(points))) if lateral else None
            return dict(lateral_inside=bool(lateral), boundary_clearance_m=clearance,
                        support_gap_m=gap, relative=relative,
                        body_center_z_m=float((points[:, 2].min()+points[:, 2].max())/2),
                        rotation=inverse @ _rotation(fruit.quat_xyzw))
        except ValueError as error:
            return dict(error=str(error))

    def update(self, snapshot):
        now = snapshot.evidence.sim_time_s
        if self.previous_time is not None and (now < self.previous_time or
                now-self.previous_time > self.rule["max_gap_s"]+1e-9):
            self.since = None
        self.previous_time = now
        try:
            reading = (self.support_scene.update(snapshot)[self.atom["object_entity_id"]]
                       if self.support_scene is not None else self._measure(snapshot))
            if reading.get("error"):
                raise ValueError(reading["error"])
            lateral, gap = reading["lateral_inside"], reading["support_gap_m"]
            lower = reading.get("active_support_gap_min_m", self.rule["support_gap_min_m"])
            upper = reading.get("active_support_gap_max_m", self.rule["support_gap_max_m"])
            supported = reading.get("supported", gap is not None and lower-1e-9 <= gap <= upper+1e-9)
            inside = bool(lateral and supported)
            self.since = (now if self.since is None else self.since) if inside else None
            stable = now-self.since if self.since is not None else 0.
            passed = inside and stable+1e-9 >= self.rule["hold_s"]
            self.last_result = dict(
                passed=bool(passed), inside=inside, lateral_inside=bool(lateral),
                boundary_clearance_m=reading["boundary_clearance_m"], support_gap_m=gap, stable_s=stable,
                relative_position_m=reading["relative"].tolist(),
                active_support_gap_min_m=lower, active_support_gap_max_m=upper,
                support_hysteresis_active=reading.get("support_hysteresis_active", False),
                externally_attached=reading.get("externally_attached", False),
                support_mode=reading.get("support_mode", "direct_plate" if supported else "unsupported"),
                support_path=reading.get("support_path", [self.atom["plate_entity_id"], self.atom["object_entity_id"]]
                                         if supported else []),
                support_contact=reading.get("support_contact"),
                reason=None if passed else "outside_plate_inner_boundary" if not lateral
                else "fruit_still_physically_attached" if reading.get("externally_attached")
                else "fruit_below_plate_support" if gap < lower
                else "fruit_above_plate_support" if not supported else "awaiting_containment_stability",
            )
        except ValueError as error:
            self.since = None
            self.last_result = dict(passed=None, inside=None, stable_s=0., reason=str(error))
        return self.last_result
