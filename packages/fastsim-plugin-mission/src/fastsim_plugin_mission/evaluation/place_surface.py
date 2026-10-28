"""Read-only placement proximity to a source-bound collision support surface.

This is geometric proximity, not a contact-force sensor. Only collision
representations supplied by the public scene.geometry service participate.
Bounds accelerate exact triangle tests; they never substitute for surfaces.
"""

from __future__ import annotations

import hashlib
import heapq
import math
from dataclasses import dataclass
from itertools import count

import numpy as np
from fastsim.api.geometry import (
    GeometryCapabilities,
    GeometryCatalogSnapshot,
    GeometryPurpose,
    GeometryQuery,
    GeometryRepresentation,
    InlineBox,
    MeshResourceSchema,
    validate_geometry_projection,
    validate_geometry_resource_binding,
)
from fastsim.plan import content_digest, freeze, thaw


@dataclass(frozen=True, slots=True)
class SurfaceStamp:
    run_id: str
    plan_digest: str
    generation: int
    sim_tick: int
    sim_time_s: float
    sequence: int
    world_revision: int
    catalog_revision: int
    geometry_revision: int
    transform_revision: int
    attachment_revision: int
    catalog_content_sha256: str

    def __post_init__(self):
        if type(self.run_id) is not str or not self.run_id.strip():
            raise ValueError("Surface evidence requires a Run identity")
        for name in ("plan_digest", "catalog_content_sha256"):
            if not _sha(getattr(self, name)):
                raise ValueError("Surface evidence requires SHA-256 identities")
        for name in ("generation", "sequence", "world_revision", "catalog_revision",
                     "geometry_revision", "transform_revision", "attachment_revision"):
            if type(getattr(self, name)) is not int or getattr(self, name) < 1:
                raise ValueError("Invalid surface evidence revision")
        if type(self.sim_tick) is not int or self.sim_tick < 0:
            raise ValueError("Invalid surface evidence tick")
        if (type(self.sim_time_s) not in (int, float) or not math.isfinite(self.sim_time_s)
                or self.sim_time_s < 0):
            raise ValueError("Invalid surface evidence simulation time")


@dataclass(frozen=True, slots=True)
class PlaceSurfaceEvidence:
    atomic_task_id: str
    object_entity_id: str
    support_entity_id: str | None
    support_link_id: str | None = None
    surface_id: str | None = None
    threshold_m: float = .005
    gap_m: float | None = None
    passed: bool | None = None
    validity: str = "unavailable"
    reason: str | None = None
    object_point_m: tuple[float, float, float] | None = None
    support_point_m: tuple[float, float, float] | None = None
    geometry_id_sha256: tuple[tuple[str, str], ...] = ()
    binding_source: str | None = None
    stamp: SurfaceStamp | None = None
    penetration_m: float | None = None
    source: str = "geometry_surface_proximity"
    contact_force_measured: bool = False

    def __post_init__(self):
        if self.source != "geometry_surface_proximity" or self.contact_force_measured is not False:
            raise ValueError("Geometric proximity cannot claim measured physical contact force")
        for name in ("atomic_task_id", "object_entity_id"):
            if type(getattr(self, name)) is not str or not getattr(self, name).strip():
                raise ValueError("Surface evidence requires explicit task and object identities")
        for name in ("support_entity_id", "support_link_id", "binding_source"):
            if getattr(self, name) is not None and (type(getattr(self, name)) is not str
                                                    or not getattr(self, name).strip()):
                raise ValueError("Surface evidence identifiers must be non-empty strings")
        if self.stamp is not None and type(self.stamp) is not SurfaceStamp:
            raise ValueError("Surface evidence requires an exact immutable SurfaceStamp")
        if (type(self.threshold_m) not in (int, float)
                or not math.isfinite(self.threshold_m) or self.threshold_m <= 0):
            raise ValueError("Placement surface threshold must be finite and positive")
        if self.validity == "valid":
            if (type(self.passed) is not bool or type(self.gap_m) not in (int, float)
                    or not math.isfinite(self.gap_m) or self.gap_m < 0
                    or self.stamp is None or not _sha(self.surface_id)
                    or not self.support_entity_id or not self.binding_source
                    or not self.geometry_id_sha256
                    or self.support_entity_id == self.object_entity_id
                    or self.object_point_m is None or self.support_point_m is None):
                raise ValueError("Valid placement surface evidence needs a measured gap and identity")
        elif self.passed is not None or self.gap_m is not None or not self.reason:
            raise ValueError("Unavailable placement surface evidence cannot fabricate a gap or decision")
        for point in (self.object_point_m, self.support_point_m):
            if point is not None and (type(point) is not tuple or len(point) != 3
                    or not all(type(v) in (int, float) and math.isfinite(v) for v in point)):
                raise ValueError("Surface points must be immutable finite XYZ tuples")
        if (type(self.geometry_id_sha256) is not tuple
                or any(type(pair) is not tuple or len(pair) != 2
                       or type(pair[0]) is not str or not pair[0].strip() or not _sha(pair[1])
                       for pair in self.geometry_id_sha256)
                or len(set(x[0] for x in self.geometry_id_sha256)) != len(self.geometry_id_sha256)):
            raise ValueError("Surface geometry identities must be immutable pairs")
        if self.penetration_m is not None and (type(self.penetration_m) not in (int, float)
                or not math.isfinite(self.penetration_m) or self.penetration_m < 0):
            raise ValueError("Surface penetration must be finite and non-negative")
        if self.validity not in {"valid", "unavailable", "invalid"}:
            raise ValueError("Unsupported surface evidence validity")
        if self.passed is True and (self.gap_m > self.threshold_m+1e-12
                or (self.penetration_m is not None and self.penetration_m > self.threshold_m+1e-12)):
            raise ValueError("Surface success cannot exceed its gap/penetration threshold")


def _sha(value):
    return (type(value) is str and len(value) == 64
            and all(character in "0123456789abcdef" for character in value))


class _SurfaceUnavailable(ValueError):
    pass


def _rotation(quaternion):
    q = np.asarray(quaternion, dtype=float)
    norm = np.linalg.norm(q)
    if q.shape != (4,) or not np.isfinite(q).all() or norm < 1e-12:
        raise _SurfaceUnavailable("invalid_geometry_pose")
    x, y, z, w = q / norm
    return np.asarray(((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
                       (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
                       (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y))))


def _pose(pose):
    return _rotation(pose.quat_xyzw), np.asarray(pose.xyz_m, dtype=float)


def _point_triangle(point, triangle):
    """Exact Euclidean closest point, including triangle edges and vertices."""
    a, b, c = triangle
    ab, ac, ap = b-a, c-a, point-a
    d1, d2 = np.dot(ab, ap), np.dot(ac, ap)
    if d1 <= 0 and d2 <= 0:
        return a
    bp = point-b
    d3, d4 = np.dot(ab, bp), np.dot(ac, bp)
    if d3 >= 0 and d4 <= d3:
        return b
    vc = d1*d4-d3*d2
    if vc <= 0 and d1 >= 0 and d3 <= 0:
        return a + d1/(d1-d3)*ab
    cp = point-c
    d5, d6 = np.dot(ab, cp), np.dot(ac, cp)
    if d6 >= 0 and d5 <= d6:
        return c
    vb = d5*d2-d1*d6
    if vb <= 0 and d2 >= 0 and d6 <= 0:
        return a + d2/(d2-d6)*ac
    va = d3*d6-d5*d4
    if va <= 0 and d4-d3 >= 0 and d5-d6 >= 0:
        return b + (d4-d3)/((d4-d3)+(d5-d6))*(c-b)
    denominator = va+vb+vc
    if abs(denominator) < 1e-25:
        return min((a, b, c), key=lambda v: np.dot(point-v, point-v))
    return a + vb/denominator*ab + vc/denominator*ac


def _segment_pair(a, b, c, d):
    u, v, w = b-a, d-c, a-c
    aa, bb, cc = np.dot(u, u), np.dot(u, v), np.dot(v, v)
    dd, ee = np.dot(u, w), np.dot(v, w)
    denominator = aa*cc-bb*bb
    s = float(np.clip((bb*ee-cc*dd)/denominator, 0, 1)) if denominator > 1e-25 else 0.
    t = float(np.clip((bb*s+ee)/cc, 0, 1)) if cc > 1e-25 else 0.
    s = float(np.clip((bb*t-dd)/aa, 0, 1)) if aa > 1e-25 else 0.
    return a+s*u, c+t*v


def _segment_triangle(a, b, triangle):
    normal = np.cross(triangle[1]-triangle[0], triangle[2]-triangle[0])
    denominator = np.dot(normal, b-a)
    if abs(denominator) < 1e-20:
        return None
    t = np.dot(normal, triangle[0]-a)/denominator
    if not -1e-12 <= t <= 1+1e-12:
        return None
    point = a+float(np.clip(t, 0, 1))*(b-a)
    return point if np.linalg.norm(_point_triangle(point, triangle)-point) < 1e-10 else None


def _triangle_pair(first, second):
    best = (math.inf, None, None)
    for x, y in ((first, second), (second, first)):
        for i in range(3):
            intersection = _segment_triangle(x[i], x[(i+1) % 3], y)
            if intersection is not None:
                return 0., intersection, intersection
            point = _point_triangle(x[i], y)
            distance = float(np.linalg.norm(x[i]-point))
            if distance < best[0]:
                best = (distance, x[i], point) if x is first else (distance, point, x[i])
    for i in range(3):
        for j in range(3):
            x, y = _segment_pair(first[i], first[(i+1) % 3], second[j], second[(j+1) % 3])
            distance = float(np.linalg.norm(x-y))
            if distance < best[0]:
                best = distance, x, y
    return best


def _ratio(numerator, denominator):
    return np.divide(numerator, denominator, out=np.zeros_like(numerator, dtype=float), where=denominator != 0)


def _point_triangle_batch(point, triangle):
    """The scalar reference's exact region tests, evaluated over leaf pairs."""
    a, b, c = triangle[:, 0], triangle[:, 1], triangle[:, 2]
    dot = lambda x, y: np.einsum("ij,ij->i", x, y)
    ab, ac, ap = b-a, c-a, point-a
    d1, d2 = dot(ab, ap), dot(ac, ap)
    bp = point-b
    d3, d4 = dot(ab, bp), dot(ac, bp)
    cp = point-c
    d5, d6 = dot(ab, cp), dot(ac, cp)
    vc, vb, va = d1*d4-d3*d2, d5*d2-d1*d6, d3*d6-d5*d4
    result, remaining = np.empty_like(point), np.ones(len(point), dtype=bool)
    def assign(mask, value):
        mask = mask & remaining
        result[mask] = value[mask]
        remaining[mask] = False
    assign((d1 <= 0) & (d2 <= 0), a)
    assign((d3 >= 0) & (d4 <= d3), b)
    assign((vc <= 0) & (d1 >= 0) & (d3 <= 0), a+_ratio(d1, d1-d3)[:, None]*ab)
    assign((d6 >= 0) & (d5 <= d6), c)
    assign((vb <= 0) & (d2 >= 0) & (d6 <= 0), a+_ratio(d2, d2-d6)[:, None]*ac)
    assign((va <= 0) & (d4-d3 >= 0) & (d5-d6 >= 0),
           b+_ratio(d4-d3, (d4-d3)+(d5-d6))[:, None]*(c-b))
    denominator = va+vb+vc
    distances = np.sum((triangle-point[:, None, :])**2, axis=2)
    closest_vertex = triangle[np.arange(len(point)), np.argmin(distances, axis=1)]
    assign(np.abs(denominator) < 1e-25, closest_vertex)
    assign(remaining, a+_ratio(vb, denominator)[:, None]*ab+_ratio(vc, denominator)[:, None]*ac)
    return result


def _triangle_pairs_batch(first, second):
    """Exact 6 point/face, 9 edge/edge and 6 crossing tests for a BVH leaf.

    The scalar implementation remains the numerical reference. Candidate order
    and its intersection/degeneracy epsilons are retained, including the first
    effectively-zero pair used by the existing BVH's early return.
    """
    n, m = len(first), len(second)
    x, y = np.repeat(first, m, axis=0), np.tile(second, (n, 1, 1))
    return _triangle_pairs_paired(x, y)


def _triangle_pairs_paired(x, y):
    """Several bounded BVH leaves share one NumPy call, without cross-leaf pairs."""
    size = len(x)
    best, px, py = np.full(size, math.inf), np.zeros((size, 3)), np.zeros((size, 3))
    intersected = np.zeros(size, dtype=bool)
    dot = lambda a, b: np.einsum("ij,ij->i", a, b)
    for reverse in (False, True):
        a, b = (y, x) if reverse else (x, y)
        normal = np.cross(b[:, 1]-b[:, 0], b[:, 2]-b[:, 0])
        for i in range(3):
            start, delta = a[:, i], a[:, (i+1) % 3]-a[:, i]
            denominator = dot(normal, delta)
            t = _ratio(dot(normal, b[:, 0]-start), denominator)
            point = start+np.clip(t, 0, 1)[:, None]*delta
            projected = _point_triangle_batch(point, b)
            crossing = ((np.abs(denominator) >= 1e-20) & (t >= -1e-12) & (t <= 1+1e-12)
                        & (np.linalg.norm(projected-point, axis=1) < 1e-10) & ~intersected)
            best[crossing], px[crossing], py[crossing] = 0., point[crossing], point[crossing]
            intersected |= crossing
            projected = _point_triangle_batch(start, b)
            distance = np.linalg.norm(start-projected, axis=1)
            take = (distance < best) & ~intersected
            best[take] = distance[take]
            px[take], py[take] = (projected[take], start[take]) if reverse else (start[take], projected[take])
    for i in range(3):
        a, u = x[:, i], x[:, (i+1) % 3]-x[:, i]
        for j in range(3):
            c, v = y[:, j], y[:, (j+1) % 3]-y[:, j]
            w = a-c
            aa, bb, cc, dd, ee = dot(u, u), dot(u, v), dot(v, v), dot(u, w), dot(v, w)
            denominator = aa*cc-bb*bb
            s = np.where(denominator > 1e-25, np.clip(_ratio(bb*ee-cc*dd, denominator), 0, 1), 0.)
            t = np.where(cc > 1e-25, np.clip(_ratio(bb*s+ee, cc), 0, 1), 0.)
            s = np.where(aa > 1e-25, np.clip(_ratio(bb*t-dd, aa), 0, 1), 0.)
            p, q = a+s[:, None]*u, c+t[:, None]*v
            distance = np.linalg.norm(p-q, axis=1)
            take = (distance < best) & ~intersected
            best[take], px[take], py[take] = distance[take], p[take], q[take]
    zero = np.flatnonzero(best < 1e-12)
    index = int(zero[0]) if len(zero) else int(np.argmin(best))
    return float(best[index]), px[index], py[index]


class _Tree:
    def __init__(self, triangles, indexes=None):
        self.triangles = triangles
        indexes = np.arange(len(triangles)) if indexes is None else indexes
        selected = triangles[indexes]
        self.count = len(indexes)
        self.low, self.high = selected.min(axis=(0, 1)), selected.max(axis=(0, 1))
        self.children = ()
        self.indexes = indexes
        if len(indexes) > 8:
            centers = selected.mean(axis=1)
            axis = int(np.argmax(np.ptp(centers, axis=0)))
            ordered = indexes[np.argsort(centers[:, axis], kind="stable")]
            middle = len(ordered)//2
            self.children = _Tree(triangles, ordered[:middle]), _Tree(triangles, ordered[middle:])
            self.indexes = None

    def bounds(self, transform):
        rotation, translation = transform
        center = rotation @ ((self.low+self.high)/2)+translation
        extent = np.abs(rotation) @ ((self.high-self.low)/2)
        return center-extent, center+extent


def _closest(first, first_pose, second, second_pose):
    """Branch-and-bound exact triangle distance; AABBs only prune pairs."""
    serial = count()
    first_world = first.triangles @ first_pose[0].T+first_pose[1]
    second_world = second.triangles @ second_pose[0].T+second_pose[1]
    first_bounds, second_bounds = {}, {}
    def bound(a, b):
        if id(a) not in first_bounds:
            first_bounds[id(a)] = a.bounds(first_pose)
        if id(b) not in second_bounds:
            second_bounds[id(b)] = b.bounds(second_pose)
        al, ah = first_bounds[id(a)]
        bl, bh = second_bounds[id(b)]
        return float(np.linalg.norm(np.maximum(np.maximum(al-bh, bl-ah), 0.)))
    queue = [(bound(first, second), next(serial), first, second)]
    best = (math.inf, None, None)
    while queue:
        leaf_first, leaf_second = [], []
        # Amortize small-array overhead across <=4096 exact pairs. Each leaf
        # still comes from the same priority queue and the original conservative
        # bound; batching can only evaluate extra admissible pairs, never prune
        # a possible nearest point or replace a distance with a bound.
        while queue and len(leaf_first) < 64:
            lower, _order, a, b = heapq.heappop(queue)
            if lower >= best[0]:
                continue
            if not a.children and not b.children:
                ax, bx = first_world[a.indexes], second_world[b.indexes]
                leaf_first.append(np.repeat(ax, len(bx), axis=0))
                leaf_second.append(np.tile(bx, (len(ax), 1, 1)))
            else:
                split_first = bool(a.children) and (not b.children or np.prod(a.high-a.low) >= np.prod(b.high-b.low))
                for child in a.children if split_first else b.children:
                    pair = (child, b) if split_first else (a, child)
                    lower = bound(*pair)
                    if lower < best[0]:
                        heapq.heappush(queue, (lower, next(serial), *pair))
        if leaf_first:
            candidate = _triangle_pairs_paired(np.concatenate(leaf_first), np.concatenate(leaf_second))
            if candidate[0] < best[0]:
                best = candidate
            if best[0] < 1e-12:
                return best
    return best


def _box_triangles(size):
    x, y, z = np.asarray(size, dtype=float)/2
    vertices = np.asarray(((-x, -y, -z), (x, -y, -z), (x, y, -z), (-x, y, -z),
                           (-x, -y, z), (x, -y, z), (x, y, z), (-x, y, z)))
    faces = ((0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
             (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5),
             (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7))
    return vertices[np.asarray(faces)]


def _ray_heights(triangles, xy):
    """Vertical intersections and barycentric inclusion, not a mesh bbox."""
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    ab, ac = b[:, :2]-a[:, :2], c[:, :2]-a[:, :2]
    relative = np.asarray(xy)-a[:, :2]
    denominator = ab[:, 0]*ac[:, 1]-ab[:, 1]*ac[:, 0]
    good = np.abs(denominator) > 1e-18
    u = np.divide(relative[:, 0]*ac[:, 1]-relative[:, 1]*ac[:, 0], denominator,
                  out=np.zeros(len(a)), where=good)
    v = np.divide(ab[:, 0]*relative[:, 1]-ab[:, 1]*relative[:, 0], denominator,
                  out=np.zeros(len(a)), where=good)
    inside = good & (u >= -1e-10) & (v >= -1e-10) & (u+v <= 1+1e-10)
    return np.where(inside, a[:, 2]+u*(b[:, 2]-a[:, 2])+v*(c[:, 2]-a[:, 2]), np.nan)


def _connected_patch(triangles, allowed, seed):
    # Coincident mesh vertices can carry different normal/UV indexes. Join
    # actual shared edges by SI coordinates, never by a bounding box overlap.
    edges = {}
    for index in np.flatnonzero(allowed):
        vertices = [tuple(np.round(p, 10)) for p in triangles[index]]
        for i in range(3):
            edge = tuple(sorted((vertices[i], vertices[(i+1) % 3])))
            edges.setdefault(edge, []).append(int(index))
    adjacency = {}
    for values in edges.values():
        for index in values:
            adjacency.setdefault(index, set()).update(values)
    visited, pending = set(), [int(seed)] if np.isscalar(seed) else list(map(int, seed))
    while pending:
        index = pending.pop()
        if index not in visited:
            visited.add(index)
            pending.extend(adjacency.get(index, set())-visited)
    return tuple(sorted(visited))


def _clip_xy_halfplane(polygon, start, end):
    """Clip a 3D polygon by a vertical halfplane, preserving exact edge Z."""
    edge = end[:2]-start[:2]
    distances = edge[0]*(polygon[:, 1]-start[1])-edge[1]*(polygon[:, 0]-start[0])
    inside = distances >= -1e-12
    if inside.all():
        return polygon
    if not inside.any():
        return np.empty((0, 3))
    result = []
    for index in range(len(polygon)):
        previous = (index-1) % len(polygon)
        if inside[index] != inside[previous]:
            fraction = distances[previous]/(distances[previous]-distances[index])
            result.append(polygon[previous]+fraction*(polygon[index]-polygon[previous]))
        if inside[index]:
            result.append(polygon[index])
    return np.asarray(result)


def _triangle_penetration(body, support):
    """Exact deepest signed gap over the projected triangle intersection.

    Clip the actual body triangle against the support's vertical triangular
    prism. The difference between support-plane Z and body Z is linear on
    this convex polygon, so its maximum occurs at a clipped polygon vertex.
    These include edge/face intersections even when every original body
    vertex projects outside the support. Vertical body faces are preserved.
    """
    polygon = body
    for index in range(3):
        polygon = _clip_xy_halfplane(polygon, support[index], support[(index+1) % 3])
        if not len(polygon):
            return 0.
    normal = np.cross(support[1]-support[0], support[2]-support[0])
    heights = (np.dot(normal, support[0])-polygon[:, :2] @ normal[:2])/normal[2]
    return max(0., float(np.max(heights-polygon[:, 2])))


def _source_footprint_gaps(body, support):
    """Exact lower-object/support XY intersections, with BVHs only pruning.

    Both arrays are immutable source-ideal world triangles. A support triangle
    crossing any lower object face is excluded; flat targets and AABBs never
    replace the actual projected collision footprint.
    """
    gaps, penetrates = np.full(len(support), math.inf), np.zeros(len(support), dtype=bool)
    if not len(body) or not len(support):
        return gaps
    first, second = _Tree(body), _Tree(support)
    stack = [(first, second)]
    while stack:
        a, b = stack.pop()
        if np.any(a.low[:2] > b.high[:2]+1e-12) or np.any(b.low[:2] > a.high[:2]+1e-12):
            continue
        if a.children or b.children:
            split = bool(a.children) and (not b.children or a.count >= b.count)
            stack.extend((child, b) if split else (a, child) for child in (a.children if split else b.children))
            continue
        ax, bx = body[a.indexes], support[b.indexes]
        overlap = (np.all(ax.min(axis=1)[:, None, :2] <= bx.max(axis=1)[None, :, :2]+1e-12, axis=2)
                   & np.all(bx.min(axis=1)[None, :, :2] <= ax.max(axis=1)[:, None, :2]+1e-12, axis=2))
        for ai, bi in np.argwhere(overlap):
            index = b.indexes[bi]
            polygon, triangle = ax[ai], bx[bi]
            for edge in range(3):
                polygon = _clip_xy_halfplane(polygon, triangle[edge], triangle[(edge+1) % 3])
                if not len(polygon):
                    break
            if not len(polygon):
                continue
            normal = np.cross(triangle[1]-triangle[0], triangle[2]-triangle[0])
            z = (np.dot(normal, triangle[0])-polygon[:, :2] @ normal[:2])/normal[2]
            gap = float(np.min(polygon[:, 2]-z))
            if gap < -1e-8:
                penetrates[index] = True
            else:
                gaps[index] = min(gaps[index], max(0., gap))
    gaps[penetrates] = math.inf
    return gaps


def _body_min_z_in_xy_rectangle(triangles, low, high):
    """Tight conservative node bound; rectangle is never the final surface."""
    corners = np.asarray(((low[0], low[1], 0.), (high[0], low[1], 0.),
                          (high[0], high[1], 0.), (low[0], high[1], 0.)))
    minimum = math.inf
    for triangle in triangles:
        triangle_low, triangle_high = triangle.min(axis=0), triangle.max(axis=0)
        if np.any(triangle_low[:2] > high[:2]+1e-12) or np.any(low[:2] > triangle_high[:2]+1e-12):
            continue
        polygon = triangle
        if not (np.all(triangle_low[:2] >= low[:2]) and np.all(triangle_high[:2] <= high[:2])):
            for index in range(4):
                polygon = _clip_xy_halfplane(polygon, corners[index], corners[(index+1) % 4])
                if not len(polygon):
                    break
        if len(polygon):
            minimum = min(minimum, float(polygon[:, 2].min()))
    return minimum


def _deepest_penetration(first, first_pose, second, second_pose):
    """Exact projected overlap extrema with conservative BVH pruning."""
    bounds, world_triangles = {}, {}
    serial = count()
    def world_bounds(node, pose):
        key = id(node), id(pose)
        if key not in bounds:
            bounds[key] = node.bounds(pose)
        return bounds[key]
    def upper_bound(a, b):
        al, ah = world_bounds(a, first_pose)
        bl, bh = world_bounds(b, second_pose)
        if np.any(al[:2] > bh[:2]+1e-12) or np.any(bl[:2] > ah[:2]+1e-12):
            return 0.
        minimum = float(al[2])
        if not a.children and minimum < bh[2]:
            minimum = _body_min_z_in_xy_rectangle(leaf_triangles(a, first_pose), bl, bh)
        return max(0., float(bh[2]-minimum))
    def leaf_triangles(node, pose):
        key = id(node), id(pose)
        if key not in world_triangles:
            world_triangles[key] = node.triangles[node.indexes] @ pose[0].T+pose[1]
        return world_triangles[key]
    queue = [(-upper_bound(first, second), next(serial), first, second)]
    deepest = 0.
    while queue:
        negative_upper, _order, a, b = heapq.heappop(queue)
        if -negative_upper <= deepest+1e-12:
            continue
        if not a.children and not b.children:
            for body in leaf_triangles(a, first_pose):
                body_low, body_high = body.min(axis=0), body.max(axis=0)
                for support in leaf_triangles(b, second_pose):
                    support_low, support_high = support.min(axis=0), support.max(axis=0)
                    if (support_high[2]-body_low[2] <= deepest+1e-12
                            or np.any(body_low[:2] > support_high[:2]+1e-12)
                            or np.any(support_low[:2] > body_high[:2]+1e-12)):
                        continue
                    deepest = max(deepest, _triangle_penetration(body, support))
        else:
            split_first = bool(a.children) and (not b.children or a.count <= 32 or a.count >= b.count)
            for child in a.children if split_first else b.children:
                pair = (child, b) if split_first else (a, child)
                upper = upper_bound(*pair)
                if upper > deepest+1e-12:
                    heapq.heappush(queue, (-upper, next(serial), *pair))
    return deepest


class PlaceSurfaceReader:
    """Cache immutable collider bytes; bind the source target patch once.

    ``support_surface`` declares ``support_entity_id`` (``entity_id`` is an
    alias), optional authored/canonical ``support_link_id``/``link_id``,
    ``binding_source``, and optional positive ``threshold_m`` (default 5mm).
    A missing binding remains unknown. No nearest-entity inference occurs.
    """

    def __init__(self, geometry_service, atoms, *, expected_run_id=None, expected_plan_digest=None):
        self.service = geometry_service
        from .placement_policy import requires_surface

        self.atoms = tuple(thaw(freeze(a)) for a in atoms if requires_surface(a))
        self.run_id, self.plan_digest = expected_run_id, expected_plan_digest
        self.catalog = None
        self.meshes, self.mesh_errors, self.patches = {}, {}, {}
        self._prepared = False

    async def prepare(self):
        if self._prepared:
            return
        if self.service is None or not self.atoms:
            self._prepared = True
            return
        self.catalog = self.service.catalog()
        if (type(self.catalog) is not GeometryCatalogSnapshot
                or type(self.service.capabilities) is not GeometryCapabilities):
            raise TypeError("Placement geometry requires exact public catalog/capabilities values")
        if self.run_id is not None and self.catalog.run_id != self.run_id:
            raise ValueError("Placement geometry belongs to another Run")
        if self.plan_digest is not None and self.catalog.plan_digest != self.plan_digest:
            raise ValueError("Placement geometry belongs to another execution plan")
        self.run_id, self.plan_digest = self.catalog.run_id, self.catalog.plan_digest
        wanted = set()
        for atom in self.atoms:
            rule = atom.get("support_surface") or {}
            support = rule.get("support_entity_id", rule.get("entity_id"))
            if support and rule.get("binding_source"):
                wanted.update((atom["object_entity_id"], support))
        for entry in self.catalog.entries:
            if entry.entity_id not in wanted or entry.purpose is not GeometryPurpose.COLLISION:
                continue
            try:
                triangles = await self._load(entry)
                self.meshes[entry.geometry_id] = (entry, _Tree(triangles))
            except (ValueError, TypeError, RuntimeError) as error:
                self.mesh_errors[entry.geometry_id] = str(error)
        self._prepared = True

    async def _load(self, entry):
        if entry.representation is GeometryRepresentation.BOX and type(entry.inline) is InlineBox:
            triangles = _box_triangles(entry.inline.size_xyz_m)
        elif entry.representation in (GeometryRepresentation.TRIANGLE_MESH, GeometryRepresentation.CONVEX_MESH):
            resource = await self.service.resolve(entry.geometry_id, entry.representation)
            try:
                descriptor = resource.descriptor
                validate_geometry_resource_binding(self.catalog, descriptor, self.service.capabilities)
                if type(descriptor.schema) is not MeshResourceSchema:
                    raise _SurfaceUnavailable("unsupported_collision_mesh_profile")
                chunks = [resource.read(offset, min(8*1024*1024, descriptor.byte_size-offset))
                          for offset in range(0, descriptor.byte_size, 8*1024*1024)]
                payload = b"".join(chunks)
                if len(payload) != descriptor.byte_size or hashlib.sha256(payload).hexdigest() != descriptor.sha256:
                    raise _SurfaceUnavailable("collision_geometry_hash_mismatch")
                schema = descriptor.schema
                dtypes = dict(float32="<f4", float64="<f8", uint16="<u2", uint32="<u4", uint64="<u8")
                vertices = np.frombuffer(payload, dtype=dtypes[schema.vertex_dtype.value],
                    count=math.prod(schema.vertex_shape)).reshape(schema.vertex_shape)
                faces = np.frombuffer(payload, dtype=dtypes[schema.index_dtype.value],
                    offset=schema.index_byte_offset, count=math.prod(schema.index_shape)).reshape(schema.index_shape)
                if not len(vertices) or not len(faces) or np.max(faces) >= len(vertices):
                    raise _SurfaceUnavailable("invalid_collision_triangle_indexes")
                triangles = vertices[faces]
            finally:
                resource.close()
        else:
            raise _SurfaceUnavailable("unsupported_collision_representation:"+entry.representation.value)
        triangles = np.asarray(triangles, dtype=float)*np.asarray(entry.scale_xyz)
        if not len(triangles) or not np.isfinite(triangles).all():
            raise _SurfaceUnavailable("invalid_collision_triangles")
        normals = np.cross(triangles[:, 1]-triangles[:, 0], triangles[:, 2]-triangles[:, 0])
        # A zero-area surface has no defined normal or support meaning.
        triangles = triangles[np.linalg.norm(normals, axis=1) > 1e-16]
        if not len(triangles):
            raise _SurfaceUnavailable("degenerate_collision_surface")
        return triangles

    def read(self, scene_catalog, scene_state, frame_catalog, frame_transforms=None, *, geometry_query=None):
        if self.service is None or self.catalog is None:
            return tuple(self._unknown(a, "collision_geometry_service_unavailable", scene_catalog=scene_catalog)
                         for a in self.atoms)
        try:
            # Resources are always admitted against the original full catalog.
            # A public entity-scoped projection may then omit unrelated robot
            # frames without changing any resource identity or geometry bytes.
            full = self.service.catalog()
            if (full.run_id, full.plan_digest, full.generation, full.content_sha256) != (
                    self.catalog.run_id, self.catalog.plan_digest,
                    self.catalog.generation, self.catalog.content_sha256):
                raise _SurfaceUnavailable("collision_geometry_catalog_changed")
            if geometry_query is None:
                current, transforms = full, self.service.transforms()
            else:
                if (type(geometry_query) is not GeometryQuery or not geometry_query.entity_ids
                        or geometry_query.aabb is not None or geometry_query.motion_classes
                        or geometry_query.collision_layers or geometry_query.purposes or geometry_query.representations):
                    raise _SurfaceUnavailable("invalid_surface_geometry_entity_scope")
                scope = frozenset(geometry_query.entity_ids)
                if frozenset(e.entity_id for e in scene_catalog.entities) != scope:
                    raise _SurfaceUnavailable("surface_scene_geometry_scope_mismatch")
                required = set()
                for atom in self.atoms:
                    rule = atom.get("support_surface") or {}
                    support = rule.get("support_entity_id", rule.get("entity_id"))
                    if support:
                        required.update((atom["object_entity_id"], support))
                        if atom.get("goal_reference_entity_id"):
                            required.add(atom["goal_reference_entity_id"])
                if not required.issubset(scope):
                    raise _SurfaceUnavailable("incomplete_surface_geometry_entity_scope")
                current = self.service.catalog(geometry_query)
                if (current.entries != tuple(e for e in full.entries if e.entity_id in scope)
                        or (current.run_id, current.plan_digest, current.generation,
                            current.catalog_revision, current.geometry_revision) !=
                           (full.run_id, full.plan_digest, full.generation,
                            full.catalog_revision, full.geometry_revision)):
                    raise _SurfaceUnavailable("surface_scoped_geometry_differs_from_admitted_catalog")
                transforms = self.service.transforms(geometry_query)
            validate_geometry_projection(
                scene_catalog, scene_state, frame_catalog, current, transforms, frame_transforms=frame_transforms,
            )
            stamp = SurfaceStamp(current.run_id, current.plan_digest, transforms.generation,
                transforms.sim_tick, transforms.sim_time_s, transforms.sequence, transforms.world_revision,
                transforms.catalog_revision, transforms.geometry_revision, transforms.transform_revision,
                transforms.attachment_revision, transforms.catalog_content_sha256)
        except (ValueError, TypeError, RuntimeError) as error:
            return tuple(self._unknown(a, "surface_projection_unavailable:"+str(error), scene_catalog=scene_catalog)
                         for a in self.atoms)
        poses = {t.geometry_id: _pose(t.world_pose) for t in transforms.transforms}
        result = []
        for atom in self.atoms:
            try:
                result.append(self._read_atom(atom, scene_catalog, scene_state, poses, stamp))
            except (ValueError, TypeError, KeyError) as error:
                result.append(self._unknown(atom, str(error), stamp, scene_catalog=scene_catalog))
        return tuple(result)

    def _unknown(self, atom, reason, stamp=None, *, scene_catalog=None):
        rule = atom.get("support_surface") or {}
        support = rule.get("support_entity_id", rule.get("entity_id"))
        link = rule.get("support_link_id", rule.get("link_id"))
        # Unavailable evidence must retain the same canonical binding as valid
        # evidence. Otherwise an authored link alias masks its actual diagnostic
        # with a misleading downstream surface_binding_mismatch.
        if link and scene_catalog is not None:
            matches = [item.link_id for item in scene_catalog.links
                       if item.entity_id == support and link in (item.link_id, item.authored_name)]
            if len(matches) == 1:
                link = matches[0]
        return PlaceSurfaceEvidence(atom["id"], atom["object_entity_id"],
            support, link, threshold_m=float(rule.get("threshold_m", .005)),
            reason=reason, binding_source=rule.get("binding_source"), stamp=stamp)

    def _entries(self, entity_id, link_id=None):
        entries = tuple(e for e in self.catalog.entries
            if e.entity_id == entity_id and e.purpose is GeometryPurpose.COLLISION
            and (link_id is None or e.link_id == link_id))
        if not entries:
            raise _SurfaceUnavailable("collision_surface_missing:"+entity_id)
        if any(e.geometry_id in self.mesh_errors for e in entries):
            raise _SurfaceUnavailable("incomplete_collision_representation:"+entity_id)
        return entries

    def _goal_reference(self, atom, scene_catalog, scene_state):
        rotation, translation = np.eye(3), np.zeros(3)
        owner = atom.get("goal_reference_entity_id")
        if owner:
            link = atom.get("goal_reference_link")
            if link:
                matches = [x.link_id for x in scene_catalog.links
                           if x.entity_id == owner and link in (x.link_id, x.authored_name)]
                if len(matches) != 1:
                    raise _SurfaceUnavailable("source_goal_reference_link_unavailable")
                state = next((x for x in scene_state.link_states if x.link_id == matches[0]), None)
            else:
                state = next((x for x in scene_state.entity_states if x.entity_id == owner), None)
            if state is None:
                raise _SurfaceUnavailable("source_goal_reference_pose_unavailable")
            rotation, translation = _pose(state.pose)
        return rotation, translation

    def _goals(self, atom, scene_catalog, scene_state):
        rotation, translation = self._goal_reference(atom, scene_catalog, scene_state)
        goals = atom.get("goal_candidates") or [dict(xyz_m=atom["goal_xyz_m"])]
        values = [np.asarray(g["xyz_m"], dtype=float) @ rotation.T+translation for g in goals]
        if any(g.shape != (3,) or not np.isfinite(g).all() for g in values):
            raise _SurfaceUnavailable("invalid_source_goal")
        return values

    def _footprint_patch(self, atom, supports, poses, scene_catalog, scene_state, goals):
        candidates = atom.get("goal_candidates")
        if not candidates or len(candidates) != len(goals) or any("quat_xyzw" not in g for g in candidates):
            raise _SurfaceUnavailable("source_goal_orientation_unavailable_for_support_footprint")
        body = atom["object_entity_id"]
        if any(x.entity_id == body for x in scene_catalog.articulations):
            raise _SurfaceUnavailable("articulated_object_source_footprint_unavailable")
        root = next((x for x in scene_state.entity_states if x.entity_id == body), None)
        if root is None:
            raise _SurfaceUnavailable("source_footprint_object_root_unavailable")
        actual_r, actual_t = _pose(root.pose)
        reference_r, _ = self._goal_reference(atom, scene_catalog, scene_state)
        selected = []
        for candidate, goal in zip(candidates, goals):
            quat = np.asarray(candidate["quat_xyzw"], dtype=float)
            if quat.shape != (4,) or not np.isfinite(quat).all() or abs(float(quat @ quat)-1.) > 1e-5:
                raise _SurfaceUnavailable("invalid_source_goal_orientation_for_support_footprint")
            ideal_r = reference_r @ _rotation(quat)
            lower = []
            for entry in self._entries(body):
                entry_r, entry_t = poses[entry.geometry_id]
                local_r, local_t = actual_r.T @ entry_r, actual_r.T @ (entry_t-actual_t)
                triangles = self.meshes[entry.geometry_id][1].triangles
                world = triangles @ (ideal_r @ local_r).T + goal + ideal_r @ local_t
                # Include vertical faces as exact line footprints as well as
                # horizontal/oblique faces. Taking the minimum over every
                # overlapping triangle closes the object's lower envelope.
                lower.append(world)
            lower = np.concatenate(lower)
            if not len(lower):
                raise _SurfaceUnavailable("source_object_lower_collision_footprint_unavailable")
            entries, best = [], math.inf
            for entry in supports:
                mesh = self.meshes[entry.geometry_id][1]
                r, t = poses[entry.geometry_id]
                world = mesh.triangles @ r.T+t
                normals = np.cross(world[:, 1]-world[:, 0], world[:, 2]-world[:, 0])
                upward = (normals[:, 2] >= .5*np.linalg.norm(normals, axis=1)) & (world.max(axis=1)[:, 2] <= goal[2]+1e-9)
                indexes = np.flatnonzero(upward)
                gaps = _source_footprint_gaps(lower, world[indexes])
                if np.isfinite(gaps).any():
                    best = min(best, float(gaps.min()))
                    entries.append((entry.geometry_id, indexes, gaps, upward))
            if not math.isfinite(best):
                raise _SurfaceUnavailable("no_upward_support_surface_in_source_object_footprint")
            patches = []
            for identity, indexes, gaps, upward in entries:
                seeds = indexes[gaps <= best+1e-7]
                if not len(seeds):
                    continue
                triangles = self.meshes[identity][1].triangles
                patches.append((identity, _connected_patch(triangles, upward, seeds)))
            selected.append(tuple(patches))
        if any(x != selected[0] for x in selected[1:]):
            raise _SurfaceUnavailable("source_goal_candidates_select_different_support_surfaces")
        identity = content_digest(dict(policy="source_ideal_collision_footprint/1", patches=selected[0],
            goal_candidates=candidates, geometry_sha256=[(i, self.meshes[i][0].sha256,
                self.meshes[i][0].provenance_sha256) for i, _ in selected[0]]))
        return tuple((i, _Tree(self.meshes[i][1].triangles[np.asarray(indexes)])) for i, indexes in selected[0]), identity

    def _bind_patch(self, atom, supports, poses, goals, *, scene_catalog=None, scene_state=None):
        chosen = []
        for goal in goals:
            hits = []
            for entry in supports:
                tree = self.meshes[entry.geometry_id][1]
                transform = poses[entry.geometry_id]
                world = tree.triangles @ transform[0].T+transform[1]
                normals = np.cross(world[:, 1]-world[:, 0], world[:, 2]-world[:, 0])
                lengths = np.linalg.norm(normals, axis=1)
                upward = normals[:, 2] >= .5*lengths  # reject walls and undersides
                heights = _ray_heights(world, goal[:2])
                eligible = upward & np.isfinite(heights) & (heights <= goal[2]+1e-9)
                for index in np.flatnonzero(eligible):
                    hits.append((float(heights[index]), entry.geometry_id, int(index), upward))
            if not hits:
                if scene_catalog is None or scene_state is None:
                    raise _SurfaceUnavailable("no_upward_support_surface_at_source_goal")
                return self._footprint_patch(atom, supports, poses, scene_catalog, scene_state, goals)
            highest = max(hit[0] for hit in hits)
            top = [hit for hit in hits if abs(hit[0]-highest) <= 1e-8]
            identities = []
            for _height, identity, seed, allowed in top:
                patch = _connected_patch(self.meshes[identity][1].triangles, allowed, seed)
                if (identity, patch) not in identities:
                    identities.append((identity, patch))
            if len(identities) != 1:
                raise _SurfaceUnavailable("ambiguous_support_surface_at_source_goal")
            chosen.append(identities[0])
        if any(value != chosen[0] for value in chosen[1:]):
            raise _SurfaceUnavailable("source_goal_candidates_select_different_support_surfaces")
        identity, indexes = chosen[0]
        entry, mesh = self.meshes[identity]
        surface_id = content_digest(dict(geometry_id=identity, provenance_sha256=entry.provenance_sha256,
            content_sha256=entry.sha256, face_indexes=indexes,
            binding_source=(atom.get("support_surface") or {}).get("binding_source")))
        return ((identity, _Tree(mesh.triangles[np.asarray(indexes)])),), surface_id

    def _read_atom(self, atom, scene_catalog, scene_state, poses, stamp):
        rule = atom.get("support_surface") or {}
        support = rule.get("support_entity_id", rule.get("entity_id"))
        if type(support) is not str or not support or not rule.get("binding_source"):
            raise _SurfaceUnavailable("source_support_binding_unavailable")
        body = atom["object_entity_id"]
        if body == support:
            raise _SurfaceUnavailable("object_cannot_support_itself")
        if not {body, support}.issubset({x.entity_id for x in scene_catalog.entities if x.enabled}):
            raise _SurfaceUnavailable("support_or_object_not_in_enabled_scene")
        link = rule.get("support_link_id", rule.get("link_id"))
        if link:
            matches = [x.link_id for x in scene_catalog.links
                       if x.entity_id == support and link in (x.link_id, x.authored_name)]
            if len(matches) != 1:
                raise _SurfaceUnavailable("source_support_link_unavailable")
            link = matches[0]
        threshold = float(rule.get("threshold_m", .005))
        if not math.isfinite(threshold) or threshold <= 0:
            raise _SurfaceUnavailable("invalid_surface_gap_threshold")
        bodies, supports = self._entries(body), self._entries(support, link)
        if any(entry.geometry_id not in poses for entry in (*bodies, *supports)):
            raise _SurfaceUnavailable("collision_transform_missing")
        if atom["id"] not in self.patches:
            self.patches[atom["id"]] = self._bind_patch(atom, supports, poses,
                self._goals(atom, scene_catalog, scene_state), scene_catalog=scene_catalog, scene_state=scene_state)
        patches, surface_id = self.patches[atom["id"]]
        best, penetration, best_world_patch = (math.inf, None, None), 0., None
        for support_id, patch in patches:
            support_pose = poses[support_id]
            world_patch = patch.triangles @ support_pose[0].T+support_pose[1]
            normals = np.cross(world_patch[:, 1]-world_patch[:, 0], world_patch[:, 2]-world_patch[:, 0])
            if np.any(normals[:, 2] < .5*np.linalg.norm(normals, axis=1)):
                raise _SurfaceUnavailable("fixed_support_surface_no_longer_upward")
            for entry in bodies:
                mesh = self.meshes[entry.geometry_id][1]
                candidate = _closest(mesh, poses[entry.geometry_id], patch, support_pose)
                if candidate[0] < best[0]:
                    best, best_world_patch = candidate, world_patch
        if not math.isfinite(best[0]):
            raise _SurfaceUnavailable("collision_surface_distance_unavailable")
        # Ensure that the closest support point lies on the horizontal
        # projection of the body point. A side-edge near miss is not support.
        projected = _ray_heights(best_world_patch, best[1][:2])
        overlap = bool(np.isfinite(projected).any())
        if best[0] <= threshold+1e-12:
            for support_id, patch in patches:
                for entry in bodies:
                    mesh = self.meshes[entry.geometry_id][1]
                    penetration = max(penetration, _deepest_penetration(
                        mesh, poses[entry.geometry_id], patch, poses[support_id]))
        passed = best[0] <= threshold+1e-12 and penetration <= threshold+1e-12 and overlap
        reason = None if passed else "object_below_support_surface" if penetration > threshold else (
            "object_projection_outside_fixed_support_patch" if not overlap else "surface_gap_exceeds_threshold")
        identities = tuple(sorted((entry.geometry_id, entry.sha256 or entry.provenance_sha256)
                                  for entry in (*bodies, *supports)))
        return PlaceSurfaceEvidence(atom["id"], body, support, link, surface_id, threshold,
            float(best[0]), bool(passed), "valid", reason, tuple(map(float, best[1])),
            tuple(map(float, best[2])), identities, rule["binding_source"], stamp, penetration)


__all__ = ["PlaceSurfaceEvidence", "PlaceSurfaceReader", "SurfaceStamp"]
