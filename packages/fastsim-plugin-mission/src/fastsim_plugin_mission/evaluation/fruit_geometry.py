"""Compile fruit/plate collision geometry through the normal Core resolver.

This reads declared semantic inputs from an already available native library.
It does not prepare assets, download resources or inspect model predictions.
Coordinates retain USD child transforms and the Run's entity scale exactly
once; stage metersPerUnit does not add another conversion at runtime.
"""

from __future__ import annotations

import hashlib
import json
import math
import re
from collections import defaultdict
from pathlib import Path

import numpy as np

_SECTION_BELOW_RIM_M = .005
_GRID_SPACING_M = .005
_WELD_M = 1e-7


def _area(polygon):
    return float(.5 * np.sum(polygon[:, 0]*np.roll(polygon[:, 1], -1)
                              - polygon[:, 1]*np.roll(polygon[:, 0], -1)))


def _contains(polygon, point):
    """Strict point-in-simple-polygon, including concave authored boundaries."""
    a, b = polygon, np.roll(polygon, -1, axis=0)
    crossing = (a[:, 1] > point[1]) != (b[:, 1] > point[1])
    selected = np.flatnonzero(crossing)
    x = a[selected, 0] + (point[1]-a[selected, 1]) * (
        b[selected, 0]-a[selected, 0]) / (b[selected, 1]-a[selected, 1])
    return bool(np.count_nonzero(x > point[0]) % 2)


def _cross(a, b):
    return a[..., 0]*b[..., 1] - a[..., 1]*b[..., 0]


def _simple(polygon):
    if len(polygon) < 3 or len(np.unique(np.rint(polygon/_WELD_M), axis=0)) != len(polygon):
        return False
    ends = np.roll(polygon, -1, axis=0)
    for index, (a, b) in enumerate(zip(polygon, ends, strict=True)):
        following = np.arange(index+2, len(polygon))
        following = following[following != (index-1) % len(polygon)]
        c, d = polygon[following], ends[following]
        ab_c, ab_d = _cross(b-a, c-a), _cross(b-a, d-a)
        cd_a, cd_b = _cross(d-c, a-c), _cross(d-c, b-c)
        if np.any((ab_c*ab_d < -1e-20) & (cd_a*cd_b < -1e-20)):
            return False
    return True


def _section_polygon(triangles, height):
    """Walk planar half-edges, retaining the innermost face around the centre.

    Triangulated rim surfaces can meet with degree four at authored vertices.
    Angular half-edge traversal keeps their real inner face without replacing
    a wavy/concave boundary with its outer convex hull or an assumed circle.
    """
    candidates = triangles[(triangles[:, :, 2].min(axis=1) <= height)
                           & (triangles[:, :, 2].max(axis=1) >= height)]
    coordinates, edges = {}, set()
    for triangle in candidates:
        hits = []
        for a, b in zip(triangle, np.roll(triangle, -1, axis=0), strict=True):
            if (a[2]-height)*(b[2]-height) < 0:
                hits.append(a[:2] + (b[:2]-a[:2])*(height-a[2])/(b[2]-a[2]))
            elif abs(a[2]-height) < 1e-12:
                hits.append(a[:2])
        unique = {tuple(np.rint(point/_WELD_M).astype(np.int64)): point for point in hits}
        if len(unique) != 2:
            continue
        a, b = sorted(unique)
        if a != b:
            edges.add((a, b))
            coordinates.update(unique)
    if not edges:
        raise ValueError("Plate collision mesh has no closed rim section")
    adjacent = defaultdict(set)
    for a, b in edges:
        adjacent[a].add(b)
        adjacent[b].add(a)
    if any(len(neighbours) < 2 or len(neighbours) % 2 for neighbours in adjacent.values()):
        raise ValueError("Plate collision rim section is open or has an ambiguous junction")
    ordered = {a: sorted(neighbours, key=lambda b: math.atan2(*(coordinates[b]-coordinates[a])[::-1]))
               for a, neighbours in adjacent.items()}
    used, faces = set(), []
    for start in sorted((a, b) for x, y in edges for a, b in ((x, y), (y, x))):
        if start in used:
            continue
        edge, points = start, []
        for _step in range(len(edges)*2+1):
            if edge in used:
                raise ValueError("Plate rim half-edge did not close unambiguously")
            used.add(edge)
            a, b = edge
            points.append(coordinates[a])
            neighbours = ordered[b]
            edge = b, neighbours[(neighbours.index(a)-1) % len(neighbours)]
            if edge == start:
                polygon = np.asarray(points, dtype=float)
                if _area(polygon) > 1e-10:
                    faces.append(polygon)
                break
        else:
            raise ValueError("Plate rim half-edge exceeded its closed path")
    bounds = triangles.reshape(-1, 3)
    centre = (bounds[:, :2].min(axis=0)+bounds[:, :2].max(axis=0))/2
    inner = sorted((polygon for polygon in faces if _contains(polygon, centre)), key=_area)
    if not inner or not _simple(inner[0]):
        raise ValueError("Plate needs one simple closed inner collision boundary around its centre")
    if len(inner) > 1 and abs(_area(inner[0])-_area(inner[1])) < 1e-9:
        raise ValueError("Plate inner collision boundary is ambiguous")
    # A solid slab's outer cross-section is not a plate's empty inner region.
    support = _vertical_heights(triangles, centre.reshape(1, 2))[0]
    if not np.isfinite(support) or support >= height-1e-5:
        raise ValueError("Plate centre has no collision support below its inner rim section")
    return inner[0], dict(section_height_m=float(height), section_segment_count=len(edges),
                         section_bounded_face_count=len(faces), inner_polygon_area_m2=_area(inner[0]),
                         inner_polygon_is_convex=bool(np.all(_cross(
                             np.roll(inner[0], -1, axis=0)-inner[0],
                             np.roll(inner[0], -2, axis=0)-np.roll(inner[0], -1, axis=0),
                         ) >= -1e-12)))


def _vertical_heights(triangles, xy):
    """Highest real collision triangle under each vertical ray; no bbox support."""
    result = np.full(len(xy), -np.inf)
    for triangle in triangles:
        a, b, c = triangle
        denominator = _cross(b[:2]-a[:2], c[:2]-a[:2])
        if abs(denominator) < 1e-15:
            continue
        inside_bbox = np.flatnonzero(np.all(xy >= triangle[:, :2].min(axis=0)-1e-10, axis=1)
                                      & np.all(xy <= triangle[:, :2].max(axis=0)+1e-10, axis=1))
        if not len(inside_bbox):
            continue
        points = xy[inside_bbox]-a[:2]
        u = _cross(points, c[:2]-a[:2])/denominator
        v = _cross(b[:2]-a[:2], points)/denominator
        mask = (u >= -1e-9) & (v >= -1e-9) & (u+v <= 1+1e-9)
        indexes = inside_bbox[mask]
        height = a[2]+u[mask]*(b[2]-a[2])+v[mask]*(c[2]-a[2])
        result[indexes] = np.maximum(result[indexes], height)
    return result


def _support_grid(triangles, polygon, spacing=_GRID_SPACING_M):
    origin = np.floor(polygon.min(axis=0)/spacing)*spacing
    count = np.ceil((polygon.max(axis=0)-origin)/spacing).astype(int)+1
    if np.any(count < 2) or np.prod(count) > 250000:
        raise ValueError("Plate support geometry has an invalid or excessive grid extent")
    x, y = np.meshgrid(origin[0]+np.arange(count[0])*spacing, origin[1]+np.arange(count[1])*spacing)
    # Restrict triangle work to each small raster bounding block.
    result = np.full(x.shape, -np.inf)
    for triangle in triangles:
        a, b, c = triangle
        denominator = _cross(b[:2]-a[:2], c[:2]-a[:2])
        if abs(denominator) < 1e-15:
            continue
        lower = np.maximum(0, np.ceil((triangle[:, :2].min(axis=0)-origin)/spacing-1e-8).astype(int))
        upper = np.minimum(count-1, np.floor((triangle[:, :2].max(axis=0)-origin)/spacing+1e-8).astype(int))
        if np.any(lower > upper):
            continue
        region = np.s_[lower[1]:upper[1]+1, lower[0]:upper[0]+1]
        px, py = x[region]-a[0], y[region]-a[1]
        u = (px*(c[1]-a[1])-py*(c[0]-a[0]))/denominator
        v = ((b[0]-a[0])*py-(b[1]-a[1])*px)/denominator
        valid = (u >= -1e-9) & (v >= -1e-9) & (u+v <= 1+1e-9)
        values = a[2]+u*(b[2]-a[2])+v*(c[2]-a[2])
        result[region] = np.maximum(result[region], np.where(valid, values, -np.inf))
    return dict(origin_xy_m=origin.tolist(), spacing_xy_m=[spacing, spacing],
                values_z_m=[[float(value) if np.isfinite(value) else None for value in row] for row in result])


def _collision_mesh_data(stage, scale):
    """Read authored collision meshes once, retaining each independent part."""
    from pxr import Usd, UsdGeom, UsdPhysics

    cache, vertices, triangles, audit, parts = UsdGeom.XformCache(), [], [], [], []
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Mesh) or not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        if UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is False:
            continue
        mesh = UsdGeom.Mesh(prim)
        points = np.asarray(mesh.GetPointsAttr().Get(), dtype=float)
        counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get(), dtype=int)
        indexes = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=int)
        if (points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all()
                or not len(counts) or np.any(counts != 3) or len(indexes) != 3*len(counts)
                or indexes.min() < 0 or indexes.max() >= len(points)):
            raise ValueError("Fruit evaluation requires finite triangulated collision meshes: " + str(prim.GetPath()))
        transform = np.asarray(cache.GetLocalToWorldTransform(prim), dtype=float)
        transformed = (np.c_[points, np.ones(len(points))] @ transform)[:, :3]*scale
        if not np.isfinite(transformed).all():
            raise ValueError("Collision child transform is not finite")
        vertices.append(transformed)
        triangles.append(transformed[indexes.reshape(-1, 3)])
        evidence = dict(prim_path=str(prim.GetPath()), vertex_count=len(points), triangle_count=len(counts),
                        usd_child_transform=transform.tolist(),
                        collision_approximation=UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr().Get())
        audit.append(evidence)
        parts.append(dict(vertices_m=transformed, triangles=indexes.reshape(-1, 3), provenance=evidence))
    if not vertices:
        raise ValueError("Declared fruit object has no enabled CollisionAPI triangle mesh")
    return np.concatenate(vertices), np.concatenate(triangles), audit, parts


def _collision_meshes(stage, scale):
    """Keep the existing concatenated projection/plate geometry contract."""
    return _collision_mesh_data(stage, scale)[:3]


def _support_parts(parts):
    """Compile support surfaces without bridging gaps between collision meshes.

    A convexHull approximation applies only to its own authored mesh. Other
    supported approximations preserve source triangles, including concavities.
    Coordinates already include USD child transforms and Run scale exactly once.
    """
    from scipy.spatial import ConvexHull, QhullError

    result = []
    for part in parts:
        points = np.asarray(part["vertices_m"], dtype=float)
        indexes = np.asarray(part["triangles"], dtype=np.int64)
        evidence = dict(part["provenance"])
        approximation = evidence["collision_approximation"]
        if approximation == "convexHull":
            try:
                indexes = ConvexHull(points).simplices
            except QhullError as error:
                raise ValueError("Fruit convexHull support mesh has no closed 3D hull: "
                                 + evidence["prim_path"]) from error
            method = "per_mesh_convex_hull"
        elif approximation in (None, "none", "convexDecomposition"):
            method = "authored_collision_triangles"
        else:
            raise ValueError("Unsupported fruit support collision approximation: " + str(approximation))
        evidence["support_surface_method"] = method
        result.append(dict(vertices_m=points.tolist(), triangles=indexes.tolist(), provenance=evidence))
    if not result:
        raise ValueError("Fruit support needs independent collision meshes")
    return result


def _logical_path(path, library):
    path = Path(path).resolve()
    if library is not None:
        try:
            return "asset://" + path.relative_to(Path(library).resolve()).as_posix()
        except ValueError:
            pass
    return path.name


def compile_geometry_inputs(source, *, project, source_path, asset_library=None):
    """Return plate inner boundary/support and all declared source fruit hulls."""
    from fastsim.config import load_project
    from pxr import Usd, UsdGeom
    from scipy.spatial import ConvexHull

    from .artifacts import plain, sha256

    context = load_project(source_path, project_file=project)
    definitions = source["scenario"]["scene"].get("objects", {})
    resolved = {name: context.registry.resolve(definition["use"], source.get("backend", "isaaclab"))
                for name, definition in definitions.items()}
    plate_names = [name for name, selected in resolved.items()
                   if "plate" in re.split(r"[^a-z0-9]+", selected.manifest.identity.lower())]
    if len(plate_names) != 1 or len(resolved) < 2:
        raise ValueError("Fruit evaluation needs one source-declared plate component and at least one fruit")
    plate_name, result = plate_names[0], dict(schema="mission-fruit-collision-geometry/1", fruits={})
    for name, selected in resolved.items():
        definition = definitions[name]
        scale = np.asarray(definition.get("scale", [1, 1, 1]), dtype=float)
        if scale.shape != (3,) or not np.isfinite(scale).all() or np.any(scale <= 0):
            raise ValueError("Source collision geometry needs three positive Run scale values")
        variant = plain(selected.manifest.variants[selected.variant_name])
        resource = variant.get("resources", {}).get("model")
        if not resource or not resource.get("sha256"):
            raise ValueError("Fruit geometry requires the source component's SHA-pinned model resource")
        owner = Path(selected.resource_source)
        if not owner.is_absolute():
            owner = Path(selected.manifest.source)
        model = context.resolver.resolve(resource["uri"], base_dir=owner.parent,
                                         expected_sha256=resource["sha256"])
        pinned_layers = {Path(model.local_path).resolve(): resource["sha256"]}
        # Only this component's declared USD semantic inputs are read. This is
        # not an asset inventory, dependency download or simulation preflight.
        for name_or_dependency, dependency in variant["resources"].items():
            if name_or_dependency == "model" or dependency.get("format") != "model/vnd.usd":
                continue
            resolved_dependency = context.resolver.resolve(
                dependency["uri"], base_dir=owner.parent,
                expected_sha256=dependency.get("sha256"),
            )
            if not dependency.get("sha256"):
                raise ValueError("Collision USD dependency must have an authored SHA256")
            pinned_layers[Path(resolved_dependency.local_path).resolve()] = dependency["sha256"]
        stage = Usd.Stage.Open(str(model.local_path))
        if stage is None:
            raise ValueError("Cannot read declared fruit collision USD")
        points, triangles, meshes, parts = _collision_mesh_data(stage, scale)
        used_layers = []
        for layer in sorted(stage.GetUsedLayers(), key=lambda layer: layer.identifier):
            if not layer.realPath:
                continue
            path = Path(layer.realPath).resolve()
            digest = sha256(path)
            if pinned_layers.get(path) != digest:
                raise ValueError("Composed collision USD layer lacks its declared SHA256: " + str(path))
            used_layers.append(dict(uri=_logical_path(path, asset_library), sha256=digest))
        provenance = dict(
            component_reference=definition["use"], component_identity=selected.manifest.identity,
            component_version=str(selected.manifest.version), manifest_sha256=selected.manifest.digest,
            source_model_relative_uri=resource["uri"], model_uri=_logical_path(model.local_path, asset_library),
            model_sha256=resource["sha256"], run_scale=scale.tolist(), collision_meshes=meshes,
            coordinate_frame="entity_local_after_usd_child_transforms_and_run_scale",
            stage_meters_per_unit=float(UsdGeom.GetStageMetersPerUnit(stage)), meters_per_unit_applied=False,
            geometry_source="enabled source CollisionAPI meshes; no visual bbox or metadata size substitution",
            composed_layers=used_layers,
        )
        entity = "objects." + name
        if name == plate_name:
            if any(mesh["collision_approximation"] not in (None, "none") for mesh in meshes):
                raise ValueError("Plate support evaluation requires authored triangle collision, "
                                 "not a convex approximation")
            height = float(points[:, 2].max())
            polygon, section = _section_polygon(triangles, height-_SECTION_BELOW_RIM_M)
            result["plate"] = dict(
                entity_id=entity, inner_polygon_xy_m=polygon.tolist(), rim_height_m=height,
                support_grid=_support_grid(triangles, polygon),
                collision_bounds_m=[points.min(axis=0).tolist(), points.max(axis=0).tolist()],
                provenance=dict(provenance, **section),
            )
        else:
            hull = ConvexHull(points)
            values = points[np.sort(hull.vertices)]
            result["fruits"][entity] = dict(
                collision_vertices_m=values.tolist(),
                support_parts=_support_parts(parts),
                collision_bounds_m=[points.min(axis=0).tolist(), points.max(axis=0).tolist()],
                provenance=dict(provenance, envelope="source collision 3D convex envelope; "
                                "conservative full projection"),
            )
    identity = json.dumps(result, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    result["geometry_sha256"] = hashlib.sha256(identity).hexdigest()
    return result
