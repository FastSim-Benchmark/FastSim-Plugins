"""Derive the 2b receiving regions from the source scene076 collision fixtures."""

from pathlib import Path

import numpy as np

from .artifacts import plain
from .fruit_geometry import _collision_mesh_data

SHELF = '/Environment/task_dishwasher/Dimensions/Source/Frame/Source/Dishwasher002_Shelf1'
BASKET = '/Environment/task_filter_basket'


def compile_2b_regions(raw, atoms, *, source, project, model_profile=False):
    from fastsim.config import load_project
    from pxr import Usd, UsdGeom, UsdPhysics
    from scipy.spatial import ConvexHull

    scene = raw['scenario']['scene']
    ctx = load_project(source, project_file=project)
    backend = raw.get('backend', 'isaaclab')

    def component(definition):
        bound = ctx.registry.resolve(definition['use'], backend)
        resource = plain(bound.manifest.variants[bound.variant_name])['resources']['model']
        if not resource.get('sha256'):
            raise ValueError('2b fixture and object models must have content hashes')
        model = ctx.resolver.resolve(resource['uri'], base_dir=Path(bound.manifest.source).parent,
                                     expected_sha256=resource['sha256'])
        stage = Usd.Stage.Open(str(model.local_path))
        if stage is None:
            raise ValueError(f'Unable to open the bound collision USD for {definition["use"]}')
        return stage, dict(component_reference=definition['use'], model_sha256=resource['sha256'],
                           manifest_sha256=bound.manifest.digest)

    environment = scene['environment']
    if model_profile and (environment.get('pose') or not environment.get('static')):
        raise ValueError('Model receiving regions require a static identity environment')
    if environment.get('scale', [1, 1, 1]) != [1, 1, 1]:
        raise ValueError('2b receiving regions require the source environment scale')
    stage, target = component(environment)
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'proxy', 'render'])

    def bounds(path):
        prim = stage.GetPrimAtPath(path)
        if not prim.IsValid() or not prim.HasAPI(UsdPhysics.CollisionAPI):
            raise ValueError(f'2b source fixture lacks collision geometry at {path}')
        extent = bbox.ComputeWorldBound(prim).ComputeAlignedRange()
        return np.asarray(extent.GetMin()), np.asarray(extent.GetMax())

    shelf_lo, shelf_hi = bounds(SHELF)
    walls = ('North', 'South', 'West', 'East')
    grids = ('GridX0', 'GridY0')
    if model_profile:
        grids = tuple(str(prim.GetName()) for prim in stage.GetPrimAtPath(BASKET).GetChildren()
                      if str(prim.GetName()).startswith(('GridX', 'GridY')))
        if len(grids) != 40:
            raise ValueError('Expected 40 source filter-basket collision grid parts')
    parts = {key: bounds(f'{BASKET}/{key}') for key in (*walls, *grids)}
    basket_lo = [parts['North'][1][0], parts['West'][1][1],
                 max(parts[key][1][2] for key in grids)]
    basket_hi = [parts['South'][0][0], parts['East'][0][1],
                 min(parts[key][1][2] for key in ('North', 'South', 'West', 'East'))]
    fixtures = {
        'place_plate_rack_slot': (SHELF, shelf_lo, shelf_hi, [SHELF]),
        'place_cup_filter_basket': (BASKET, basket_lo, basket_hi, [f'{BASKET}/{key}' for key in parts]),
    }
    regions = {}
    for atom in atoms:
        if atom['id'] not in fixtures:
            continue
        path, low, high, colliders = fixtures[atom['id']]
        object_id = atom['object_entity_id']
        definition = scene['objects'][object_id.removeprefix('objects.')]
        usd, obj = component(definition)
        vertices, triangles, *_ = _collision_mesh_data(usd, np.asarray(definition.get('scale', [1, 1, 1]), float))
        area = np.linalg.norm(np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]), axis=1) / 2
        if area.sum() <= 0:
            raise ValueError(f'No collision surface for {object_id}')
        samples = np.searchsorted(np.cumsum(area) / area.sum(), (np.arange(512) + .5) / 512)
        regions[atom['id']] = dict(
            object_entity_id=object_id, target_entity_id='environment', target_link=None if model_profile else path.rsplit('/', 1)[1],
            min_xyz_m=np.asarray(low).tolist(), max_xyz_m=np.asarray(high).tolist(), minimum_inside_fraction=.5,
            projection_policy='gravity_xy_and_floor_height/1', below_floor_tolerance_m=.005,
            object_points_m=triangles[samples].mean(axis=1).tolist(),
            object_hull_points_m=vertices[ConvexHull(vertices).vertices].tolist(),
            provenance=dict(object=obj, target=target, target_prim=path, collider_prims=colliders,
                            region_authority='source_scene076_receiving_collision_geometry',
                            reference_frame='environment root'),
        )
    return regions


def verify_2a_tabletop(raw, atoms, *, source, project):
    """Bind the two authored table goals to the composed scene006 tabletop."""
    from fastsim.config import load_project
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    from .place_surface import _ray_heights

    environment = raw['scenario']['scene']['environment']
    if environment.get('pose') or environment.get('scale', [1, 1, 1]) != [1, 1, 1]:
        raise ValueError('Scene006 tabletop must be in the identity environment frame')
    ctx = load_project(source, project_file=project)
    bound = ctx.registry.resolve(environment['use'], raw.get('backend', 'isaaclab'))
    resources = plain(bound.manifest.variants[bound.variant_name])['resources']
    model, = (resource for resource in resources.values() if resource.get('role') == 'simulation')
    digest = model['sha256']
    path = ctx.resolver.resolve(model['uri'], base_dir=Path(bound.manifest.source).parent,
                                expected_sha256=digest).local_path
    stage = Usd.Stage.Open(str(path))
    table = '/Root/Environment/Source/living_dining_room_1/dining_table_and_chairs/diningtable001/tabletop/geometry'
    prim = stage.GetPrimAtPath(table)
    if not prim or not prim.HasAPI(UsdPhysics.CollisionAPI) or not UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get():
        raise ValueError('Source dining table has no enabled tabletop collider')
    mesh = UsdGeom.Mesh(prim)
    transform = UsdGeom.XformCache().GetLocalToWorldTransform(prim)
    points = np.asarray([tuple(transform.Transform(Gf.Vec3d(*p))) for p in mesh.GetPointsAttr().Get()])
    triangles = []
    indices = mesh.GetFaceVertexIndicesAttr().Get()
    offset = 0
    for size in mesh.GetFaceVertexCountsAttr().Get():
        face = indices[offset:offset + size]
        triangles.extend((face[0], face[i], face[i + 1]) for i in range(1, size - 1))
        offset += size
    geometry = points[np.asarray(triangles)]
    bindings = []
    for atom in atoms:
        if atom['kind'] != 'place':
            continue
        goal = atom['goal_xyz_m']
        hits = _ray_heights(geometry, goal[:2])
        heights = hits[np.isfinite(hits)]
        if not len(heights) or abs(goal[2] - max(heights)) > .005:
            raise ValueError(f"Source goal {atom['id']} does not bind the actual tabletop")
        bindings.append(dict(atomic_id=atom['id'], goal_m=goal, table_top_m=float(max(heights))))
    return dict(prim=table, model_sha256=digest, goals=bindings)
