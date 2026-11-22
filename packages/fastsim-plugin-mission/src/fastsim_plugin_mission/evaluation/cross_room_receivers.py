"""Bind scene076 regions using the 3b fixtures’ actual collision geometry."""

from pathlib import Path

import numpy as np

from .artifacts import plain
from .fruit_geometry import _collision_mesh_data

SHELF = '/Environment/task_dishwasher/Dimensions/Source/Frame/Source/Dishwasher002_Shelf1'
BASKET = '/Environment/task_filter_basket'


def compile_receiving_regions(raw, atoms, *, source, project):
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
            raise ValueError('3b fixture and object models must have content hashes')
        model = ctx.resolver.resolve(resource['uri'], base_dir=Path(bound.resource_source).parent,
                                     expected_sha256=resource['sha256'])
        stage = Usd.Stage.Open(str(model.local_path))
        if stage is None:
            raise ValueError(f'Unable to open the bound collision USD for {definition["use"]}')
        return stage, dict(component_reference=definition['use'], model_sha256=resource['sha256'],
                           manifest_sha256=bound.manifest.digest)

    environment = scene['environment']
    if environment.get('scale', [1, 1, 1]) != [1, 1, 1]:
        raise ValueError('3b receiving regions require the source environment scale')
    stage, target = component(environment)
    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'proxy', 'render'])

    def bounds(path):
        prim = stage.GetPrimAtPath(path)
        if not prim.IsValid() or not prim.HasAPI(UsdPhysics.CollisionAPI):
            raise ValueError(f'3b source fixture lacks collision geometry at {path}')
        extent = bbox.ComputeWorldBound(prim).ComputeAlignedRange()
        return np.asarray(extent.GetMin()), np.asarray(extent.GetMax())

    shelf_lo, shelf_hi = bounds(SHELF)
    parts = {key: bounds(f'{BASKET}/{key}') for key in ('North', 'South', 'West', 'East', 'GridX0', 'GridY0')}
    walls = [parts[name] for name in ('North', 'South', 'West', 'East')]
    basket_lo, basket_hi = [], []
    for axis in (0, 1):
        opposing = sorted(
            (bound for bound in walls if np.argmin((bound[1] - bound[0])[:2]) == axis),
            key=lambda bound: bound[0][axis],
        )
        if len(opposing) != 2 or opposing[0][1][axis] >= opposing[1][0][axis]:
            raise ValueError(f'Basket has no opposing inner walls on axis {axis}')
        basket_lo.append(opposing[0][1][axis])
        basket_hi.append(opposing[1][0][axis])
    basket_lo.append(max(parts[key][1][2] for key in ('GridX0', 'GridY0')))
    basket_hi.append(min(bound[1][2] for bound in walls))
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
            object_entity_id=object_id, target_entity_id='environment', target_link=path.rsplit('/', 1)[1],
            min_xyz_m=np.asarray(low).tolist(), max_xyz_m=np.asarray(high).tolist(), minimum_inside_fraction=.5,
            projection_policy='gravity_xy_and_floor_height/1', below_floor_tolerance_m=.005,
            object_points_m=triangles[samples].mean(axis=1).tolist(),
            object_hull_points_m=vertices[ConvexHull(vertices).vertices].tolist(),
            provenance=dict(object=obj, target=target, target_prim=path, collider_prims=colliders,
                            region_authority='source_scene076_receiving_collision_geometry',
                            reference_frame='environment root'),
        )
    return regions
