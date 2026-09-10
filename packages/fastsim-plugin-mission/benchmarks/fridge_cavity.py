"""Check source triangle resources through Mission's actual mesh adapter.

This is an asset-derived resource fixture, not a live FastSim capture or a
physics success test. It compares surface clearance with the removed mesh hull.
"""

import argparse
import asyncio
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace as NS

import coal
import numpy as np
import pinocchio as pin
from fastsim.api.geometry import GeometryDType, GeometryRepresentation, MeshResourceSchema
from fastsim_wholebody_qp.model import distance
from pxr import Usd, UsdGeom, UsdPhysics

from fastsim_plugin_mission._wholebody_fastsim import WholeBodyCapture


async def shape(vertices, triangles, representation):
    data = vertices.tobytes() + triangles.tobytes()
    schema = MeshResourceSchema(GeometryDType.FLOAT64, vertices.shape, GeometryDType.UINT32, triangles.shape)
    resource = NS(descriptor=NS(schema=schema, units='m', byte_size=len(data)),
                  read=lambda offset, length: data[offset:offset + length], close=lambda: None)

    async def resolve(_ref):
        return resource

    lease = NS(view=NS(geometry_resources=(NS(geometry_id='mesh'),)), resolve_resource=resolve)
    entry = NS(inline=None, geometry_id='mesh', representation=representation, scale_xyz=(1, 1, 1),
               sha256=hashlib.sha256(data).hexdigest())
    capture = object.__new__(WholeBodyCapture)
    return (await capture._shape(lease, entry))[0][1]


async def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--asset', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    stage = Usd.Stage.Open(str(args.asset))
    units = UsdGeom.GetStageMetersPerUnit(stage)
    report = {'scope': __doc__, 'asset_sha256': hashlib.sha256(args.asset.read_bytes()).hexdigest(), 'meshes': []}
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh) or not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        mesh = UsdGeom.Mesh(prim)
        assert set(mesh.GetFaceVertexCountsAttr().Get()) == {3}
        vertices = np.asarray(mesh.GetPointsAttr().Get(), dtype='<f8') * units
        triangles = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype='<u4').reshape(-1, 3)
        raw = await shape(vertices, triangles, GeometryRepresentation.TRIANGLE_MESH)
        hull = await shape(vertices, triangles, GeometryRepresentation.CONVEX_MESH)
        assert isinstance(raw, coal.BVHModelOBBRSS)
        sphere = coal.Sphere(.01)
        lower, upper = vertices.min(0), vertices.max(0)
        points = np.vstack(((lower + upper)/2, np.random.default_rng(913).uniform(lower, upper, (128, 3))))
        comparisons = []
        for point in points:
            pose = pin.SE3(np.eye(3), point)
            d = distance(sphere, pose, raw, pin.SE3.Identity())[0]
            old = distance(sphere, pose, hull, pin.SE3.Identity())[0]
            if d > .01 and old < 0:
                comparisons.append({'point_local_m': point.tolist(), 'mesh_surface_gap_m': d, 'hull_gap_m': old})
        entry = {'path': str(prim.GetPath()), 'triangles': len(triangles),
                 'empty_points_rejected_by_hull': len(comparisons),
                 'example': max(comparisons, key=lambda p: p['mesh_surface_gap_m']) if comparisons else None}
        report['meshes'].append(entry)
        print(json.dumps(entry), flush=True)
    body = next(item for item in report['meshes'] if item['path'].endswith('_Body'))
    assert body['empty_points_rejected_by_hull'] > 0
    args.output.write_text(json.dumps(report, indent=2))


if __name__ == '__main__':
    asyncio.run(main())
