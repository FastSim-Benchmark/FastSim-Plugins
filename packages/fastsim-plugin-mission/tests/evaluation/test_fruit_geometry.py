"""Geometry evidence uses collision surfaces, concave boundaries and Run units."""

import numpy as np
import pytest

from fastsim_plugin_mission.evaluation.fruit_geometry import (
    _area,
    _collision_mesh_data,
    _collision_meshes,
    _contains,
    _section_polygon,
    _support_grid,
    _support_parts,
    _vertical_heights,
)


def walls(polygon, low=0., high=.06):
    result = []
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0), strict=True):
        a0, a1 = [*a, low], [*a, high]
        b0, b1 = [*b, low], [*b, high]
        result.extend(([a0, b0, a1], [a1, b0, b1]))
    return result


def floor_surface(height=.005):
    return [[[-.18, -.14, height], [.18, -.14, height], [.18, .14, height]],
            [[-.18, -.14, height], [.18, .14, height], [-.18, .14, height]]]


def plate_surface(*, concave=True):
    inner = np.array([[-.16, -.12], [.16, -.12], [.16, .12], [.02, .12],
                      [0, .10 if concave else .12], [-.02, .12], [-.16, .12]])
    outer = np.array([[-.18, -.14], [.18, -.14], [.18, .14], [-.18, .14]])
    return inner, np.asarray(walls(inner)+walls(outer)+floor_surface())


def test_inner_rim_is_authored_closed_concave_boundary_and_never_outer_hull():
    expected, triangles = plate_surface()
    polygon, audit = _section_polygon(triangles, .055)
    assert _area(polygon) == pytest.approx(_area(expected), abs=1e-10)
    assert _contains(polygon, [0, 0])
    assert not _contains(polygon, [0, .115])  # Outside the actual inward notch.
    assert not _contains(polygon, [.17, 0])  # In the rim, inside its outer bbox.
    assert audit["inner_polygon_is_convex"] is False


def test_solid_collision_slab_is_not_misread_as_an_empty_plate():
    outer = np.array([[-.18, -.14], [.18, -.14], [.18, .14], [-.18, .14]])
    triangles = np.asarray(walls(outer)+floor_surface(.06))
    with pytest.raises(ValueError, match="no collision support below"):
        _section_polygon(triangles, .055)


def test_open_section_is_rejected_instead_of_closing_it_with_bbox_edges():
    _inner, triangles = plate_surface()
    with pytest.raises(ValueError, match="section is open"):
        _section_polygon(triangles[1:], .055)


def test_vertical_support_is_highest_triangle_and_does_not_fill_empty_space():
    low = np.array([[[0, 0, .01], [.1, 0, .02], [0, .1, .03]]])
    high = low.copy()
    high[:, :, 2] += .04
    values = _vertical_heights(np.concatenate([low, high]), np.array([[.02, .03], [.09, .09]]))
    assert values[0] == pytest.approx(.058)
    assert values[1] == -np.inf


def test_support_grid_preserves_real_slope_and_unsupported_cells():
    triangle = np.array([[[0, 0, .01], [.1, 0, .02], [0, .1, .03]]])
    grid = _support_grid(triangle, np.array([[0, 0], [.1, 0], [.1, .1], [0, .1]]), spacing=.01)
    assert grid["values_z_m"][3][2] == pytest.approx(.018)
    assert grid["values_z_m"][9][9] is None
    assert grid["spacing_xy_m"] == [.01, .01]


def test_usd_child_transforms_and_run_scale_are_applied_once_without_stage_unit_conversion():
    pxr = pytest.importorskip("pxr")
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    assert pxr is not None
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, .001)
    parent = UsdGeom.Xform.Define(stage, "/Fruit")
    parent.AddScaleOp().Set(Gf.Vec3f(1.5, 2., .5))
    mesh = UsdGeom.Mesh.Define(stage, "/Fruit/Collision")
    mesh.CreatePointsAttr([[0, 0, 0], [1000, 0, 0], [0, 1000, 1000]])
    mesh.CreateFaceVertexCountsAttr([3])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2])
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    values, triangles, audit = _collision_meshes(stage, np.array([.001, .001, .001]))
    np.testing.assert_allclose(values, [[0, 0, 0], [1.5, 0, 0], [0, 2., .5]])
    assert triangles.shape == (1, 3, 3)
    assert audit[0]["triangle_count"] == 1


def test_visual_only_or_disabled_collision_is_not_counted_as_physical_shape():
    pytest.importorskip("pxr")
    from pxr import Usd, UsdGeom, UsdPhysics

    stage = Usd.Stage.CreateInMemory()
    mesh = UsdGeom.Mesh.Define(stage, "/VisualOnly")
    mesh.CreatePointsAttr([[0, 0, 0], [1, 0, 0], [0, 1, 0]])
    mesh.CreateFaceVertexCountsAttr([3])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2])
    with pytest.raises(ValueError, match="no enabled CollisionAPI"):
        _collision_meshes(stage, np.ones(3))
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim()).CreateCollisionEnabledAttr(False)
    with pytest.raises(ValueError, match="no enabled CollisionAPI"):
        _collision_meshes(stage, np.ones(3))


def cube_mesh(stage, path, low, high, approximation):
    from pxr import UsdGeom, UsdPhysics

    x0, y0, z0 = low
    x1, y1, z1 = high
    points = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
              [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]]
    faces = [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7],
             [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5],
             [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]]
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr([3] * len(faces))
    mesh.CreateFaceVertexIndicesAttr(np.asarray(faces).reshape(-1).tolist())
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr(approximation)
    return mesh, faces


def test_support_parts_keep_separate_convex_meshes_and_do_not_bridge_empty_space():
    pytest.importorskip("pxr")
    from pxr import Usd

    stage = Usd.Stage.CreateInMemory()
    cube_mesh(stage, "/Fruit/Left", [-.10, -.04, 0], [-.02, .04, .05], "convexHull")
    cube_mesh(stage, "/Fruit/Right", [.02, -.04, 0], [.10, .04, .05], "convexHull")
    data = _collision_mesh_data(stage, np.ones(3))
    parts = _support_parts(data[3])
    assert len(parts) == 2
    triangles = np.concatenate([np.asarray(p["vertices_m"])[p["triangles"]] for p in parts])
    top = _vertical_heights(triangles, np.array([[-.06, 0], [0, 0], [.06, 0]]))
    assert top[0] == pytest.approx(.05)
    assert top[1] == -np.inf  # A whole-fruit convex hull would fill this gap.
    assert top[2] == pytest.approx(.05)
    assert {p["provenance"]["prim_path"] for p in parts} == {"/Fruit/Left", "/Fruit/Right"}
    assert all(p["provenance"]["support_surface_method"] == "per_mesh_convex_hull" for p in parts)


def test_convex_hull_support_uses_the_physics_hull_not_only_authored_faces():
    pytest.importorskip("pxr")
    from pxr import Usd, UsdGeom, UsdPhysics

    stage = Usd.Stage.CreateInMemory()
    mesh = UsdGeom.Mesh.Define(stage, "/Fruit/Collision")
    mesh.CreatePointsAttr([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]])
    mesh.CreateFaceVertexCountsAttr([3])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2])
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("convexHull")
    part = _support_parts(_collision_mesh_data(stage, np.ones(3))[3])[0]
    triangles = np.asarray(part["vertices_m"])[part["triangles"]]
    assert len(triangles) == 4
    assert _vertical_heights(triangles, np.array([[.2, .2]]))[0] == pytest.approx(.6)


@pytest.mark.parametrize("approximation", ["none", "convexDecomposition"])
def test_support_parts_preserve_source_triangle_indexes_for_non_hull_approximations(approximation):
    pytest.importorskip("pxr")
    from pxr import Usd

    stage = Usd.Stage.CreateInMemory()
    _mesh, faces = cube_mesh(stage, "/Fruit/Collision", [0, 0, 0], [1, 1, 1], approximation)
    parts = _support_parts(_collision_mesh_data(stage, np.ones(3))[3])
    assert parts[0]["triangles"] == faces
    assert parts[0]["provenance"]["collision_approximation"] == approximation
    assert parts[0]["provenance"]["support_surface_method"] == "authored_collision_triangles"


def test_support_part_transform_scale_and_shared_serialization_are_lossless():
    pytest.importorskip("pxr")
    from pxr import Gf, Usd, UsdGeom
    from fastsim_plugin_mission.evaluation.fruit import _pack_geometry, hydrate_shared_geometry

    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, .001)
    parent = UsdGeom.Xform.Define(stage, "/Fruit")
    parent.AddScaleOp().Set(Gf.Vec3f(1.5, 2., .5))
    cube_mesh(stage, "/Fruit/Collision", [0, 0, 0], [1000, 1000, 1000], "convexHull")
    parts = _support_parts(_collision_mesh_data(stage, np.full(3, .001))[3])
    points = np.asarray(parts[0]["vertices_m"])
    np.testing.assert_allclose(points.min(axis=0), [0, 0, 0])
    np.testing.assert_allclose(points.max(axis=0), [1.5, 2., .5])
    geometry = dict(plate=dict(provenance={}), fruits={"objects.fruit": dict(support_parts=parts, provenance={})})
    decoded = hydrate_shared_geometry(_pack_geometry(geometry))
    assert decoded["fruits"]["objects.fruit"]["support_parts"] == parts


def test_support_part_unknown_physics_approximation_fails_explicitly():
    part = dict(vertices_m=np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]),
                triangles=np.array([[0, 1, 2]]),
                provenance=dict(prim_path="/Fruit/Collision", collision_approximation="boundingCube"))
    with pytest.raises(ValueError, match="Unsupported fruit support collision approximation"):
        _support_parts([part])
