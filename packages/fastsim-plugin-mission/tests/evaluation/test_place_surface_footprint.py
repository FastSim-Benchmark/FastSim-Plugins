"""Source ideal collision footprint binds hollow supports without live guessing."""

from dataclasses import replace

import numpy as np
import pytest

from test_place_surface import PublicGeometryFixture, atom, reader, read
from fastsim_plugin_mission.evaluation.place_surface import _Tree, _box_triangles


async def rack(*, extra_layer=False, orientation=True):
    f = PublicGeometryFixture()
    a = atom()
    a["goal_candidates"] = [dict(xyz_m=a["goal_xyz_m"], **({"quat_xyzw": [0., 0., 0., 1.]} if orientation else {}))]
    r = await reader(f, a)
    body = _box_triangles((.4, .1, .1))
    pieces = [_box_triangles((.1, .5, .1))+np.array((x, 0., 0.)) for x in (-.15, .15)]
    if extra_layer:
        pieces.extend(_box_triangles((.1, .5, .02))+np.array((x, 0., .17)) for x in (-.15, .15))
    # One immutable collision resource may contain disconnected bars/layers.
    r.meshes["g.cup"] = (r.meshes["g.cup"][0], _Tree(body))
    r.meshes["g.table"] = (r.meshes["g.table"][0], _Tree(np.concatenate(pieces)))
    return f, r


@pytest.mark.asyncio
async def test_root_over_hole_binds_real_disconnected_bar_surfaces_from_source_pose():
    f, r = await rack()
    fact = read(r, f)
    assert fact.validity == "valid" and fact.passed, fact.reason
    assert fact.gap_m == pytest.approx(.004)
    assert fact.penetration_m == 0.
    assert len(r.patches["place"][0]) == 1


@pytest.mark.asyncio
async def test_source_footprint_rejects_higher_layer_intersecting_ideal_body():
    f, r = await rack(extra_layer=True)
    fact = read(r, f)
    assert fact.validity == "valid" and fact.passed, fact.reason
    patches, _ = r.patches["place"]
    assert max(triangles.triangles[:, :, 2].max() for _, triangles in patches) == pytest.approx(.05)


@pytest.mark.asyncio
async def test_missing_authored_source_orientation_stays_unknown_instead_of_using_identity_default():
    f, r = await rack(orientation=False)
    fact = read(r, f)
    assert fact.validity == "unavailable"
    assert fact.reason == "source_goal_orientation_unavailable_for_support_footprint"


@pytest.mark.asyncio
async def test_fixed_bar_patch_does_not_switch_to_unrelated_neighbor_under_moving_body():
    f, r = await rack()
    entry, tree = r.meshes["g.table"]
    r.meshes["g.table"] = (entry, _Tree(np.concatenate((tree.triangles,
        _box_triangles((.5, .5, .1))+np.array((.8, 0., 0.))))))
    first = read(r, f)
    assert first.passed
    f.set_poses((.8, 0., .104), tick=1)
    later = read(r, f)
    assert later.validity == "valid" and not later.passed
    assert later.surface_id == first.surface_id


@pytest.mark.asyncio
async def test_hollow_patch_still_rejects_deep_real_object_penetration():
    f, r = await rack()
    assert read(r, f).passed
    f.set_poses((0., 0., .05), tick=1)
    fact = read(r, f)
    assert fact.validity == "valid" and not fact.passed
    assert fact.penetration_m > .005


def test_exact_projected_clipping_keeps_vertical_body_faces_and_tiny_off_center_triangles():
    from fastsim_plugin_mission.evaluation.place_surface import _source_footprint_gaps
    vertical = np.array((((.15, -.1, .1), (.15, .1, .1), (.15, 0., .2)),))
    support = np.array((((.149, -.001, .05), (.151, -.001, .05), (.15, .001, .05)),))
    assert _source_footprint_gaps(vertical, support)[0] == pytest.approx(.05)
