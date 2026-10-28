"""Batched exact triangle math remains equivalent to the scalar reference."""

import math

import numpy as np
import pytest

from fastsim_plugin_mission.evaluation.place_surface import (
    _point_triangle, _point_triangle_batch, _triangle_pair, _triangle_pairs_batch, _Tree, _closest,
)


def test_vectorized_point_regions_include_vertex_edge_face_and_degenerate_cases():
    rng = np.random.default_rng(428)
    triangles = rng.normal(size=(500, 3, 3))
    triangles[:4] = np.array([((0., 0., 0.), (1., 0., 0.), (0., 1., 0.)),
                              ((0., 0., 0.), (0., 0., 0.), (0., 0., 0.)),
                              ((0., 0., 0.), (1., 0., 0.), (2., 0., 0.)),
                              ((0., 0., 0.), (1., 0., 0.), (0., 1e-14, 0.))])
    points = rng.normal(size=(500, 3))
    expected = np.array([_point_triangle(p, t) for p, t in zip(points, triangles)])
    assert _point_triangle_batch(points, triangles) == pytest.approx(expected, abs=2e-12)


@pytest.mark.parametrize("kind", ["random", "parallel", "crossing", "thin", "degenerate"])
def test_single_triangle_batch_preserves_scalar_distance_and_witness(kind):
    rng = np.random.default_rng(168)
    for _ in range(15):
        first = rng.normal(size=(3, 3))
        second = rng.normal(size=(3, 3))+np.array((4., 0., 0.))
        if kind == "parallel":
            first = np.array(((0., 0., 0.), (1., 0., 0.), (0., 1., 0.)))
            second = first+np.array((.1, .1, .2))
        elif kind == "crossing":
            first = np.array(((0., 0., 0.), (1., 0., 0.), (0., 1., 0.)))
            second = np.array(((.2, .2, -1.), (.2, .2, 1.), (.8, .2, 1.)))
        elif kind == "thin":
            first[:, 1] *= 1e-12
        elif kind == "degenerate":
            first[:] = first[0]
        expected = _triangle_pair(first, second)
        actual = _triangle_pairs_batch(first[None], second[None])
        assert actual[0] == pytest.approx(expected[0], abs=1e-11)
        assert actual[1] == pytest.approx(expected[1], abs=1e-10)
        assert actual[2] == pytest.approx(expected[2], abs=1e-10)
        assert np.linalg.norm(actual[1]-actual[2]) == pytest.approx(actual[0], abs=1e-11)


def test_eight_by_eight_leaf_minimum_and_bvh_match_scalar_reference():
    rng = np.random.default_rng(65)
    for _ in range(8):
        first, second = rng.normal(size=(8, 3, 3)), rng.normal(size=(8, 3, 3))+np.array((8., 0., 0.))
        reference = min((_triangle_pair(a, b) for a in first for b in second), key=lambda value: value[0])
        batch = _triangle_pairs_batch(first, second)
        bvh = _closest(_Tree(first), (np.eye(3), np.zeros(3)), _Tree(second), (np.eye(3), np.zeros(3)))
        for actual in (batch, bvh):
            assert actual[0] == pytest.approx(reference[0], abs=1e-11)
            assert actual[1] == pytest.approx(reference[1], abs=1e-10)
            assert actual[2] == pytest.approx(reference[2], abs=1e-10)
