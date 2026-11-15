"""Prepared topology retains the complete, freshly evaluated pair policy."""
from itertools import product

import numpy as np
import pytest

from fastsim_plugin_mission.task.motions.bounded_frame_plan import _aabb_separated
from fastsim_plugin_mission.task.motions.contact_exit_geometry import _indexed_separation
from fastsim_plugin_mission.task.motions.contact_exit_guard import UnilateralContactGuard


def box(low, high, scale=1.):
    return np.asarray(low, dtype=float), np.asarray(high, dtype=float), scale


def test_indexed_bound_matches_original_including_unbounded_and_roundoff():
    rng = np.random.default_rng(4878)
    bounds = [None]
    for _ in range(19):
        low = rng.uniform(-2., 2., size=3)
        bounds.append(box(low, low+rng.uniform(0., .5, size=3), 3.))
    bounds += [box([0., 0., 0.], [0., 0., 0.]),
               box([.005, 0., 0.], [.005, 0., 0.]),
               box([.005+1e-15, 0., 0.], [.005+1e-15, 0., 0.]),
               box([1e100, 0., 0.], [1e100, 0., 0.], 1e100)]
    pairs = np.asarray(list(product(range(len(bounds)), repeat=2)), dtype=np.intp)
    expected = _aabb_separated(tuple(bounds[i] for i, _ in pairs),
                               tuple(bounds[j] for _, j in pairs), .005)
    np.testing.assert_array_equal(_indexed_separation(bounds, bounds, pairs, .005), expected)
    assert not _indexed_separation(bounds, bounds, pairs, .005)[0]


def test_indexed_bound_recomputes_moved_obstacle_and_crosses_chunk_boundary():
    robot = [box([0., 0., 0.], [1., 1., 1.])]
    far = [box([2., 0., 0.], [3., 1., 1.])]
    touching = [box([1., 0., 0.], [2., 1., 1.])]
    pairs = np.zeros((65537, 2), dtype=np.intp)
    assert _indexed_separation(robot, far, pairs, .005).all()
    assert not _indexed_separation(robot, touching, pairs, .005).any()
    assert _indexed_separation([], [], pairs[:0], .005).shape == (0,)


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), True, '0.02'])
def test_complete_guard_rechecks_even_last_ordinary_value_atomically(bad):
    contact = ('finger', 'button')
    values = {contact: -.001, **{('arm', f'wall/{i}'): .02 for i in range(100)}}
    guard = UnilateralContactGuard(values, frozenset({contact}))
    proposal = dict(values)
    proposal[contact] = .006
    proposal[('arm', 'wall/99')] = bad
    with pytest.raises(ValueError, match='finite'):
        guard.validate(proposal)
    assert not guard.all_contacts_clear
    guard.validate(values)
    # A caller cannot mutate the prepared identity inventory through its input.
    values.pop(('arm', 'wall/99'))
    with pytest.raises(ValueError, match='inventory'):
        guard.fork().validate(values)


def test_reordered_mapping_and_forks_keep_independent_best_separation():
    contact, other = ('finger', 'button'), ('arm', 'wall')
    values = {contact: -.001, other: .02}
    measured = UnilateralContactGuard(values, frozenset({contact}))
    proposed = measured.fork()
    proposed.validate({other: .02, contact: .006})
    assert proposed.all_contacts_clear and not measured.all_contacts_clear
    measured.validate({other: .02, contact: -.0005})
    with pytest.raises(ValueError, match='deepened'):
        measured.validate(values)
    with pytest.raises(ValueError, match='outside an active contact'):
        proposed.validate(values)
