"""Dense samples retain ordinary collisions, immutable evidence and atomic history."""
from dataclasses import FrozenInstanceError, replace

import numpy as np
import pytest
from tests.task.test_bounded_frame_plan import factory as _factory
from tests.task.test_contact_exit_playback import prepared

from fastsim_plugin_mission.task.motions._contact_exit_distances import _DistanceInventory, _DistanceSample
from fastsim_plugin_mission.task.motions.contact_exit_geometry import ContactExitGeometry
from fastsim_plugin_mission.task.motions.contact_exit_guard import UnilateralContactGuard

factory = _factory
CONTACT = ('finger', 'button')


def inventory():
    return _DistanceInventory((CONTACT, *(('robot/arm', f'world/{i}') for i in range(8192))))


def test_sample_evidence_cannot_change_after_admission():
    topology = inventory()
    source = np.full(len(topology.pairs), .02)
    sample = _DistanceSample(topology, source)
    source[-1] = -.1
    assert sample[topology.pairs[-1]] == .02
    with pytest.raises(ValueError):
        sample._values.setflags(write=True)
    with pytest.raises(FrozenInstanceError):
        sample.inventory = inventory()
    with pytest.raises(TypeError):
        topology.indices[CONTACT] = 1
    with pytest.raises(FrozenInstanceError):
        topology.pairs = ()


@pytest.mark.parametrize('bad', [np.nan, np.inf, -np.inf])
def test_even_the_last_distance_is_rechecked_each_sample(bad):
    topology = inventory()
    values = np.full(len(topology.pairs), .02)
    values[-1] = bad
    with pytest.raises(ValueError, match='finite'):
        _DistanceSample(topology, values)


@pytest.mark.parametrize('bad', [np.array([True]), np.array([[.02]]), np.array(['.02']), [.02]])
def test_invalid_numeric_inventory_is_not_coerced_into_evidence(bad):
    with pytest.raises(ValueError, match='finite'):
        _DistanceSample(_DistanceInventory((CONTACT,)), bad)


@pytest.mark.parametrize('pairs', [(), (CONTACT, CONTACT), (('finger', ' '),), [CONTACT]])
def test_invalid_or_mutable_identity_inventory_is_rejected(pairs):
    with pytest.raises(ValueError):
        _DistanceInventory(pairs)


def test_dense_and_mapping_have_identical_guards_including_atomic_rejections():
    topology = inventory()
    values = np.full(len(topology.pairs), .02)
    values[0] = -.001
    dense = UnilateralContactGuard(_DistanceSample(topology, values), frozenset({CONTACT}))
    plain = UnilateralContactGuard(dict(zip(topology.pairs, values.tolist(), strict=True)), frozenset({CONTACT}))
    proposals = [(-.0005, .02), (.006, -.01), (-.0006, .02), (.004, .02), (.006, .02), (.004, .02)]
    for gap, ordinary in proposals:
        values[0], values[-1] = gap, ordinary
        outcomes = []
        for guard, sample in [(dense, _DistanceSample(topology, values)),
                              (plain, dict(zip(topology.pairs, values.tolist(), strict=True)))]:
            try:
                guard.validate(sample)
                outcomes.append(None)
            except ValueError as error:
                outcomes.append(str(error))
        assert outcomes[0] == outcomes[1]
        assert dense._last == plain._last and dense._separated == plain._separated
    assert dense.all_contacts_clear


def test_foreign_equal_keys_are_checked_and_missing_pair_is_rejected():
    topology = inventory()
    values = np.full(len(topology.pairs), .02)
    values[0] = -.001
    guard = UnilateralContactGuard(_DistanceSample(topology, values), frozenset({CONTACT}))
    other = _DistanceInventory(tuple(reversed(topology.pairs)))
    guard.validate(_DistanceSample(other, values[::-1]))
    with pytest.raises(ValueError, match='inventory'):
        guard.validate(_DistanceSample(_DistanceInventory((CONTACT,)), values[:1]))


@pytest.mark.parametrize('kind', ['held', 'limit', 'budget'])
def test_complete_contact_callback_retains_original_noncollision_gates(factory, kind):
    playback, obstacles = prepared(factory)
    start = playback.robot.q0.copy()
    end = start.copy()
    held = {}
    if kind == 'held':
        held = {'slide_b': 0.}
        end[1] = .01
        expected = 'held_position_mismatch'
    elif kind == 'limit':
        end[0] = -1.1
        expected = 'joint_limit'
    else:
        end[0] = -.03
        playback.planner.max_collision_samples = 2
        expected = 'collision_sample_budget'
    assert expected in playback._segment(start, end, obstacles, held)
    np.testing.assert_allclose(playback.robot.pose('tool_a').translation, np.zeros(3))


def test_complete_callback_rejects_real_world_collision_between_clear_endpoints(factory):
    from tests.task.test_bounded_frame_plan import Obstacle, coal, pose

    playback, obstacles = prepared(factory)
    blocker = Obstacle('intermediate', coal.Sphere(.002), pose(-.04))
    geometry = ContactExitGeometry(playback.robot, (*obstacles, blocker), ('button',), ('tool_a',), playback.config)
    playback.plan = replace(playback.plan, geometry=geometry)
    start = playback.robot.q0.copy()
    playback.measured_guard = geometry.start_guard(start)
    end = start.copy()
    end[0] = -.08
    assert geometry.distances(start)[('robot/tool_a_0', 'world/intermediate')] >= geometry.clearance
    assert geometry.distances(end)[('robot/tool_a_0', 'world/intermediate')] >= geometry.clearance
    with pytest.raises(ValueError, match='outside an active contact'):
        playback._segment(start, end, (*obstacles, blocker), {})
    np.testing.assert_allclose(playback.robot.pose('tool_a').translation, np.zeros(3))
