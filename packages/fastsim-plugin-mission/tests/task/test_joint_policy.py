from dataclasses import replace

import pytest

from fastsim_plugin_mission.task.motions import decode_motion, encode_motion
from fastsim_plugin_mission.task.motions.joint_policy import (
    resolve_joint_motion,
    resolve_joint_policy,
    validate_held_path,
)


def test_config_lock_wins_and_uses_capture_not_a_zero_placeholder():
    policy = resolve_joint_policy({'arm': 0.3, 'finger': -0.019}, configured_locks=('finger',),
                                  unspecified_joints='free')
    assert dict(policy.held_positions) == {'finger': -0.019}
    assert policy.free_joints == ('arm',)


@pytest.mark.parametrize('targets,free', [({'finger': 0.0}, ()), ({}, ('finger',)),
                                        ({'arm': 1.0}, ('arm',))])
def test_explicit_conflicts_are_rejected(targets, free):
    with pytest.raises(ValueError, match='conflict'):
        resolve_joint_policy({'arm': 0.3, 'finger': -0.019}, configured_locks=('finger',),
                             targets=targets, free_joints=free)


def test_target_free_and_omitted_joint_have_distinct_semantics():
    policy = resolve_joint_policy({'target': 0.1, 'free': 0.2, 'omitted': 0.3},
                                  targets={'target': 0.9}, free_joints=('free',))
    assert dict(policy.targets) == {'target': 0.9}
    assert policy.free_joints == ('free',)
    assert dict(policy.held_positions) == {'omitted': 0.3}
    validate_held_path(policy, ('target', 'free', 'omitted'), ((0.1, 0.2, 0.3), (0.9, -1.0, 0.3)))
    with pytest.raises(ValueError, match='hold_current'):
        validate_held_path(policy, ('target', 'free', 'omitted'),
                           ((0.1, 0.2, 0.3), (0.5, 0.2, 0.4), (0.9, 0.2, 0.3)))


@pytest.mark.parametrize('current,kwargs', [
    ({'j': float('nan')}, {}), ({'j': 0.0}, {'targets': {'unknown': 1.0}}),
    ({'j': 0.0}, {'free_joints': ('j', 'j')}),
    ({'j': 0.0}, {'unspecified_joints': 'typo'}),
])
def test_invalid_or_missing_evidence_is_rejected(current, kwargs):
    with pytest.raises(ValueError):
        resolve_joint_policy(current, **kwargs)


def test_joint_and_goalset_use_identical_default_hold_policy():
    raw = {'name': 'move', 'kind': 'joints', "robot": "robot", 'joints': {'a': 1.0},
           'free_joints': ['b'], 'solver_profile': 'solver'}
    joint = decode_motion(raw, '$')
    goalset = decode_motion({**raw, 'joints': {}, 'goalset': {'candidates': [{'a': 1.0}]}}, '$')
    assert decode_motion(encode_motion(joint), '$') == joint
    for motion in (joint, goalset):
        rows, policy = resolve_joint_motion(motion, ('a', 'b', 'c'), (0.0, 0.2, 0.4))
        assert rows == ((1.0, 0.2, 0.4),)
        assert dict(policy.held_positions) == {'c': 0.4}
        assert policy.free_joints == ('b',)
        _, released = resolve_joint_motion(replace(motion, unspecified_joints='free'),
                                           ('a', 'b', 'c'), (0.0, 0.2, 0.4))
        assert released.free_joints == ('b', 'c')


def test_navigation_needs_explicit_axes_and_capture_does_not_follow_measurement():
    motion = decode_motion(
        {"robot": "robot", "name": "nav", "kind": "navigation", "pose": {"x": 1, "y": 0, "yaw": 0}}, "$"
    )
    current = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
    held = resolve_joint_policy(current, free_joints=motion.free_joints)
    current['x'] = 0.5
    assert held.held_positions['x'] == 0.0
    with pytest.raises(ValueError, match='hold_current'):
        validate_held_path(held, ('x', 'y', 'yaw'), ((1.0, 0.0, 0.0),))
    explicit = replace(motion, free_joints=('x', 'y', 'yaw'))
    assert decode_motion(encode_motion(explicit), '$') == explicit
    assert not resolve_joint_policy(current, free_joints=explicit.free_joints).held_positions
