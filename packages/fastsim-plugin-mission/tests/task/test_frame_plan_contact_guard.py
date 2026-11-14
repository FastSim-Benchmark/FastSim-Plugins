"""Additional contact checks cover start/interpolated states without hiding ordinary collisions."""
from itertools import pairwise

import numpy as np
import pytest
from tests.task.test_bounded_frame_plan import factory as _factory
from tests.task.test_bounded_frame_plan import pose

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner

factory = _factory


def test_guard_sees_ordered_start_and_each_collision_sample(factory):
    backend, execution = factory()
    planner = BoundedFramePlanner(backend._robot, execution, backend.config, collision_joint_step=.001)
    seen = []
    def guard(q):
        seen.append(q.copy())
        return 'contact_deepened' if q[0] > .015 else None
    result = planner.plan(backend._robot.q0, ({'tool_a': pose(.1)},), (), {}, state_guard=guard)
    assert not result.success and result.status == 'contact_deepened'
    assert len(seen) == result.collision_samples and seen[0][0] == 0.
    assert all(0 <= b[0]-a[0] <= .001000001 for a,b in pairwise(seen))
    np.testing.assert_allclose(backend._robot.positions(backend._robot.q0)['slide_a'], 0.)
    np.testing.assert_allclose(backend._robot.pose('tool_a').translation, [0., 0., 0.])


def test_guard_exception_restores_planner_and_solver(factory):
    backend, execution = factory()
    planner = BoundedFramePlanner(backend._robot, execution, backend.config)
    def guard(q):
        raise RuntimeError('invalid capture')
    with pytest.raises(RuntimeError, match='invalid capture'):
        planner.plan(backend._robot.q0, ({'tool_a': pose(.1)},), (), {}, state_guard=guard)
    assert planner.plan(backend._robot.q0, ({'tool_a': pose(.1)},), (), {}).success


def test_noncallable_guard_refused(factory):
    backend, execution = factory()
    with pytest.raises(ValueError, match='callable'):
        BoundedFramePlanner(backend._robot, execution, backend.config).plan(
            backend._robot.q0, ({'tool_a': pose(.1)},), (), {}, state_guard=1)
