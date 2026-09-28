from __future__ import annotations

import os

import numpy as np
import pytest
import yaml

from fastsim_plugin_mission.task.unisolver.backends.lula.bindings import load_lula_bindings
from fastsim_plugin_mission.task.unisolver.backends.lula.segmented_trajectory import (
    SegmentedLulaTrajectory,
    time_captured_waypoints,
)


class StationarySegment:
    start_time = 0.0
    end_time = 0.103

    def __init__(self, first, last, *, bad_join=False):
        self.first, self.last = np.array(first), np.array(last)
        self.bad_join = bad_join

    def get_joint_targets(self, time):
        u = time / self.end_time
        s = 10 * u**3 - 15 * u**4 + 6 * u**5
        v = (30 * u**2 - 60 * u**3 + 30 * u**4) / self.end_time
        return self.first + (self.last - self.first) * s, (self.last - self.first) * v

    def get_joint_accelerations(self, _time):
        return np.ones_like(self.first) if self.bad_join else np.zeros_like(self.first)


class Generator:
    def __init__(self, *, failure=False, bad_join=False):
        self.calls = []
        self.failure, self.bad_join = failure, bad_join

    def compute_c_space_trajectory(self, points):
        self.calls.append(np.array(points))
        if self.failure:
            return None
        return StationarySegment(points[0], points[-1], bad_join=self.bad_join)


@pytest.mark.parametrize("bound", [-1., 1.])
def test_bound_arrival_keeps_stationary_joins_and_command_cadence(bound):
    q = np.array([[bound * .99, 0], [bound, .01], [bound, .02], [bound, .03]])
    generator = Generator()
    result = time_captured_waypoints(generator, q, ("x", "y"), {"x": (-1, 1), "y": (-1, 1)}, 1 / 60, np)
    assert isinstance(result, SegmentedLulaTrajectory)
    assert len(generator.calls) == 3
    for i, call in enumerate(generator.calls):
        np.testing.assert_array_equal(call, q[i:i + 2])
    assert result.sample_intervals == 21
    for i, boundary in enumerate(result.boundaries):
        assert boundary / result.period == pytest.approx((i + 1) * 7)
        p, v = result.get_joint_targets(boundary)
        np.testing.assert_allclose(p, q[i + 1], atol=1.e-12)
        np.testing.assert_allclose(v, 0, atol=1.e-12)
    assert result.get_joint_targets(-.1) is None
    assert result.get_joint_targets(result.end_time + .1) is None


def test_constant_held_bound_does_not_force_stops():
    q = np.array([[1, 0], [1, .01], [1, .02]])
    generator = Generator()
    result = time_captured_waypoints(generator, q, ("x", "y"), {"x": (-1, 1), "y": (-1, 1)}, 1 / 60, np)
    assert not isinstance(result, SegmentedLulaTrajectory)
    assert len(generator.calls) == 1


@pytest.mark.parametrize("fault", ["failure", "bad_join"])
def test_failed_or_nonstationary_native_segment_is_rejected(fault):
    q = np.array([[.99, 0], [1, .01], [1, .02]])
    result = time_captured_waypoints(Generator(**{fault: True}), q, ("x", "y"),
                                     {"x": (-1, 1), "y": (-1, 1)}, 1 / 60, np)
    assert result is None


@pytest.mark.skipif(not os.environ.get("FASTSIM_TEST_NATIVE_LULA"), reason="requires installed native Lula")
@pytest.mark.parametrize("waypoints", [
    [[.995, 0], [1, .005], [1, .010], [1, .015], [1, .020]],
    [[0., 0.], [.5, .1], [.99, .2], [1., .3]],
])
@pytest.mark.parametrize("sign", [-1., 1.])
def test_native_bound_arrival_and_plateau_no_longer_overshoot(tmp_path, waypoints, sign):
    urdf = tmp_path / "sliders.urdf"
    urdf.write_text('''<robot name="sliders"><link name="root"/><link name="x"/><link name="tool"/>
      <joint name="x" type="prismatic"><parent link="root"/><child link="x"/>
      <axis xyz="1 0 0"/><limit lower="-1" upper="1" velocity="1" effort="10"/></joint>
      <joint name="y" type="prismatic"><parent link="x"/><child link="tool"/>
      <axis xyz="0 1 0"/><limit lower="-1" upper="1" velocity="1" effort="10"/></joint></robot>''')
    description = {"api_version": 1.0, "cspace": ["x", "y"], "default_q": [0., 0.],
                   "acceleration_limits": [1., 1.], "jerk_limits": [4., 4.],
                   "cspace_to_urdf_rules": [], "collision_spheres": []}
    path = tmp_path / "robot.yaml"
    path.write_text(yaml.safe_dump(description))
    generator = load_lula_bindings().task_space_trajectory_generator_cls(
        robot_description_path=str(path), urdf_path=str(urdf), meters_per_stage_unit=1.0,
    )
    generator.set_c_space_velocity_limits(np.ones(2))
    generator.set_c_space_acceleration_limits(np.ones(2))
    generator.set_c_space_jerk_limits(np.full(2, 4.))
    q = np.array(waypoints) * sign
    assert generator.compute_c_space_trajectory(q) is None
    fixed = time_captured_waypoints(generator, q, ("x", "y"), {"x": (-1, 1), "y": (-1, 1)}, 1 / 60, np)
    assert isinstance(fixed, SegmentedLulaTrajectory)
    for time in np.linspace(0, fixed.end_time, 1001):
        position, velocity = fixed.get_joint_targets(time)
        assert np.max(position) <= 1 + 1.e-12 and np.min(position) >= -1 - 1.e-12
        assert np.max(np.abs(velocity)) <= 1 + 1.e-12
    for boundary in fixed.boundaries:
        position, velocity = fixed.get_joint_targets(boundary)
        assert any(np.allclose(position, point, atol=1.e-12, rtol=0) for point in q)
        np.testing.assert_allclose(velocity, 0, atol=1.e-12)


@pytest.mark.parametrize("count", [3, 4, 17, 65])
def test_failed_long_segment_can_stop_at_existing_waypoint(count):
    class RejectLong(Generator):
        def compute_c_space_trajectory(self, points):
            segment = super().compute_c_space_trajectory(points)
            return None if len(points) > 2 else segment
    q = np.column_stack((np.linspace(0, 1, count), np.linspace(0, .3, count)))
    generator = RejectLong()
    result = time_captured_waypoints(generator, q, ("x", "y"),
                                     {"x": (-1, 1), "y": (-1, 1)}, 1/60, np)
    assert result is not None
    assert len(generator.calls) == 2 * (len(q)-1)-1
    assert len(result.segments) == count - 1
    for i, boundary in enumerate(result.boundaries):
        p, v = result.get_joint_targets(boundary)
        np.testing.assert_allclose(p, q[i+1], atol=1e-12)
        np.testing.assert_allclose(v, 0, atol=1e-12)


def test_two_point_native_failure_cannot_be_subdivided():
    generator = Generator(failure=True)
    result = time_captured_waypoints(generator, [[0, 0], [.5, .1]], ("x", "y"),
                                     {"x": (-1, 1), "y": (-1, 1)}, 1/60, np)
    assert result is None
    assert len(generator.calls) == 1


def test_adaptive_recovery_rejects_nonstationary_join():
    class BadRecovery(Generator):
        def compute_c_space_trajectory(self, points):
            segment = super().compute_c_space_trajectory(points)
            return None if len(points) > 2 else segment
    generator = BadRecovery(bad_join=True)
    result = time_captured_waypoints(generator, [[0, 0], [.5, .1], [.99, .2]], ("x", "y"),
                                     {"x": (-1, 1), "y": (-1, 1)}, 1/60, np)
    assert result is None
    assert len(generator.calls) == 2
