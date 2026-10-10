from dataclasses import replace

import numpy as np
import pytest

from fastsim_plugin_mission.navigation_timing import parameterize_navigation
from fastsim_plugin_mission.trajectory import JointLimits, SE2Segment, SE2TrajectoryRequest, TrajectoryError


def request(**kwargs):
    segment = SE2Segment((0., 0., 0.), 10., 0., 0., 20)
    return SE2TrajectoryRequest(
        waypoints=tuple(segment.position(i / 20) for i in range(21)),
        segments=(segment,),
        limits=(JointLimits("x", "m", .5, .8, 2.), JointLimits("y", "m", .5, .8, 2.),
                JointLimits("yaw", "rad", .8, 1.2, 3.)),
        sample_period_s=1 / 60, max_duration_s=100, **kwargs,
    )


@pytest.mark.parametrize("budget,divisor", [(4096, 1), (800, 2), (400, 4)])
def test_retimes_and_reserves_hold_without_relaxing_limits(budget, divisor):
    source = request(max_samples=budget)
    result = parameterize_navigation(source, .2)
    period = divisor / 60
    assert np.diff(result.times_s) == pytest.approx(period)
    assert len(result.times_s) <= budget
    assert result.duration_s <= source.max_duration_s
    assert result.positions[-1] == source.waypoints[-1]
    assert result.positions[-1] == result.positions[-2]
    for index, limit in enumerate(source.limits):
        assert max(abs(v[index]) for v in result.velocities) <= limit.max_velocity + 1e-9
        assert max(abs(v[index]) for v in result.accelerations) <= limit.max_acceleration + 1e-9
        assert max(abs(v) for v in np.diff(np.array(result.accelerations)[:, index]) / period) <= limit.max_jerk + 1e-9


def test_duration_exhaustion_is_not_retried(monkeypatch):
    calls = []
    def fail(candidate):
        calls.append(candidate)
        raise TrajectoryError("BUDGET_EXCEEDED", "duration exhausted")
    monkeypatch.setattr("fastsim_plugin_mission.navigation_timing.parameterize_se2", fail)
    with pytest.raises(TrajectoryError, match="duration exhausted"):
        parameterize_navigation(request(), .2)
    assert len(calls) == 1


def test_impossible_frame_budget_remains_rejected():
    with pytest.raises(TrajectoryError, match="BUDGET_EXCEEDED"):
        parameterize_navigation(request(max_samples=2), .2)


@pytest.mark.parametrize("hold", [-1., float("nan"), float("inf")])
def test_invalid_hold_rejected(hold):
    with pytest.raises(TrajectoryError, match="INVALID_INPUT"):
        parameterize_navigation(request(), hold)


def test_hold_duration_budget_rejected():
    with pytest.raises(TrajectoryError, match="duration budget"):
        parameterize_navigation(replace(request(), max_duration_s=.1), .2)
