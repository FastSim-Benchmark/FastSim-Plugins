"""Continuous playback and the retained legacy safety horizon use separate grids."""

import pytest
from tests.task import test_entry_reference_period_contract as contract
from tests.task import test_timed_joint_path as timing

from fastsim_plugin_mission.plugin import MissionPlugin, PluginContractError
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath

np = timing.np
setup = timing.setup
scene = contract.scene
release_scene = contract.release_scene
serial_scene = contract.serial_scene
shared_carrier_scene = contract.shared_carrier_scene
host_execution = contract.host_execution


@pytest.mark.parametrize("policy", ["exact", "accumulate"])
@pytest.mark.parametrize("dt,hz,rate,lower,upper", [
    (.1, 60., 60., .1, .2),
    (.07, 60., 10., .1, 8/60),
    (.101, 60., 60., 7/60, .2),
    (.1, 60., 6., 10/60, .2),
])
def test_host_lower_playback_and_original_upper_are_legal_ticks(policy, dt, hz, rate, lower, upper):
    values = dict(physics_hz=hz, rate_policy=policy, max_command_rate_hz=rate)
    playback = MissionPlugin._select_continuous_entry_reference_period(dt, **values)
    legacy = MissionPlugin._select_entry_reference_period(dt, **values)
    assert playback == pytest.approx(lower) and legacy == pytest.approx(upper)
    assert playback*hz == pytest.approx(round(playback*hz))
    assert legacy*hz == pytest.approx(round(legacy*hz))
    assert dt <= playback <= legacy <= 2*dt
    assert playback >= 1/rate


@pytest.mark.parametrize("field,value", [
    ("dt", True), ("dt", 0.), ("physics_hz", None), ("physics_hz", float("nan")),
    ("physics_hz", -60.), ("max_command_rate_hz", float("inf")),
    ("max_command_rate_hz", 0.), ("rate_policy", "unknown"),
])
def test_lower_grid_rejects_invalid_authoritative_clock(field, value):
    values = dict(dt=.1, physics_hz=60., rate_policy="exact", max_command_rate_hz=60.)
    values[field] = value
    with pytest.raises(PluginContractError, match="valid clock"):
        MissionPlugin._select_continuous_entry_reference_period(**values)


@pytest.mark.parametrize("dt,hz,rate", [(.01, 30., 60.), (.1, 60., 4.)])
def test_lower_grid_does_not_invent_a_tick_when_interval_is_empty(dt, hz, rate):
    with pytest.raises(PluginContractError, match="no legal physics tick"):
        MissionPlugin._select_continuous_entry_reference_period(
            dt, physics_hz=hz, rate_policy="exact", max_command_rate_hz=rate,
        )


def curved_plan(robot):
    return timing.plan(timing.q_at(robot, jaw=.01),
                       timing.q_at(robot, slide=.04, yaw=.02, jaw=.01),
                       timing.q_at(robot, slide=.08, yaw=.05, jaw=.01))


def test_dense_continuous_grid_preserves_both_old_certificate_bounds(setup):
    robot, config, limits = setup
    plan = curved_plan(robot)
    fine = TimedJointPath(robot, plan, limits, config)
    legacy = TimedJointPath._with_reference_period(
        robot, plan, limits, config, reference_period_s=2*config.dt,
    )
    path = TimedJointPath._with_continuous_reference(
        robot, plan, limits, config, reference_period_s=config.dt,
        legacy_reference_period_s=2*config.dt,
    )
    assert path._reference_period_s == config.dt
    assert path._legacy_reference_period_s == 2*config.dt
    assert path._requires_activation and path._activation_time_s is None
    assert path._certificate_motion_steps >= max(fine.sample_count, legacy._certificate_motion_steps)
    assert path._certificate_motion_steps*config.dt+1e-12 >= path._reference_duration_s
    assert path._reference_duration_s == pytest.approx(path.sample_count*config.dt)
    assert path._tracking_tolerance == fine._tracking_tolerance == .004
    assert path._tracking_timeout == fine._tracking_timeout == max(5., 100*config.dt)
    assert all(robot.positions(q)["jaw"] == .01 and not q.flags.writeable for q in path.configurations)


def test_omitted_legacy_grid_keeps_the_existing_private_default(setup):
    robot, config, limits = setup
    plan = curved_plan(robot)
    default = TimedJointPath._with_continuous_reference(
        robot, plan, limits, config, reference_period_s=2*config.dt,
    )
    explicit = TimedJointPath._with_continuous_reference(
        robot, plan, limits, config, reference_period_s=2*config.dt,
        legacy_reference_period_s=2*config.dt,
    )
    assert default._legacy_reference_period_s == 2*config.dt
    assert default._certificate_motion_steps == explicit._certificate_motion_steps
    for first, second in zip(default.configurations, explicit.configurations, strict=True):
        np.testing.assert_array_equal(first, second)


@pytest.mark.parametrize("legacy", [True, float("nan"), .025, .15])
def test_invalid_separate_certificate_period_cannot_construct_a_curve(setup, legacy):
    robot, config, limits = setup
    with pytest.raises(ValueError, match="legacy reference period"):
        TimedJointPath._with_continuous_reference(
            robot, curved_plan(robot), limits, config,
            reference_period_s=config.dt, legacy_reference_period_s=legacy,
        )


@pytest.mark.parametrize("legacy", [None, "separate"])
def test_execution_passes_two_immutable_periods_without_reconfiguring_the_solver(host_execution, legacy):
    execution, observed = host_execution
    dt, config = execution.config.dt, execution.config
    certificate_period = None if legacy is None else 2*dt
    execution._set_entry_reference_period(dt, legacy_reference_period_s=certificate_period)
    assert execution._entry_reference_period_s == dt
    assert execution._legacy_entry_reference_period_s == (dt if legacy is None else 2*dt)
    raw = execution.robot.configuration(observed.positions)
    path = execution.handoff._time_plan(timing.plan(raw, raw), purpose="body_entry")
    assert path._reference_period_s == dt
    assert path._legacy_reference_period_s == execution._legacy_entry_reference_period_s
    assert execution.config is config and execution.config.dt == dt
    with pytest.raises(RuntimeError, match="selected once"):
        execution._set_entry_reference_period(dt, legacy_reference_period_s=2*dt)


@pytest.mark.parametrize("legacy", [True, float("nan"), "invalid", -1., 3.])
def test_execution_rejects_invalid_legacy_before_committing_any_factory(host_execution, legacy):
    execution, _observed = host_execution
    with pytest.raises(ValueError, match="entry reference periods"):
        execution._set_entry_reference_period(execution.config.dt, legacy_reference_period_s=legacy)
    assert execution._entry_reference_period_s is None
    assert execution._legacy_entry_reference_period_s is None
    assert execution.handoff._entry_transfer_factory is None


def test_dense_grid_first_due_and_partial_restore_keep_the_original_clock(setup):
    robot, config, limits = setup
    start, goal = timing.q_at(robot), timing.q_at(robot, slide=.4)
    path = TimedJointPath._with_continuous_reference(
        robot, timing.plan(start, goal), limits, config, reference_period_s=config.dt,
        legacy_reference_period_s=2*config.dt,
    )
    path._enable_geometry_reference_steps()
    path._activate(1.)
    planner = timing.RecordingPlanner(robot)
    for stamp in (1., np.nextafter(1.+config.dt, 0.)):
        np.testing.assert_array_equal(path.advance(start, (), {"jaw": 0.}, planner, stamp), start)
        assert path.index == 0 and path._last_advance is None
    current = start
    for step in range(1, 201):
        stamp = 1.+step*config.dt
        token = path._command_checkpoint()
        next_q = path.advance(current, (), {"jaw": 0.}, planner, stamp).copy()
        assert planner.geometry_deviation(current, next_q) <= .004+1e-12
        if path.index == token.index and not np.array_equal(next_q, token.current_q):
            path._restore_unapplied_command(token)
            assert path.index == token.index and path._last_advance == token.last_advance
            np.testing.assert_array_equal(path.current_q, token.current_q)
            assert path._activation_time_s == 1. and path._last_timestamp == stamp
            np.testing.assert_array_equal(path.advance(current, (), {"jaw": 0.}, planner, stamp), current)
            assert path._reference_period_s == config.dt and path._legacy_reference_period_s == 2*config.dt
            break
        path._acknowledge_command_checkpoint(token)
        current = next_q
    else:
        pytest.fail("the real dense curve did not exercise a geometry-limited partial reference")
