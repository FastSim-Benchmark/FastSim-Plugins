"""CPU regressions for Mission's private physical/native derivative boundary."""
import asyncio
import math
from dataclasses import replace
from fractions import Fraction
from itertools import product
from types import SimpleNamespace

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.planar import PlanarMapping
from fastsim_plugin_mission.task.unisolver import (
    FrameId,
    JointTrajectory,
    MotionConfiguration,
    Ok,
)

BASE = ('x', 'y', 'yaw')
NAMES = (*BASE, *(f'arm{i}' for i in range(7)))


def configuration(cap=.1, *, partial=True):
    limits = dict.fromkeys(NAMES, cap)
    return MotionConfiguration(velocity_limits=limits, acceleration_limits=limits,
        jerk_limits=limits, held_positions={'yaw': 0.} if partial else {},
        position_bounds={'x': (-1., 1.)})


def trajectory(**fields):
    zero = (0.,) * len(NAMES)
    return JointTrajectory(FrameId.world(), NAMES, (zero, zero), dt=.1, **fields)


@pytest.mark.parametrize('yaw', [0., math.pi / 4, math.pi / 2, math.pi, 1e-16, -1e-12, -2.1])
@pytest.mark.parametrize('partial', [True, False])
def test_exact_rotation_box_containment_and_original_joint_set(yaw, partial):
    original = configuration(partial=partial)
    projected, proof = MissionPlugin._project_planar_derivative_configuration(
        original, NAMES, BASE, (3., -2., yaw))
    assert projected.held_positions == original.held_positions
    assert len(set(NAMES) - set(projected.held_positions)) == (9 if partial else 10)
    assert projected.position_bounds == original.position_bounds
    assert proof['physical_caps_relaxed'] is False
    columns = [PlanarMapping((0., 0., yaw)).derivative_to_parent(row)
               for row in ((1., 0., 0.), (0., 1., 0.))]
    for quantity in ('velocity', 'acceleration', 'jerk'):
        caps = getattr(projected, quantity + '_limits')
        for name in NAMES[2:]:
            assert caps[name] == getattr(original, quantity + '_limits')[name]
        for axis in range(2):
            extent = sum(Fraction(abs(columns[j][axis])) * Fraction(caps[BASE[j]]) for j in range(2))
            assert extent <= Fraction(getattr(original, quantity + '_limits')[BASE[axis]])
        for signs in product((-1., 1.), repeat=2):
            restored = PlanarMapping((0., 0., yaw)).derivative_to_parent(
                (signs[0] * caps['x'], signs[1] * caps['y'], 0.))
            assert max(map(abs, restored[:2])) <= .1
    assert original.velocity_limits['x'] == .1


def test_integer_physical_cap_is_not_rounded_outward():
    cap = 2 ** 53 + 2 ** 30 - 1
    original = configuration(cap)
    projected, _ = MissionPlugin._project_planar_derivative_configuration(original, NAMES, BASE, (0., 0., 0.))
    assert Fraction(projected.velocity_limits['x']) <= Fraction(cap)
    assert projected.velocity_limits['x'] < float(cap)


@pytest.mark.parametrize('quantity', ['velocity', 'acceleration', 'jerk'])
def test_capped_rebased_missing_or_excess_derivatives_reject(quantity):
    zero = ((0.,) * len(NAMES),) * 2
    fields = dict.fromkeys(('velocity', 'acceleration', 'jerk'), zero)
    fields[quantity] = None
    with pytest.raises(PluginContractError, match='omitted capped physical ' + quantity):
        MissionPlugin._validate_planar_physical_derivatives(
            trajectory(**fields), configuration(), BASE, (0., 0., .5))
    fields[quantity] = ((.100001, *zero[0][1:]), zero[1])
    with pytest.raises(PluginContractError, match='physical ' + quantity + ' cap exceeded'):
        MissionPlugin._validate_planar_physical_derivatives(
            trajectory(**fields), configuration(), BASE, (0., 0., .5))
    fields[quantity] = ((.1, *zero[0][1:]), zero[1])
    accepted = MissionPlugin._validate_planar_physical_derivatives(
        trajectory(**fields), configuration(), BASE, (0., 0., .5))
    assert accepted['quantities'][quantity]['within_original_physical_caps'] is True


def test_restored_derivative_counterexample_is_rejected_before_control():
    values = (.1, -.1, *(0.,) * 8)
    rows = (values, values)
    local = trajectory(velocity=rows, acceleration=rows, jerk=rows)
    physical = MissionPlugin._restore_planar_base_trajectory(local, (0., 0., math.pi / 4))
    assert physical.velocity[0][0] > .14
    with pytest.raises(PluginContractError, match='physical velocity cap exceeded'):
        MissionPlugin._validate_planar_physical_derivatives(
            physical, configuration(), BASE, (0., 0., math.pi / 4))


def test_no_rebase_or_no_explicit_caps_keeps_optional_derivatives():
    original = configuration()
    assert MissionPlugin._project_planar_derivative_configuration(original, NAMES, (), None)[0] is original
    assert MissionPlugin._validate_planar_physical_derivatives(trajectory(), original, (), None) == {'rebased': False}
    empty = MotionConfiguration(held_positions={'yaw': 0.})
    projected, _ = MissionPlugin._project_planar_derivative_configuration(empty, NAMES, BASE, (0., 0., .5))
    assert not projected.velocity_limits
    checked = MissionPlugin._validate_planar_physical_derivatives(trajectory(), empty, BASE, (0., 0., .5))
    assert all(value == {'explicit_caps': False} for value in checked['quantities'].values())


def test_unsupported_native_precision_and_incomplete_caps_reject():
    with pytest.raises(PluginContractError, match='binary32 interior'):
        MissionPlugin._project_planar_derivative_configuration(configuration(1e-50), NAMES, BASE, (0., 0., .5))
    with pytest.raises(ValueError, match='cover every'):
        MissionPlugin._project_planar_derivative_configuration(
            MotionConfiguration(velocity_limits={'x': .1}), NAMES, BASE, (0., 0., .5))


def test_actual_configure_call_gets_projected_caps_and_profile_stays_immutable():
    calls = []
    plugin = object.__new__(MissionPlugin)
    plugin._binding = SimpleNamespace(instance="derivative-test")
    plugin._retained_thread_tasks = set()
    plugin._solver_session = SimpleNamespace(
        configure_motion=lambda key, value: (calls.append((key, value)), Ok(None))[1])
    original = configuration()
    proof = asyncio.run(plugin._configure_planar_derivative_configuration(
        'cup_slow', original, NAMES, BASE, (3., 4., math.pi / 4)))
    assert calls[-1][0] == 'cup_slow'
    assert calls[-1][1].velocity_limits['x'] < original.velocity_limits['x']
    assert calls[-1][1].held_positions == {'yaw': 0.}
    assert proof['physical_caps_relaxed'] is False
    # Canonical per-capture configuration remains immutable and can reinstall
    # the original caps before the following capture derives a different box.
    plugin._solver_session.configure_motion('cup_slow', original)
    asyncio.run(plugin._configure_planar_derivative_configuration('cup_slow', original, NAMES, BASE, (0., 0., 0.)))
    assert calls[-2][1] is original
    assert calls[-1][1].velocity_limits['x'] > calls[0][1].velocity_limits['x']
    before = len(calls)
    asyncio.run(plugin._configure_planar_derivative_configuration('cup_slow', original, NAMES, (), None))
    assert len(calls) == before


def test_returned_zero_arrays_survive_restore_and_validate():
    zero = ((0.,) * len(NAMES),) * 2
    local = trajectory(velocity=zero, acceleration=zero, jerk=zero)
    restored = MissionPlugin._restore_planar_base_trajectory(local, (3., 4., -2.1))
    result = MissionPlugin._validate_planar_physical_derivatives(restored, configuration(), BASE, (3., 4., -2.1))
    assert all(row['within_original_physical_caps'] for row in result['quantities'].values())


def test_next_actual_c0_capture_reinstalls_authored_caps():
    from fastsim_plugin_mission.task.solver.robot_models import NumericMotionProfile

    # A complete, explicitly synthetic capture with no SDK or shared tests-package
    # dependency. The production C0 capture method itself remains under test.
    calls = []
    plugin = object.__new__(MissionPlugin)
    plugin._binding = SimpleNamespace(instance="derivative-test")
    plugin._retained_thread_tasks = set()
    plugin._solver_session = SimpleNamespace(
        configure_motion=lambda key, value: (calls.append(value), Ok(None))[1])
    limits = {quantity: dict.fromkeys(NAMES, .1)
              for quantity in ('velocity', 'acceleration', 'jerk')}
    profile = NumericMotionProfile(('yaw',), limits)
    plugin._solver_configuration = SimpleNamespace(solvers=(SimpleNamespace(
        key='cup_slow', motion=profile, backend='curobo',
        robot_model=SimpleNamespace(planar_joints=BASE)),))
    plugin._embedded_base_contracts = {'robot': SimpleNamespace(
        joint_ids=BASE, position_units=('m', 'm', 'rad'))}
    plugin._motion_hold_captures = {}
    plugin._publish = lambda *_args, **_kwargs: None
    units = ('m', 'm', *(('rad',) * 8))
    joints = tuple(SimpleNamespace(authored_name=name, joint_id=name, position_unit=unit,
        lower=-10., upper=10.) for name, unit in zip(NAMES, units, strict=True))
    planning = SimpleNamespace(
        scene_catalog=SimpleNamespace(articulations=(SimpleNamespace(entity_id='robot', joints=joints),),
                                      point_closures=()),
        scene_state=SimpleNamespace(articulation_states=(SimpleNamespace(entity_id='robot',
            joint_ids=NAMES, positions=(3., 4., .4, *((0.,) * 7)),
            velocities=(0.,) * len(NAMES), position_units=units),)))
    target = SimpleNamespace(entity_id='robot')
    plugin._captured_locked_joint_evidence(planning, target, 'cup_slow', True, profile)
    assert calls[-1].velocity_limits['x'] == .1
    assert calls[-1].held_positions == {'yaw': 0.}
    captured = profile.capture(dict.fromkeys(NAMES, 0.))
    asyncio.run(plugin._configure_planar_derivative_configuration('cup_slow', captured, NAMES, BASE, (3., 4., .4)))
    assert calls[-1].velocity_limits['x'] < .1
    # The actual next C0 capture reinstalls the immutable original profile, after
    # successful motion or any rejection/cancellation of the preceding request.
    plugin._captured_locked_joint_evidence(planning, target, 'cup_slow', True, profile)
    assert calls[-1].velocity_limits['x'] == .1
    assert calls[-1].held_positions == {'yaw': 0.}
    assert profile.limits['velocity']['x'] == .1


@pytest.mark.parametrize('direct', [True, False])
@pytest.mark.parametrize('minimum_dt', [.05, .2])
def test_native_transition_retime_restore_and_physical_validation(direct, minimum_dt):
    from fastsim_plugin_mission.task.motions.transition import (
        JointTransition,
        intermediate_request,
        plan_joint_transition,
        retime_transition,
    )
    from fastsim_plugin_mission.task.unisolver import (
        JointPlanRequest,
        JointState,
        MotionPlanResult,
        PlanStatus,
    )

    start = JointState('robot', FrameId.world(), NAMES, (0.,) * len(NAMES))
    goal = replace(start, position=(*start.position[:3], .01, *start.position[4:]))
    final = JointPlanRequest(start, goal)
    settings = JointTransition(({'arm0': .005},), try_direct=direct)
    intermediates = (intermediate_request(final, settings.via[0], to_solver=lambda row: row,
        physical_positions=start.position, held_joints=frozenset({'yaw'})),)
    value = (.001, -.001, *(0.,) * 8)
    returned = (value, value)
    seen = []
    def solve(request):
        seen.append(request)
        native = JointTrajectory(start.frame_id, NAMES,
            (request.start_state.position, request.goal_state.position),
            velocity=returned, acceleration=returned, jerk=returned, dt=.1)
        return MotionPlanResult(PlanStatus.SUCCESS, native)
    plan = plan_joint_transition(final, intermediates, settings, solve=solve, cancelled=lambda: False)
    assert len(seen) == (1 if direct else 2)
    assert plan.trajectory.position[-1] == (goal.position if direct else intermediates[0].goal_state.position)
    limits = {quantity: dict.fromkeys(NAMES, 100.) for quantity in ('velocity', 'acceleration', 'jerk')}
    retimed = retime_transition(plan.trajectory, limits, minimum_dt)
    assert retimed.position == plan.trajectory.position
    ratio = plan.trajectory.dt / retimed.dt
    for order, quantity in enumerate(('velocity', 'acceleration', 'jerk'), start=1):
        assert getattr(retimed, quantity)[0][0] == returned[0][0] * ratio ** order
    physical = MissionPlugin._restore_planar_base_trajectory(retimed, (3., 4., math.pi / 4))
    result = MissionPlugin._validate_planar_physical_derivatives(
        physical, configuration(), BASE, (3., 4., math.pi / 4))
    assert all(row['within_original_physical_caps'] for row in result['quantities'].values())


def test_transition_retiming_does_not_invent_missing_native_derivatives():
    from fastsim_plugin_mission.task.motions.transition import retime_transition
    limits = {quantity: dict.fromkeys(NAMES, .1) for quantity in ('velocity', 'acceleration', 'jerk')}
    retimed = retime_transition(trajectory(), limits, .2)
    assert retimed.velocity is retimed.acceleration is retimed.jerk is None
    physical = MissionPlugin._restore_planar_base_trajectory(retimed, (0., 0., .4))
    with pytest.raises(PluginContractError, match='omitted capped physical velocity'):
        MissionPlugin._validate_planar_physical_derivatives(physical, configuration(), BASE, (0., 0., .4))



@pytest.mark.parametrize('warmup_fails', [False, True])
def test_runtime_reconfiguration_keeps_real_mission_heartbeat_alive(warmup_fails):
    from threading import Event, get_ident

    async def scenario():
        loop_thread = get_ident()
        heartbeat_received = Event()
        threads = []
        plugin = object.__new__(MissionPlugin)
        plugin._binding = SimpleNamespace(instance='warmup-regression')
        plugin._retained_thread_tasks = set()
        plugin._motion_timeout_s = 3.0

        def configure(_profile, _motion):
            # A retired planner can synchronously warm again in configure_motion.
            threads.append(get_ident())
            assert heartbeat_received.wait(3.0), 'warmup blocked the Mission heartbeat loop'
            if warmup_fails:
                raise RuntimeError('native warmup failed')
            return Ok(None)

        class Ticket:
            async def async_result(self, _timeout):
                heartbeat_received.set()

        class Control:
            async def heartbeat(self, _timeout):
                return Ticket()

        plugin._solver_session = SimpleNamespace(configure_motion=configure)
        heartbeat = asyncio.create_task(plugin._heartbeat_session(Control()))
        try:
            async def invoke():
                return await plugin._configure_planar_derivative_configuration(
                    'cup_slow', configuration(), NAMES, BASE, (3., 4., .4))
            if warmup_fails:
                with pytest.raises(RuntimeError, match='native warmup failed'):
                    await invoke()
            else:
                proof = await invoke()
                assert proof['physical_caps_relaxed'] is False
            assert heartbeat_received.is_set()
            assert threads and all(thread != loop_thread for thread in threads)
            assert not plugin._retained_thread_tasks
        finally:
            heartbeat_received.set()
            heartbeat.cancel()
            with pytest.raises(asyncio.CancelledError):
                await heartbeat

    asyncio.run(scenario())
