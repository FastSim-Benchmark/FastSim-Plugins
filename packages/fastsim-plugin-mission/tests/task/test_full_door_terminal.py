import math
from types import SimpleNamespace as NS
import numpy as np
import pinocchio as pin
import pytest
from fastsim_plugin_mission.task.motions.full_door_terminal import TerminalAngleFeedback


def state(t, angle):
    return NS(timestamp=t, measured_angle=angle, hinge_axis=np.array([0.,0.,1.]), hinge_pose=pin.SE3.Identity())


def test_terminal_angle_integral_rejects_drift_without_rebasing_world_anchor():
    control=TerminalAngleFeedback(1., .1)
    anchor=pin.SE3(np.eye(3),np.array([.7,0.,0.]))
    angle=initial=.995
    for i in range(100):
        target=control.target(state(i*.1,angle),anchor)
        # A compliant quasi-static plant with a fixed .003-radian load offset.
        angle=initial+math.atan2(target.rotation[1,0],target.rotation[0,0])-.003
    assert abs(angle-1.)<1e-5
    np.testing.assert_array_equal(control.anchor.homogeneous,anchor.homogeneous)
    assert control.bias==pytest.approx(.003,abs=1e-5)


def test_terminal_feedback_is_bounded_and_does_not_integrate_duplicate_observations():
    control=TerminalAngleFeedback(1., .1)
    for i in range(100):control.target(state(i*.1,.98),pin.SE3.Identity())
    assert control.bias==pytest.approx(.03)
    with pytest.raises(RuntimeError,match='fresh'):control.target(state(9.9,.98),pin.SE3.Identity())
    with pytest.raises(RuntimeError,match='neighborhood'):control.target(state(10.,.9),pin.SE3.Identity())


def test_terminal_start_refreshes_only_passive_geometry_preserving_active_preload():
    from fastsim_plugin_mission.task.motions.full_door_terminal import terminal_start_configuration
    robot=NS(configuration=lambda p: np.array([p['drive'],p['passive']]),
             positions=lambda q: dict(zip(('drive','passive'),q)))
    execution=NS(robot=robot,_passive_joints=('passive',),
                 _synchronize_unowned_geometry=lambda q,m:q)
    before=terminal_start_configuration(execution,{'drive':.2,'passive':.05},
                                        {'drive':.19,'passive':.037})
    np.testing.assert_array_equal(before,[.2,.037])


from tests.task.test_single_grasp_door import single_grasp


def test_full_feedback_retains_native_hold_and_resumes_recovery_outside(single_grasp):
    from dataclasses import replace
    _, execution, observed, problems = single_grasp
    execution.step(observed)
    calls = []
    def correction(state, world_tool):
        calls.append(state.timestamp)
        target = world_tool.copy()
        target.translation[0] += .001
        return target
    execution._full_terminal_feedback = NS(target=correction)
    target = execution.motion.door.target_angle_rad
    tolerance = execution.goal.tolerance
    hold = None
    # In-band movement must still fail the original stationary window, while
    # the QP target remains fixed instead of adding a centre-seeking integral.
    for time, error in [(.1, -.5*tolerance), (.2, .4*tolerance), (.3, -.3*tolerance)]:
        command = execution.step(replace(observed, timestamp=time, measured_angle=target+error))
        assert not command.done
        pose = problems[-1].frame_targets[execution.motion.ee]
        if hold is None:hold = pose.copy()
        np.testing.assert_allclose(pose.homogeneous, hold.homogeneous)
        assert not execution.diagnostics['full_terminal_feedback_active']
    assert calls == []
    # Leaving the band must clear the hold and still permit a checked correction.
    command = execution.step(replace(observed, timestamp=.4, measured_angle=target-1.2*tolerance))
    assert not command.done
    assert calls == [.4]
    assert execution.diagnostics['full_terminal_feedback_active']








@pytest.mark.parametrize('blocked', [False, True])
@pytest.mark.parametrize('kind', ['done', 'dwell'])
def test_completed_servo_refreshes_passive_endpoint_and_still_checks_native_collision(
    single_grasp, monkeypatch, blocked, kind,
):
    from dataclasses import replace
    import coal
    from fastsim_wholebody_qp import Obstacle
    from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand
    from fastsim_plugin_mission.task.motions.full_door_terminal import FullDoorTerminalServo
    _, execution, observed, _ = single_grasp
    execution._passive_joints = ('right_yaw',)
    execution._held_positions = {'right_yaw': .05}
    measured = {'right_x': .19, 'right_yaw': .037}
    previous = {'right_x': .2, 'right_yaw': .05}
    # A real completion return retains the last issued command_q, including
    # obsolete passive coordinates. Actuated preload must remain unchanged.
    cached = WholeBodyCommand(previous, True, 1., float('inf'), 0., None)
    monkeypatch.setattr(execution, 'step', lambda state, close_on_done: cached)
    obstacle = Obstacle(name='terminal-block', shape=coal.Sphere(.02),
                        pose=pin.SE3(np.eye(3), np.array([2.2 if blocked else 10., 0., 0.])))
    observed = replace(observed, positions=measured, obstacles=(obstacle,))
    servo = FullDoorTerminalServo(execution, previous, ())
    advance = servo.step if kind == 'done' else servo.hold_endpoint
    if kind == 'dwell':
        def forbidden(*args, **kwargs):raise AssertionError('endpoint dwell must not start a QP')
        monkeypatch.setattr(execution, 'step', forbidden)
    if blocked:
        with pytest.raises(RuntimeError, match='collision validation failed') as error:
            advance(observed, previous)
        assert 'held_position_mismatch' not in str(error.value)
    else:
        command, diagnostics = advance(observed, previous)
        if kind == 'done':assert command.done
        else:assert execution.solver is None and diagnostics['endpoint_dwell_active']
        assert command.positions == {'right_x': .2, 'right_yaw': .037}
        assert previous == {'right_x': .2, 'right_yaw': .05}
        assert diagnostics['maximum_command_delta'] == 0.


def test_endpoint_dwell_is_bounded_by_simulation_time(single_grasp):
    from dataclasses import replace
    from fastsim_plugin_mission.task.motions.full_door_terminal import FullDoorTerminalServo
    _, execution, observed, _ = single_grasp
    servo = FullDoorTerminalServo(execution, observed.positions, ())
    target = execution.motion.door.target_angle_rad
    for timestamp, expected in [(0., True), (1.99, True), (2., False), (2.1, False)]:
        assert servo.should_hold_endpoint(replace(observed, timestamp=timestamp,
                                                 measured_angle=target-.001)) == expected


def test_endpoint_dwell_does_not_delay_out_of_band_recovery(single_grasp):
    from dataclasses import replace
    from fastsim_plugin_mission.task.motions.full_door_terminal import FullDoorTerminalServo
    _, execution, observed, _ = single_grasp
    servo = FullDoorTerminalServo(execution, observed.positions, ())
    target = execution.motion.door.target_angle_rad
    assert not servo.should_hold_endpoint(replace(observed, measured_angle=target-.02))
    assert not servo.should_hold_endpoint(replace(observed, timestamp=.1, measured_angle=target-.001))


def test_endpoint_dwell_never_interrupts_an_active_native_servo(single_grasp):
    from dataclasses import replace
    from fastsim_plugin_mission.task.motions.full_door_terminal import FullDoorTerminalServo
    _, execution, observed, _ = single_grasp
    servo = FullDoorTerminalServo(execution, observed.positions, ())
    execution.step(replace(observed, measured_angle=execution.motion.door.target_angle_rad-.02))
    assert not servo.should_hold_endpoint(replace(observed, timestamp=.1,
                        measured_angle=execution.motion.door.target_angle_rad-.001))
