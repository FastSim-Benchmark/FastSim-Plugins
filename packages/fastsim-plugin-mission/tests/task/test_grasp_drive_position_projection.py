"""Applied grasp references saturate per scalar, with real geometry guards.

The applied references are explicit synthetic ACKs; the recorded scalar-value
case is not a reconstruction of the native robot or its captured scene.
"""

from dataclasses import replace
from pathlib import Path

import pytest
from tests.task import test_serial_grasp_drive_preparation as preparation
from tests.task import test_serial_handoff as stages

from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

np = preparation.np
pin = preparation.pin
scene = stages.scene
release_scene = stages.release_scene
original_serial_scene = stages.serial_scene
shared_carrier_scene = preparation.shared_carrier_scene
controller = preparation.controller
preparing = preparation.preparing


@pytest.fixture
def serial_scene(original_serial_scene, tmp_path):
    original, motion, observed = original_serial_scene
    source = Path(original.config.urdf_path).read_text()
    seam = '<joint name="right_x" type="prismatic"><parent link="base"/><child link="right"/>'
    assert source.count(seam) == 1
    source = source.replace(seam, '<link name="right_slider"/><link name="right_pivot"/>'
                            '<joint name="right_x" type="prismatic">'
                            '<parent link="base"/><child link="right_slider"/>')
    source = source.replace('</robot>', '''
      <joint name="right_y" type="prismatic"><parent link="right_slider"/><child link="right_pivot"/>
        <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <joint name="right_yaw" type="continuous"><parent link="right_pivot"/><child link="right"/>
        <axis xyz="0 0 1"/><limit effort="10" velocity="1"/></joint></robot>''')
    path = tmp_path/'grasp-position-projection.urdf'
    path.write_text(source)
    backend = stages.WholeBodyQPBackend(replace(original.config, urdf_path=str(path)))
    motion = replace(motion, free_joints=(*motion.free_joints, 'right_y', 'right_yaw'))
    observed = replace(observed, positions={**observed.positions, 'right_y': 0., 'right_yaw': 0.})
    backend._robot.update(backend._robot.configuration(observed.positions))
    try:
        yield backend, motion, observed
    finally:
        backend.close()


def applied(preparing, **changes):
    execution, policy, observed = preparing
    values = {**observed.positions, **changes}
    policy._issued_positions = values
    execution._capture_applied_command_reference(observed, values)
    return execution.robot.configuration(values)


def candidate(preparing, previous, **changes):
    execution, _, observed = preparing
    reference = preparation.q_with(execution, observed, **changes)
    return execution._prepare_grasp_drive_command(observed, reference, previous, observed.obstacles)


def assert_unchanged(preparing, before, previous):
    execution, policy, observed = preparing
    np.testing.assert_array_equal(execution.command_q, before)
    assert policy._issued_positions == execution.robot.positions(previous)
    assert policy.last_progress == observed.timestamp
    preparation.assert_raw_fk(execution, observed)


@pytest.mark.parametrize('sign', [-1., 1.])
def test_saturated_scalar_keeps_applied_bias_while_another_pull_axis_moves(preparing, sign):
    execution, _, observed = preparing
    joint = execution.robot.model.joints[execution.robot.model.getJointId('right_x')]
    bound = observed.positions['right_x']+sign*.001
    limits = execution.robot.model.upperPositionLimit if sign > 0 else execution.robot.model.lowerPositionLimit
    limits[joint.idx_q] = bound
    previous = applied(preparing, right_x=bound)
    before = execution.command_q.copy()
    result = candidate(preparing, previous, right_x=observed.positions['right_x']+sign*.0002, right_y=.0001)
    positions = execution.robot.positions(result)
    assert positions['right_x'] == bound
    assert positions['right_y'] == pytest.approx(.0001)
    assert_unchanged(preparing, before, previous)


def test_recorded_upper_bound_scalar_does_not_block_other_pull_coordinates(preparing):
    execution, policy, observed = preparing
    values = {**observed.positions, 'right_x': 1.535722255706787}
    fresh = replace(observed, positions=values)
    raw = execution.robot.configuration(values)
    execution.robot.update(raw)
    policy.hold = execution.robot.pose(policy.pull.frame).copy()
    policy._release_search_positions = dict(values)
    joint = execution.robot.model.joints[execution.robot.model.getJointId('right_x')]
    execution.robot.model.upperPositionLimit[joint.idx_q] = 1.5359
    issued = {**values, 'right_x': 1.5359}
    policy._issued_positions = issued
    execution._capture_applied_command_reference(fresh, issued)
    reference = execution.robot.configuration({**values, 'right_x': 1.5357706035062453, 'right_y': .0001})
    previous = execution.robot.configuration(issued)
    before = execution.command_q.copy()
    result = execution._prepare_grasp_drive_command(fresh, reference, previous, fresh.obstacles)
    assert execution.robot.positions(result)['right_x'] == 1.5359
    assert execution.robot.positions(result)['right_y'] == pytest.approx(.0001)
    assert reference[joint.idx_q]-raw[joint.idx_q] > 0.
    np.testing.assert_array_equal(execution.command_q, before)
    assert policy._issued_positions == issued and policy.last_progress == observed.timestamp
    preparation.assert_raw_fk(execution, fresh)


@pytest.mark.parametrize('sign', [-1., 1.])
def test_finite_remaining_margin_limits_only_its_scalar(preparing, sign):
    execution, _, observed = preparing
    position = observed.positions['right_x']+sign*.0005
    joint = execution.robot.model.joints[execution.robot.model.getJointId('right_x')]
    limit = position+sign*.00005
    limits = execution.robot.model.upperPositionLimit if sign > 0 else execution.robot.model.lowerPositionLimit
    limits[joint.idx_q] = limit
    previous = applied(preparing, right_x=position)
    result = candidate(preparing, previous, right_x=observed.positions['right_x']+sign*.0004, right_y=.0002)
    positions = execution.robot.positions(result)
    assert 0. < sign*(positions['right_x']-position) < .00005
    assert sign*(positions['right_x']-limit) <= 0.
    assert positions['right_y'] == pytest.approx(.0002)
    assert_unchanged(preparing, execution.command_q.copy(), previous)


@pytest.mark.parametrize('sign', [-1., 1.])
def test_inward_motion_from_a_saturated_scalar_remains_available(preparing, sign):
    execution, _, observed = preparing
    position = observed.positions['right_x']+sign*.001
    joint = execution.robot.model.joints[execution.robot.model.getJointId('right_x')]
    limits = execution.robot.model.upperPositionLimit if sign > 0 else execution.robot.model.lowerPositionLimit
    limits[joint.idx_q] = position
    previous = applied(preparing, right_x=position)
    result = candidate(preparing, previous, right_x=observed.positions['right_x']-sign*.0002, right_y=.0001)
    assert execution.robot.positions(result)['right_x'] == pytest.approx(position-sign*.0002)
    assert execution.robot.positions(result)['right_y'] == pytest.approx(.0001)
    assert_unchanged(preparing, execution.command_q.copy(), previous)


@pytest.mark.parametrize('kind', ['velocity', 'tracking'])
def test_original_common_bounds_still_scale_the_projected_increment(preparing, kind):
    execution, policy, observed = preparing
    position = observed.positions['right_x']+.0005
    joint = execution.robot.model.joints[execution.robot.model.getJointId('right_x')]
    execution.robot.model.upperPositionLimit[joint.idx_q] = position+.00005
    if kind == 'velocity':
        execution._planning_velocity_limits['right_y'] = .001
        previous = applied(preparing, right_x=position)
    else:
        execution.config = policy.config = replace(execution.config, max_tracking_error_si=.001)
        previous = applied(preparing, right_x=position, right_y=.00095)
    result = candidate(preparing, previous, right_x=observed.positions['right_x']+.0004, right_y=.0002)
    delta = pin.difference(execution.robot.model, previous, result)
    y = execution.robot.model.joints[execution.robot.model.getJointId('right_y')]
    assert 0. < delta[y.idx_v] < .0002
    if kind == 'velocity':
        assert delta[y.idx_v] <= execution._planning_velocity_limits['right_y']*execution.config.dt
    else:
        error = pin.difference(execution.robot.model, execution.robot.configuration(observed.positions), result)
        assert np.max(np.abs(error)) <= execution.config.max_tracking_error_si
    assert 0. < delta[joint.idx_v] < .00005
    assert_unchanged(preparing, execution.command_q.copy(), previous)


def test_continuous_joint_uses_its_original_tangent_increment(preparing):
    execution, _, observed = preparing
    previous = applied(preparing, right_yaw=.0002)
    result = candidate(preparing, previous, right_yaw=.0003, right_y=.0001)
    joint = execution.robot.model.joints[execution.robot.model.getJointId('right_yaw')]
    assert joint.nq == 2
    delta = pin.difference(execution.robot.model, previous, result)
    assert delta[joint.idx_v] == pytest.approx(.0003)
    assert execution.robot.positions(result)['right_yaw'] == pytest.approx(.0005)
    preparation.assert_raw_fk(execution, observed)


@pytest.mark.parametrize('sign', [-1., 1.])
def test_illegal_applied_reference_is_not_repaired_by_an_inward_proposal(preparing, monkeypatch, sign):
    execution, policy, observed = preparing
    bound = observed.positions['right_x']+sign*.001
    joint = execution.robot.model.joints[execution.robot.model.getJointId('right_x')]
    limits = execution.robot.model.upperPositionLimit if sign > 0 else execution.robot.model.lowerPositionLimit
    limits[joint.idx_q] = bound
    previous = applied(preparing, right_x=bound+sign*1e-8)
    before = execution.command_q.copy()
    assert 'joint_limit:right_x' in policy.planner.joint_limit_status(previous)
    monkeypatch.setattr(policy, '_grasp_drive_failure', lambda *args: pytest.fail('invalid ACK must fail first'))
    with pytest.raises(RuntimeError, match='previous command rejected: joint_limit:right_x'):
        candidate(preparing, previous, right_x=observed.positions['right_x']-sign*.0002)
    assert_unchanged(preparing, before, previous)


def test_half_admission_keeps_projected_coordinates_and_unsent_history(preparing, monkeypatch):
    execution, policy, observed = preparing
    position = observed.positions['right_x']+.0005
    joint = execution.robot.model.joints[execution.robot.model.getJointId('right_x')]
    execution.robot.model.upperPositionLimit[joint.idx_q] = position+.00005
    previous = applied(preparing, right_x=position)
    before = execution.command_q.copy()
    checked = []
    real_guard = policy._grasp_drive_failure

    def guard(*args):
        failure = real_guard(*args)
        checked.append((args[3].copy(), failure))
        return failure or ('synthetic_admission' if execution.robot.positions(args[3])['right_y'] > .00015 else None)

    monkeypatch.setattr(policy, '_grasp_drive_failure', guard)
    result = candidate(preparing, previous, right_x=observed.positions['right_x']+.0004, right_y=.0002)
    assert len(checked) == 3 and all(reason is None for _, reason in checked)
    np.testing.assert_array_equal(checked[1][0], previous)
    assert execution.robot.positions(result)['right_y'] == pytest.approx(.0001)
    assert 0. < result[joint.idx_q]-position < .000025
    repeated = candidate(preparing, previous, right_x=observed.positions['right_x']+.0004, right_y=.0002)
    np.testing.assert_array_equal(repeated, result)
    assert_unchanged(preparing, before, previous)


def test_other_guard_exhaustion_cannot_commit_a_projected_reference(preparing, monkeypatch):
    execution, policy, observed = preparing
    position = observed.positions['right_x']+.001
    joint = execution.robot.model.joints[execution.robot.model.getJointId('right_x')]
    execution.robot.model.upperPositionLimit[joint.idx_q] = position
    previous = applied(preparing, right_x=position)
    before = execution.command_q.copy()
    checked = []
    real_guard = policy._grasp_drive_failure

    def guard(*args):
        failure = real_guard(*args)
        checked.append((args[3].copy(), failure))
        return failure or (None if np.array_equal(args[3], previous) else 'synthetic_other_guard')

    monkeypatch.setattr(policy, '_grasp_drive_failure', guard)
    with pytest.raises(RuntimeError, match='admission budget exhausted: synthetic_other_guard'):
        candidate(preparing, previous, right_x=observed.positions['right_x']+.0002, right_y=.0001)
    assert len(checked) == 10 and all(reason is None for _, reason in checked)
    np.testing.assert_array_equal(checked[1][0], previous)
    assert all(q[joint.idx_q] == position for q, _ in checked)
    assert_unchanged(preparing, before, previous)


def test_fresh_c1_preserves_the_frozen_projected_candidate_and_never_observes(preparing, monkeypatch):
    execution, policy, observed = preparing
    position = observed.positions['right_x']+.001
    joint = execution.robot.model.joints[execution.robot.model.getJointId('right_x')]
    execution.robot.model.upperPositionLimit[joint.idx_q] = position
    issued = {**observed.positions, 'right_x': position}
    observed = preparation.stable_window(preparing, issued=issued)
    raw = execution.robot.configuration(observed.positions)
    previous = execution.robot.configuration(issued)
    reference = preparation.q_with(execution, observed, right_x=observed.positions['right_x']+.0002, right_y=.0001)
    proposed = execution._prepare_grasp_drive_command(observed, reference, previous, observed.obstacles)
    policy.region_point = observed.world_from_model.act(observed.obstacles[0].pose.translation)
    policy.certified_angle = policy.stationary_angle = observed.measured_angle
    command = WholeBodyCommand(execution.robot.positions(proposed), False, observed.measured_angle,
                               .1, 0., None, phase='settle')
    execution.command_q = proposed.copy()
    execution._remember_prepared_command(observed, command, proposed, reference, previous,
                                        observed.obstacles, policy._body_holds(observed.positions))
    frozen = execution._prepared_command.policy
    window = frozen._grasp_drive_window
    policy._grasp_drive_preparing = False
    policy._release_drive_preparation_enabled = False
    history, clock = preparation.retained.history(policy), policy.last_progress
    monkeypatch.setattr(policy, '_observe_grasp_drive', lambda *args: pytest.fail('C1 must not observe'))
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions={**observed.positions, 'grip': .00001})
    result = preparation.retained.revalidate(execution, fresh)
    assert result.positions['right_x'] == position and result.positions['right_y'] == pytest.approx(.0001)
    assert all(result.positions[name] == command.positions[name] for name in execution.motion.free_joints)
    assert frozen._grasp_drive_window is window and window.samples == 3
    assert preparation.retained.history(policy) == history and policy.last_progress == clock
    assert execution._prepared_command.positions[1] == execution._command_positions(reference, observed)
    np.testing.assert_array_equal(raw, execution.robot.configuration(observed.positions))
    preparation.assert_raw_fk(execution, fresh)
