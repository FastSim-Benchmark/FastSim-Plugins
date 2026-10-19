"""Held-world observations and present quietness have separate authority.

These are real geometric guards with explicit synthetic applied references;
no test claims a physical SDK acknowledgement or continuous swept observation.
"""

from copy import copy
from dataclasses import FrozenInstanceError, replace

import pytest
from fastsim_wholebody_qp import Obstacle
from tests.task import test_serial_grasp_drive_preparation as fixtures
from tests.task import test_serial_grasp_limit_recovery as recovery
from tests.task import test_serial_held_quiet_pause as held

from fastsim_plugin_mission.task.motions.serial_handoff import _SerialDoorQuietPause
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

np = fixtures.np
pin = fixtures.pin
coal = fixtures.coal
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
preparing = fixtures.preparing


def observe(case, timestamp, *, quiet, state=None, issued=None):
    execution, policy, original = case
    state = replace(original if state is None else state, timestamp=timestamp)
    policy.door_quiet = quiet
    policy.door_stationary = False
    policy._release_search_positions = dict(state.positions)
    policy._issued_positions = dict(state.positions if issued is None else issued)
    execution._capture_applied_command_reference(state, policy._issued_positions)
    execution.robot.update(execution.robot.configuration(state.positions))
    # Explicit synthetic physical-owner scope for direct geometric unit calls.
    applied = execution._applied_grasp_drive_reference
    policy._grasp_drive_pause_admission = lambda captured: (
        captured.timestamp == applied[0] and np.array_equal(captured.world_from_model.homogeneous, applied[1])
        and policy._issued_positions == applied[2]
    )
    try:
        return policy._observe_grasp_drive(state, state.obstacles), state
    finally:
        policy._grasp_drive_pause_admission = None


def test_real_stable_world_history_can_precede_current_quiet_without_zero_speed_at_each_sample(preparing):
    execution, policy, original = preparing
    span = max(.2, 2*execution.config.dt)
    prior = policy.last_progress, policy.stage_started, execution.command_q.copy()
    for index, (offset, quiet) in enumerate(((0., False), (span/2, False), (span, True)), start=1):
        ready, state = observe(preparing, original.timestamp+offset, quiet=quiet)
        assert policy._grasp_drive_window.samples == index
        assert ready is (index == 3)
        assert policy.door_stationary is ready
        fixtures.assert_raw_fk(execution, state)
    assert policy.stationary_since == original.timestamp
    assert policy.stationary_angle == original.measured_angle
    assert (policy.last_progress, policy.stage_started) == prior[:2]
    np.testing.assert_array_equal(execution.command_q, prior[2])


def qualified(case, *, quiet=True):
    execution, _, original = case
    span = max(.2, 2*execution.config.dt)
    state = original
    for offset in (0., span/2, span):
        _, state = observe(case, original.timestamp+offset, quiet=quiet)
    return state


def test_current_nonquiet_preserves_only_observations_never_ready_permission(preparing):
    execution, policy, original = preparing
    state = qualified(preparing, quiet=False)
    assert policy._grasp_drive_window.samples == 3 and not policy.grasp_drive_ready and not policy.door_stationary
    assert observe(preparing, state.timestamp+execution.config.dt, quiet=True)[0]
    state = replace(state, timestamp=state.timestamp+2*execution.config.dt)
    assert not observe(preparing, state.timestamp, quiet=False)[0]
    assert policy._grasp_drive_window.samples == 5 and not policy.door_stationary
    assert policy.last_progress == original.timestamp


def test_minimum_span_and_duplicate_capture_are_not_manufactured(preparing):
    execution, policy, original = preparing
    for offset in (0., .01, .02):
        assert not observe(preparing, original.timestamp+offset, quiet=True)[0]
    assert policy._grasp_drive_window.samples == 3
    with pytest.raises(ValueError, match="distinct fresh"):
        observe(preparing, original.timestamp+.02, quiet=True)
    assert policy._grasp_drive_window is None and policy._grasp_drive_window_checkpoint is None
    assert not policy.grasp_drive_ready and not policy.door_stationary
    assert policy.last_progress == original.timestamp
    fixtures.assert_raw_fk(execution, original)


def rotate_door(case, angle):
    _, policy, original = case
    rotation = pin.exp3(original.hinge_axis*(angle-original.measured_angle))
    center = original.hinge_pose.translation
    change = pin.SE3(rotation, center-rotation@center)
    local = original.world_from_model.inverse()*change*original.world_from_model
    moving = set(policy.swept_obstacle_names)
    obstacles = tuple(replace(item, pose=local*item.pose) if item.name in moving else item
                      for item in original.obstacles)
    return replace(original, measured_angle=angle, obstacles=obstacles, door_pose=change*original.door_pose)


def test_door_angle_uses_entire_range_not_two_opposite_offsets_from_first(preparing):
    execution, policy, original = preparing
    room = policy._door_angular_room(original.obstacles[0], original.hinge_pose, original.hinge_axis)
    assert not observe(preparing, original.timestamp, quiet=False)[0]
    left = rotate_door(preparing, original.measured_angle-.2*room)
    assert not observe(preparing, original.timestamp+.1, quiet=False, state=left)[0]
    assert policy._grasp_drive_window.samples == 2
    right = rotate_door(preparing, original.measured_angle+.2*room)
    assert not observe(preparing, original.timestamp+.2, quiet=True, state=right)[0]
    assert policy._grasp_drive_window.samples == 1 and not policy.door_stationary
    assert policy._grasp_drive_window.first_angle == right.measured_angle
    fixtures.assert_raw_fk(execution, right)


def test_later_larger_angle_budget_cannot_erase_the_stricter_observed_budget(preparing, monkeypatch):
    _, policy, original = preparing
    original_room = policy._door_angular_room
    room = original_room(original.obstacles[0], original.hinge_pose, original.hinge_axis)
    monkeypatch.setattr(policy, "_door_angular_room", lambda *args: .5*room)
    assert not observe(preparing, original.timestamp, quiet=False)[0]
    monkeypatch.setattr(policy, "_door_angular_room", original_room)
    changed = rotate_door(preparing, original.measured_angle+.2*room)
    assert not observe(preparing, original.timestamp+.2, quiet=True, state=changed)[0]
    assert policy._grasp_drive_window.samples == 1


def extra_part(case):
    _, policy, original = case
    part = Obstacle("door-tiny-fixed-part", coal.Box(.001, .001, .001), pin.SE3(np.eye(3), np.array([10., 10., 10.])))
    policy.swept_obstacle_names = (*policy.swept_obstacle_names, part.name)
    return replace(original, obstacles=(*original.obstacles, part))


@pytest.mark.parametrize("change", ["translation", "rotation", "local_bounds", "member", "hinge", "axis"])
def test_complete_door_world_and_identity_changes_restart_observations(preparing, change):
    execution, policy, original = preparing
    initial = extra_part(preparing)
    assert not observe(preparing, original.timestamp, quiet=False, state=initial)[0]
    first = policy._grasp_drive_window
    changed = initial
    if change in {"translation", "rotation", "local_bounds"}:
        part = initial.obstacles[-1]
        if change == "local_bounds":
            part = replace(part, shape=coal.Box(.0011, .001, .001))
        else:
            pose = part.pose.copy()
            if change == "translation":
                pose.translation[0] += .0006
            else:
                pose.rotation = pose.rotation@pin.exp3(np.array([0., 0., .003]))
            part = replace(part, pose=pose)
        changed = replace(initial, obstacles=(*initial.obstacles[:-1], part))
    elif change == "member":
        policy.swept_obstacle_names = policy.swept_obstacle_names[:-1]
    elif change == "hinge":
        hinge = initial.hinge_pose.copy()
        hinge.translation[0] += 1e-6
        changed = replace(initial, hinge_pose=hinge)
    else:
        changed = replace(initial, hinge_axis=pin.exp3(np.array([.0001, 0., 0.]))@initial.hinge_axis)
    assert not observe(preparing, original.timestamp+.2, quiet=True, state=changed)[0]
    assert policy._grasp_drive_window.samples == 1 and policy._grasp_drive_window is not first
    if change == "rotation":
        # A tiny collider's corners remain well inside the linear quarter:
        # its independently checked orientation is what invalidates the sample.
        current = policy._grasp_drive_window.door
        a, b = np.asarray(first.door.corners[-8:]), np.asarray(current.corners[-8:])
        assert np.max(np.linalg.norm(a-b, axis=1)) < .0005
    fixtures.assert_raw_fk(execution, changed)


@pytest.mark.parametrize("which", ["raw", "issued"])
def test_each_raw_and_applied_world_reference_still_has_the_original_quarter(preparing, which):
    execution, policy, original = preparing
    assert not observe(preparing, original.timestamp, quiet=False)[0]
    changed = {**original.positions, "right_x": original.positions["right_x"]+.0006}
    state = replace(original, positions=changed) if which == "raw" else original
    assert not observe(preparing, original.timestamp+.2, quiet=True, state=state,
                       issued=changed if which == "issued" else None)[0]
    assert policy._grasp_drive_window.samples == 1
    fixtures.assert_raw_fk(execution, state)


def test_equivalent_model_rebase_keeps_detached_world_data_and_window(preparing):
    execution, policy, original = preparing
    assert not observe(preparing, original.timestamp, quiet=False)[0]
    first = policy._grasp_drive_window
    root = original.world_from_model.copy()
    root.translation[0] += .001
    local = root.inverse()*original.world_from_model
    state = replace(original, world_from_model=root,
                    positions={**original.positions, "carrier_x": original.positions["carrier_x"]-.001},
                    obstacles=tuple(replace(item, pose=local*item.pose) for item in original.obstacles))
    policy._rebase(root)
    assert not observe(preparing, original.timestamp+.1, quiet=False, state=state)[0]
    assert observe(preparing, original.timestamp+.2, quiet=True, state=state)[0]
    assert policy._grasp_drive_window.raw is first.raw and policy._grasp_drive_window.door is first.door
    with pytest.raises(FrozenInstanceError):
        first.samples = 100
    with pytest.raises(TypeError):
        first.door.corners[0][0] = 100.
    fixtures.assert_raw_fk(execution, state)


@pytest.mark.parametrize("old_quiet,current_quiet", [(True, True), (False, True), (True, False)])
def test_discard_restores_only_old_permission_and_current_quiet_can_only_remove_it(preparing, old_quiet, current_quiet):
    execution, policy, _ = preparing
    state = qualified(preparing, quiet=old_quiet)
    old = policy._grasp_drive_window
    prior = policy.last_progress
    # A new capture may gain current quietness, but its planning discard must
    # never upgrade the earlier observed-only window into a permission.
    _, fresh = observe(preparing, state.timestamp+execution.config.dt, quiet=True)
    policy.door_quiet = current_quiet
    policy.last_time = fresh.timestamp
    policy.note_planning_capture_held(fresh.timestamp)
    assert policy._grasp_drive_window is old
    assert policy.grasp_drive_ready is (old_quiet and current_quiet)
    assert policy.door_stationary is policy.grasp_drive_ready
    assert policy.stationary_since == old.started_s and policy.stationary_angle == old.first_angle
    assert policy.last_progress == prior


def test_discard_third_sample_restores_two_samples_without_stationary_permission(preparing):
    execution, policy, original = preparing
    for offset in (0., .1):
        assert not observe(preparing, original.timestamp+offset, quiet=False)[0]
    assert observe(preparing, original.timestamp+.2, quiet=True)[0]
    policy.last_time = original.timestamp+.2
    policy.note_planning_capture_held(policy.last_time)
    assert policy._grasp_drive_window.samples == 2 and not policy.grasp_drive_ready and not policy.door_stationary
    assert observe(preparing, policy.last_time+execution.config.dt, quiet=True)[0]


@pytest.mark.parametrize("strong_first", [True, False])
def test_mode_change_cannot_restore_an_incompatible_ready_permission(preparing, strong_first):
    execution, policy, original = preparing
    state = qualified(preparing) if strong_first else fixtures.stable_window(preparing)
    assert policy.grasp_drive_ready
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt)
    if strong_first:
        policy.door_quiet = False
        assert not fixtures.observe_at(preparing, fresh.timestamp)[0]
    else:
        assert not observe(preparing, fresh.timestamp, quiet=True)[0]
    policy.last_time = fresh.timestamp
    policy.note_planning_capture_held(fresh.timestamp)
    assert policy._grasp_drive_window is None and not policy.grasp_drive_ready and not policy.door_stationary
    assert policy.last_progress == original.timestamp


def test_unsafe_capture_invalidates_history_and_cannot_be_revived_by_planning_discard(preparing):
    execution, policy, original = preparing
    state = qualified(preparing)
    changed = replace(state, positions={**state.positions, "right_x": state.positions["right_x"]+.003})
    with pytest.raises(RuntimeError, match="grasp_drive_nominal:steady_frame_pose"):
        observe(preparing, state.timestamp+execution.config.dt, quiet=True, state=changed)
    assert policy._grasp_drive_window is None and policy._grasp_drive_window_checkpoint is None
    assert not policy.grasp_drive_ready and not policy.door_stationary
    policy.last_time = changed.timestamp
    policy.note_planning_capture_held(changed.timestamp)
    assert policy._grasp_drive_window is None and not policy.grasp_drive_ready
    assert policy.last_progress == original.timestamp


def test_limit_recovery_keeps_no_observed_or_stationary_permission(preparing):
    _, policy, original = preparing
    qualified(preparing)
    case = recovery.outside_capture(preparing, 1.)
    fresh = replace(original, timestamp=original.timestamp+.3)
    assert not observe(preparing, fresh.timestamp, quiet=True, state=fresh, issued=case[-1])[0]
    assert policy._grasp_drive_limit_recovery and policy._grasp_drive_window is None
    assert policy._grasp_drive_window_checkpoint is None and not policy.door_stationary and not policy.grasp_drive_ready
    assert policy.last_progress == original.timestamp


def test_real_execution_observes_nonquiet_history_then_current_quiet_without_qp(preparing, monkeypatch):
    execution, policy, original = held.certified_settle(preparing, monkeypatch)
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("state-only observations cannot solve QP"))
    start, span = original.timestamp+execution.config.dt, max(.2, 2*execution.config.dt)
    for offset in (0., span/2):
        with pytest.raises(_SerialDoorQuietPause):
            execution.step(held.capture(preparing, start+offset, speed=.5))
        assert not policy.door_stationary and not policy.grasp_drive_ready

    class Released(Exception):
        pass

    monkeypatch.setattr(policy.release, "start", lambda state: (_ for _ in ()).throw(Released()))
    limit = policy._door_angular_room(original.obstacles[0], original.hinge_pose, original.hinge_axis)/span
    final = held.capture(preparing, start+span, speed=.5*limit)
    assert 0. < np.linalg.norm(final.obstacles[0].angular_velocity) < limit
    with pytest.raises(Released):
        execution.step(final)
    assert policy.door_stationary and policy.grasp_drive_ready and policy._grasp_drive_window.samples == 3
    assert policy.last_progress == original.timestamp and policy._grasp_drive_pause_admission is None


@pytest.mark.parametrize("invalid", ["owner", "timestamp", "root", "issued", "command", "callback_false"])
def test_real_execution_checks_current_ack_scope_before_any_stronger_observation(preparing, monkeypatch, invalid):
    execution, policy, original = held.certified_settle(preparing, monkeypatch)
    method = policy._observe_grasp_drive
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("scope rejection must precede QP"))

    def altered(state, obstacles):
        if invalid == "owner":
            execution.handoff = copy(policy)
        elif invalid == "timestamp":
            state = replace(state, timestamp=state.timestamp+.01)
        elif invalid == "root":
            root = state.world_from_model.copy()
            root.translation[0] += .001
            state = replace(state, world_from_model=root)
        elif invalid == "issued":
            policy._issued_positions = {**policy._issued_positions, "right_x": policy._issued_positions["right_x"]+.001}
        elif invalid == "command":
            execution.command_q = fixtures.q_with(execution, state, right_x=state.positions["right_x"]+.001)
        else:
            policy._grasp_drive_pause_admission = lambda captured: False
        return method(state, obstacles)

    monkeypatch.setattr(policy, "_observe_grasp_drive", altered)
    with pytest.raises(RuntimeError, match="held stability observation requires"):
        execution.step(held.capture(preparing, original.timestamp+execution.config.dt))
    assert policy._grasp_drive_window is None and policy._grasp_drive_window_checkpoint is None
    assert not policy.grasp_drive_ready and not policy.door_stationary
    assert policy._grasp_drive_pause_admission is None and policy.last_progress == original.timestamp


@pytest.mark.parametrize("quiet", [False, True])
def test_fresh_c1_keeps_current_quiet_guard_and_never_counts_the_observation_window(preparing, monkeypatch, quiet):
    execution, policy, _ = preparing
    state = qualified(preparing)
    raw = execution.robot.configuration(state.positions)
    policy._grasp_drive_preparing = True
    policy.region_point = state.world_from_model.act(state.obstacles[0].pose.translation)
    policy.certified_angle = state.measured_angle
    command = WholeBodyCommand(dict(state.positions), False, state.measured_angle, .1, 0., None, phase="settle")
    execution._remember_prepared_command(state, command, raw, raw, raw, state.obstacles,
                                        policy._body_holds(state.positions))
    window = policy._grasp_drive_window
    prior = policy.last_progress, execution.command_q.copy()
    monkeypatch.setattr(policy, "_observe_grasp_drive", lambda *args: pytest.fail("C1 cannot observe or count"))
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("C1 cannot solve"))
    panel = replace(state.obstacles[0], angular_velocity=state.hinge_axis*(0. if quiet else 1.))
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt,
                    obstacles=(panel, *state.obstacles[1:]))
    result = fixtures.retained.revalidate(execution, fresh)
    assert (type(result).__name__ == "_DeferredDoorQuietCommand") is (not quiet)
    assert policy._grasp_drive_window is window and window.samples == 3 and policy.last_progress == prior[0]
    assert execution._prepared_command.policy._grasp_drive_window is window
    np.testing.assert_array_equal(execution.command_q, prior[1])
    fixtures.assert_raw_fk(execution, fresh)
