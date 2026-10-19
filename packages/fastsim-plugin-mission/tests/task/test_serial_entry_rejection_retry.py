"""Measured route invalidation retains clocks and bounded rejection evidence."""

from dataclasses import replace

import pytest
from tests.plugin.test_serial_failure_event_packing import nodes, public_event
from tests.task import test_serial_entry_proposal_fallback as proposals
from tests.task import test_serial_handoff as fixtures

from fastsim_plugin_mission.task.motions import door_entry_routes
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
proposal_case = proposals.proposal_case


def observe(policy, state):
    return policy._observe_entry_route_inputs(
        state, np.array([0., 0., 1.]), state.hinge_pose, state.hinge_axis, state.obstacles,
    )


@pytest.fixture
def case(serial_scene):
    backend, motion, state = serial_scene
    policy = SerialDoorHandoff(backend.config, motion, backend._robot)
    policy.robot.update(policy.robot.configuration(state.positions))
    policy._release_search_positions = state.positions
    return policy, state


def test_all_forty_first_failures_are_detached_and_checked_once(proposal_case, monkeypatch):
    policy, state = proposal_case
    positions = state.positions.copy()
    routes = proposals.proposals(policy, 20, .1)
    calls = []
    fact = proposals.rejection()

    def check(*args):
        calls.append(args)
        return fact

    monkeypatch.setattr(door_entry_routes, "entry_routes", lambda *args, **kwargs: routes)
    monkeypatch.setattr(door_entry_routes, "_route_clear_failure", check)
    monkeypatch.setattr(door_entry_routes, "route_clear",
                        lambda *args: pytest.fail("the certificate must not be evaluated twice"))
    assert proposals.find_routes(proposal_case) == ()
    diagnostic = policy.entry_route_proposal
    assert len(calls) == 40
    assert all(args[-1] == policy.config.safe_distance for args in calls)
    for key in ("primary_rejections", "selected_rejections"):
        assert len(diagnostic[key]) == 20
        assert [row["candidate_index"] for row in diagnostic[key]] == list(range(20))
        assert diagnostic[key][0]["gap_m"] == -.001
        assert diagnostic[key][0]["sample_position_model"] == [0., 0., 0.]
    fact["sample_pose"]["translation"][0] = 100.
    assert diagnostic["primary_rejections"][0]["sample_position_model"] == [0., 0., 0.]
    assert diagnostic["rejection_coordinate_system"] == "current_model_chart"
    assert nodes(diagnostic) < 800
    payload = {"run_id": "run", "plan_digest": "a"*64, "diagnostics": {"entry_route_proposal": diagnostic}}
    public_event("mission.revolute_door.preflight", payload)
    assert state.positions == positions


def test_geometry_probe_and_candidate_changes_do_not_count_as_progress(case):
    policy, state = case
    policy.last_progress, policy.stage_started = 2., 1.
    original = observe(policy, state)
    policy._last_entry_route_observation = original
    candidate = policy.robot.configuration(state.positions)
    candidate[0] += .1
    policy.robot.update(candidate)
    fresh = observe(policy, replace(state, timestamp=state.timestamp+.2))
    assert not policy._entry_route_inputs_changed(fresh)
    expected = policy.robot.configuration(state.positions)
    policy.robot.update(expected)
    expected_pose = policy.robot.pose(policy.push.frame).homogeneous.copy()
    policy.robot.update(candidate)
    observe(policy, state)
    np.testing.assert_array_equal(policy.robot.pose(policy.push.frame).homogeneous, expected_pose)
    assert (policy.last_progress, policy.stage_started) == (2., 1.)


def test_actual_waiting_tool_change_retries_without_door_angle_change(case):
    policy, state = case
    policy._last_entry_route_observation = observe(policy, state)
    moved = {**state.positions, "left_x": state.positions["left_x"]+.003}
    policy._release_search_positions = moved
    changed = observe(policy, state)
    assert policy._entry_route_inputs_changed(changed)
    assert policy._last_entry_route_observation != changed


@pytest.mark.parametrize("change", ["pose", "permission", "bounds"])
def test_scene_changes_invalidate_a_rejected_proposal(case, change):
    policy, state = case
    policy._last_entry_route_observation = observe(policy, state)
    obstacle = state.obstacles[-1]
    if change == "pose":
        pose = obstacle.pose.copy()
        pose.translation[0] += .003
        obstacle = replace(obstacle, pose=pose)
    elif change == "permission":
        obstacle = replace(obstacle, allowed_frames=frozenset({"changed_permission"}))
    else:
        import coal
        obstacle = replace(obstacle, shape=coal.Sphere(.02))
    observed = replace(state, obstacles=(*state.obstacles[:-1], obstacle))
    assert policy._entry_route_inputs_changed(observe(policy, observed))


def test_world_equivalent_model_chart_does_not_trigger_retry(case):
    policy, state = case
    before = observe(policy, state)
    policy._last_entry_route_observation = before
    # Translate both toy tool subtrees. Rebase their model chart
    # while transforming every scene pose and hinge into that same chart.
    shift = pin.SE3(np.eye(3), np.array([.03, 0., 0.]))
    measured = {**state.positions, "left_x": state.positions["left_x"]-.03,
                "right_x": state.positions["right_x"]-.03}
    policy._release_search_positions = measured
    rebased = replace(state, world_from_model=state.world_from_model*shift,
                      hinge_pose=shift.inverse()*state.hinge_pose,
                      obstacles=tuple(replace(item, pose=shift.inverse()*item.pose) for item in state.obstacles))
    assert not policy._entry_route_inputs_changed(observe(policy, rebased))


@pytest.mark.parametrize("kind", ["Plane", "Halfspace"])
def test_unbounded_scene_primitives_keep_pose_without_inventing_finite_corners(case, kind):
    import coal

    policy, state = case
    shape = getattr(coal, kind)(np.array([0., 0., 1.]), 0.)
    obstacle = replace(state.obstacles[-1], shape=shape)
    state = replace(state, obstacles=(*state.obstacles[:-1], obstacle))
    first = observe(policy, state)
    assert np.all(np.isfinite(first.points_world))
    policy._last_entry_route_observation = first
    assert not policy._entry_route_inputs_changed(observe(policy, state))
    pose = obstacle.pose.copy()
    pose.translation[2] += .003
    moved = replace(state, obstacles=(*state.obstacles[:-1], replace(obstacle, pose=pose)))
    assert policy._entry_route_inputs_changed(observe(policy, moved))


def test_failed_observation_restores_legal_fk_and_no_rejection_checkpoint(case, monkeypatch):
    policy, state = case
    q = policy.robot.configuration(state.positions)
    poses = tuple(item.homogeneous.copy() for item in policy.robot.data.oMi)
    monkeypatch.setattr(policy.robot, "pose", lambda *args: (_ for _ in ()).throw(RuntimeError("pose read")))
    with pytest.raises(RuntimeError, match="pose read"):
        observe(policy, state)
    for previous, current in zip(poses, policy.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(previous, current.homogeneous)
    np.testing.assert_array_equal(policy.robot.configuration(state.positions), q)
    assert policy._last_entry_route_observation is None


def test_pull_retries_actual_inputs_without_renewing_its_stall_clock(case, monkeypatch):
    policy, state = case
    calls = []

    def no_routes(*args, **kwargs):
        calls.append(args)
        return ()

    monkeypatch.setattr(door_entry_routes, "entry_routes", no_routes)
    fixtures.update(policy, state)
    # This fixture isolates an already enabled recovery cycle. The actual
    # held-preflight activation boundary has its own scope regression.
    policy._entry_geometry_retry_active = True
    policy._last_entry_route_observation = observe(policy, state)
    attempts, progress = policy.plan_attempts, policy.last_progress
    fresh = replace(state, timestamp=state.timestamp+.2)
    fixtures.update(policy, fresh)
    assert policy.plan_attempts == attempts
    assert policy.last_progress == progress
    changed = replace(fresh, timestamp=fresh.timestamp+.2,
                      positions={**fresh.positions, "left_x": fresh.positions["left_x"]+.003})
    fixtures.update(policy, changed)
    assert policy.plan_attempts == attempts+1
    assert policy.entry_route_retry_reason == "measured_world_inputs_changed"
    assert policy.last_progress == progress and policy.phase == "pull"
    assert policy._last_entry_route_observation == policy._entry_route_observation
    assert len(calls) == 2  # This small tool has equal primary/fallback margins.
    with pytest.raises(RuntimeError, match="serial pull stalled"):
        fixtures.update(policy, replace(changed, timestamp=progress+max(5., 100*policy.config.dt)+.01))


def test_repeated_clear_then_failed_preflight_keeps_the_original_retry_deadline(case, monkeypatch):
    policy, state = case
    offered = []
    monkeypatch.setattr(door_entry_routes, "entry_routes", lambda *args, **kwargs: tuple(offered))
    monkeypatch.setattr(door_entry_routes, "_route_clear_failure", lambda *args: None)
    fixtures.update(policy, state)
    policy._entry_geometry_retry_active = True
    policy._last_entry_route_observation = observe(policy, state)
    progress, stage = policy.last_progress, policy.stage_started
    target = policy.robot.pose(policy.push.frame).copy()
    offered.append((target,))

    def stationary(*args, **kwargs):
        policy.door_quiet = policy.door_stationary = True

    def rejected_preflight(*args):
        policy.plan_attempts += 1
        return False

    monkeypatch.setattr(policy, "_stationary", stationary)
    monkeypatch.setattr(policy, "_plan_entry", rejected_preflight)
    for cycle in range(2):
        shifted = replace(state, timestamp=state.timestamp+.2+cycle*.4,
                          positions={**state.positions, "left_x": state.positions["left_x"]+(cycle+1)*.003})
        fixtures.update(policy, shifted)
        assert policy.phase == "settle" and policy._entry_geometry_retry_active
        assert (policy.stage_started, policy.last_progress) == (stage, progress)
        fixtures.update(policy, replace(shifted, timestamp=shifted.timestamp+.2))
        assert policy.phase == "pull"
        assert (policy.stage_started, policy.last_progress) == (stage, progress)
    expired = replace(shifted, timestamp=progress+max(5., 100*policy.config.dt)+.01,
                      positions={**shifted.positions, "left_x": shifted.positions["left_x"]+.003})
    with pytest.raises(RuntimeError, match="serial pull stalled"):
        fixtures.update(policy, expired)
    assert (policy.stage_started, policy.last_progress) == (stage, progress)
