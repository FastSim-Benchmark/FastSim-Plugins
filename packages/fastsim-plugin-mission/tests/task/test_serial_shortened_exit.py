"""Certified shorter parking shares the original compound exit budget."""

import pytest
from tests.task import test_serial_wholebody_withdrawal as fixtures

from fastsim_plugin_mission.task.motions import door_entry_routes, door_exit_routes

np = pytest.importorskip("numpy")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
body_policy = fixtures.body_policy
body_plan = fixtures.body_plan


def reject_original(policy, monkeypatch):
    original = policy._cartesian_plan

    def plan(*args, attempt, **kwargs):
        if attempt.get("exit_variant") == "original":
            policy.plan_status = "cartesian_cartesian_ik_rejected"
            attempt.update(status="cartesian_ik_rejected", plan_status="cartesian_ik_rejected")
            return None
        return original(*args, attempt=attempt, **kwargs)

    monkeypatch.setattr(policy, "_cartesian_plan", plan)


def test_shorter_exit_requires_complete_real_model_and_timed_entry(body_policy, monkeypatch):
    policy, observed, original_route = body_policy
    before = dict(policy.carrier_positions)
    start = policy.robot.configuration(observed.positions)
    placements = tuple(pose.homogeneous.copy() for pose in policy.robot.data.oMi)
    reject_original(policy, monkeypatch)
    accepted = body_plan(policy, observed)
    assert accepted is not None and policy.certificate.success and policy.inside_path_clear
    assert policy._body_withdrawal_path is not None and policy.entry_transfer_path is not None
    assert policy.carrier_positions == before and not policy.wholebody_withdrawal_certified
    attempts = policy.compound_attempts
    assert [(row["stage"], row.get("exit_variant")) for row in attempts[:2]] == [
        ("body_exit", "original"), ("body_exit", "sweep_shortened"),
    ]
    assert attempts[0]["status"] == "cartesian_ik_rejected"
    assert attempts[1]["status"] == "succeeded" and attempts[2]["stage"] == "body_entry"
    info = attempts[1]["exit_refinement"]
    assert 2 <= info["parked_geometry_checks"] <= 8 and 0. < info["length_fraction"] < 1.
    np.testing.assert_array_equal(info["original_goal_model_se3"], original_route[-1].homogeneous)
    assert policy.robot.positions(start) == observed.positions
    for q in (policy._body_withdrawal_path.configurations[0], policy.entry_transfer_path.configurations[0]):
        assert policy.robot.positions(q)["grip"] == observed.positions["grip"]
    for expected, actual in zip(placements, policy.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(actual.homogeneous, expected)


def test_original_success_does_not_generate_shorter_parking(body_policy, monkeypatch):
    policy, observed, _ = body_policy
    monkeypatch.setattr(door_exit_routes, "_shorter_parked_exit",
                        lambda *args: pytest.fail("an accepted original exit must remain unchanged"))
    assert body_plan(policy, observed) is not None
    assert policy.compound_attempts[0]["exit_variant"] == "original"


@pytest.mark.parametrize("reason", [
    "cartesian_no_free_joints", "cartesian_cartesian_start_limits",
    "cartesian_strict_tool_scene_clearance:tool:door", "timed_cartesian_held_joint:grip",
    "cartesian_timing_budget_exceeded", "cartesian_step_budget",
])
def test_only_public_ik_rejection_can_request_shorter_parking(body_policy, monkeypatch, reason):
    policy, observed, _ = body_policy

    def fail(*args, **kwargs):
        policy.plan_status = reason
        return None

    monkeypatch.setattr(policy, "_cartesian_plan", fail)
    monkeypatch.setattr(door_exit_routes, "_shorter_parked_exit",
                        lambda *args: pytest.fail("other rejection contracts cannot be bypassed"))
    before = dict(policy.carrier_positions)
    assert body_plan(policy, observed) is None and not policy.inside_path_clear
    assert policy.carrier_positions == before and policy._body_withdrawal_path is None


def shortened_routes(policy, route):
    start = policy.robot.pose(policy.pull.frame).translation.copy()
    candidates = []
    for fraction in (1., .9, .8, .7, .6):
        target = route[-1].copy()
        target.translation = start+(target.translation-start)*fraction
        candidates.append((target,))
    return tuple(candidates)


def reject_every_exit(policy, monkeypatch):
    calls = []

    def fail(*args, attempt, **kwargs):
        calls.append((attempt["candidate_index"], attempt["exit_variant"]))
        policy.plan_status = "cartesian_cartesian_ik_rejected"
        return None

    monkeypatch.setattr(policy, "_cartesian_plan", fail)
    return calls


def test_original_and_shorter_attempts_share_four_exit_runs(body_policy, monkeypatch):
    policy, observed, route = body_policy
    prior_entry = policy.entry_transfer_path
    routes = shortened_routes(policy, route)
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: routes)
    monkeypatch.setattr(door_entry_routes, "route_clear", lambda *args: True)
    contractions = []

    def shorter(robot, frame, geometry, endpoint, *args):
        contractions.append(endpoint.copy())
        target = endpoint.copy()
        start = robot.pose(frame).translation
        target.translation = start+(endpoint.translation-start)*.5
        return (target,), 2

    monkeypatch.setattr(door_exit_routes, "_shorter_parked_exit", shorter)
    calls = reject_every_exit(policy, monkeypatch)
    assert body_plan(policy, observed) is None
    assert calls == [(index, "original") for index in range(4)]
    assert not contractions and len(policy.compound_attempts) == 4
    assert not policy.inside_path_clear and policy.entry_transfer_path is prior_entry


def test_a_later_original_success_keeps_its_numerical_branch(body_policy, monkeypatch):
    policy, observed, route = body_policy
    routes = shortened_routes(policy, route)[:3]
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: routes)
    monkeypatch.setattr(door_exit_routes, "_shorter_parked_exit",
                        lambda *args: pytest.fail("a later original success must avoid extra geometry work"))
    real_plan = policy._cartesian_plan
    calls = []

    def plan(*args, attempt, **kwargs):
        if attempt["stage"] == "body_exit":
            calls.append((attempt["candidate_index"], attempt["exit_variant"]))
            if attempt["candidate_index"] < 2:
                policy.plan_status = "cartesian_cartesian_ik_rejected"
                return None
        return real_plan(*args, attempt=attempt, **kwargs)

    monkeypatch.setattr(policy, "_cartesian_plan", plan)
    assert body_plan(policy, observed) is not None
    assert calls == [(0, "original"), (1, "original"), (2, "original")]
    assert policy.certificate.success and policy.inside_path_clear


def test_filtered_originals_leave_budget_for_shorter_attempts(body_policy, monkeypatch):
    policy, observed, route = body_policy
    routes = shortened_routes(policy, route)[:4]
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: routes)
    blocked = {tuple(candidate[-1].translation) for candidate in routes[::2]}
    monkeypatch.setattr(door_entry_routes, "route_clear",
                        lambda robot, frame, geometry, candidate, *args:
                        tuple(candidate[-1].translation) not in blocked)

    def shorter(robot, frame, geometry, endpoint, *args):
        target = endpoint.copy()
        start = robot.pose(frame).translation
        target.translation = start+(endpoint.translation-start)*.5
        return (target,), 2

    monkeypatch.setattr(door_exit_routes, "_shorter_parked_exit", shorter)
    calls = reject_every_exit(policy, monkeypatch)
    assert body_plan(policy, observed) is None
    assert calls == [(1, "original"), (3, "original"),
                     (1, "sweep_shortened"), (3, "sweep_shortened")]
    assert not policy.inside_path_clear and policy._body_withdrawal_path is None


def test_uncertified_shorter_geometry_keeps_original_candidate_search(body_policy, monkeypatch):
    policy, observed, route = body_policy
    routes = shortened_routes(policy, route)
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: routes)
    monkeypatch.setattr(door_entry_routes, "route_clear", lambda *args: True)
    checks = []
    monkeypatch.setattr(door_exit_routes, "_shorter_parked_exit", lambda *args: checks.append(True))
    calls = reject_every_exit(policy, monkeypatch)
    assert body_plan(policy, observed) is None
    assert calls == [(index, "original") for index in range(4)]
    assert not checks  # No geometry work after the original numeric budget is consumed.


def test_explicit_exit_routes_keep_their_original_budget_and_order(body_policy, monkeypatch):
    policy, observed, route = body_policy
    routes = shortened_routes(policy, route)
    monkeypatch.setattr(door_entry_routes, "route_clear", lambda *args: True)
    monkeypatch.setattr(door_exit_routes, "_shorter_parked_exit",
                        lambda *args: pytest.fail("the explicit route owner retains its behavior"))
    calls = reject_every_exit(policy, monkeypatch)
    assert body_plan(policy, observed, exits=routes) is None
    assert calls == [(index, "original") for index in range(5)]


def test_shorter_exit_without_entry_cannot_publish_or_release_carrier(body_policy, monkeypatch):
    policy, observed, _ = body_policy
    reject_original(policy, monkeypatch)
    monkeypatch.setattr(policy, "_body_entry", lambda *args: None)
    before = dict(policy.carrier_positions)
    assert body_plan(policy, observed) is None
    assert policy.compound_attempts[1]["exit_variant"] == "sweep_shortened"
    assert policy.compound_attempts[1]["status"] == "succeeded"
    assert policy.carrier_positions == before and not policy.inside_path_clear
    assert not policy.wholebody_withdrawal_certified and policy._body_withdrawal_path is None


def test_shorter_route_must_still_pass_current_scene_clearance(body_policy, monkeypatch):
    policy, observed, route = body_policy
    origin = policy.robot.pose(policy.pull.frame).translation.copy()
    original_length = float(np.linalg.norm(route[-1].translation-origin))
    real_clear = door_entry_routes.route_clear
    examined = []

    def clear(robot, frame, geometry, candidate, obstacles, clearance):
        length = float(np.linalg.norm(candidate[-1].translation-origin))
        examined.append(length)
        return length >= original_length-1e-12 and real_clear(
            robot, frame, geometry, candidate, obstacles, clearance)

    monkeypatch.setattr(door_entry_routes, "route_clear", clear)
    calls = reject_every_exit(policy, monkeypatch)
    assert body_plan(policy, observed) is None
    assert calls == [(0, "original")] and len(examined) == 2
    assert examined[1] < examined[0] and not policy.inside_path_clear
