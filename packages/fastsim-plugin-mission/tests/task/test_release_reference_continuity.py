"""One captured linkage branch certifies measured and acknowledged jaw paths."""

import math
from dataclasses import replace

import pytest
from tests.task import test_release_opening as fixtures
from tests.task import test_serial_physical_opening_cap as physical

from fastsim_plugin_mission.task.motions.door_execution import _FreshReleaseReferenceStopTargets
from fastsim_plugin_mission.task.motions.release_opening import ReleaseOpening

opening_scene = fixtures.scene
scene = physical.scene
release_scene = physical.release_scene
serial_scene = physical.serial_scene
shared_carrier_scene = physical.shared_carrier_scene
controller = physical.controller
prepared = physical.prepared
physical_ordinary = physical.physical_ordinary


def test_acknowledged_start_keeps_the_original_raw_contact_anchor(opening_scene, monkeypatch):
    release, state, handle, _ = opening_scene
    sweep = fixtures.opening(opening_scene)
    measured = dict(state.positions)
    floors, segments = [], []
    original = sweep._certify_interval

    def inspect(first, second, previous, current, obstacles, contact_floors, duration):
        floors.append(contact_floors)
        segments.append((dict(first), dict(second)))
        return original(first, second, previous, current, obstacles, contact_floors, duration)

    monkeypatch.setattr(sweep, "_certify_interval", inspect)
    assert sweep._admit_reference_path(measured, {"grip": .0002}, {"grip": .0005}, (handle,), .02)
    assert sweep.sample_count == len(segments) == 51
    assert len({id(value) for value in floors}) == 1
    assert segments[0][0] == segments[17][0] == measured
    assert segments[34][0]["grip"] == .0002 and segments[-1][1]["grip"] == .0005
    assert state.positions == measured
    positions = release.robot.positions(release.robot.configuration(state.positions))
    assert {name: positions[name] for name in release.robot.independent} == measured


def test_previous_reference_collision_cannot_be_hidden_by_a_safe_final_opening(opening_scene):
    _, state, handle, _ = opening_scene
    sweep = fixtures.opening(opening_scene)
    # The original raw-to-end proof still passes. Only the extra previous
    # drive correction intersects this rim, so recertifying the end is insufficient.
    measured = {**state.positions, "grip": .004}
    rim = fixtures.blocker("previous-rim", (0., -.001, 0.))
    assert sweep.admit(measured, {"grip": .0045}, (handle, rim), .02)
    assert not sweep._admit_reference_path(measured, {"grip": .0005}, {"grip": .0045},
                                          (handle, rim), .02)
    assert sweep.status == "opening_scene_sweep"


@pytest.mark.parametrize("previous", [{}, {"grip": float("nan")}, {"grip": True}, {"other": 0.}])
def test_reference_layout_and_finite_values_are_not_inferred_from_measured_positions(opening_scene, previous):
    _, state, handle, _ = opening_scene
    with pytest.raises(ValueError, match="reference"):
        fixtures.opening(opening_scene)._admit_reference_path(
            state.positions, previous, {"grip": .0005}, (handle,), .02,
        )


def test_existing_admit_default_keeps_its_original_single_path(opening_scene):
    _, state, handle, _ = opening_scene
    sweep = fixtures.opening(opening_scene)
    assert sweep.admit(state.positions, {"grip": .0005}, (handle,), .02)
    assert sweep.sample_count == 17


def test_strict_opening_does_not_gain_grasp_contact_from_the_previous_drive(opening_scene):
    _, state, handle, _ = opening_scene
    sweep = fixtures.opening(opening_scene)
    measured = {**state.positions, "grip": .0015}
    assert not sweep._admit_reference_path(measured, {"grip": .0017}, {"grip": .002}, (handle,), .02,
                                          retain_grasp_contact=False)


def test_moving_obstacle_padding_is_kept_for_all_three_paths(opening_scene):
    import numpy as np

    _, state, handle, _ = opening_scene
    moving = replace(handle, linear_velocity=np.array([1., 0., 0.]))
    assert not fixtures.opening(opening_scene)._admit_reference_path(
        state.positions, {"grip": .0002}, {"grip": .0005}, (moving,), .02,
    )


@pytest.mark.parametrize("direction", [1., -1.])
@pytest.mark.parametrize("previous_fraction", [0., .5, 1.])
def test_fresh_execution_keeps_raw_cap_and_certifies_the_true_previous_reference(
    physical_ordinary, direction, previous_fraction,
):
    execution, policy, source, catalog, calls = physical_ordinary
    current = .002
    state = replace(source, positions={**source.positions, "grip": current})
    limit = .04 if direction > 0 else 0.
    policy.pull = replace(policy.pull, open_joints={"grip": limit})
    policy.release.pull = policy.pull
    policy.release._directions["grip"] = direction
    cap = policy.release._physical_opening_step("grip")
    previous = {"grip": current+direction*cap*previous_fraction}
    before = (dict(state.positions), execution.command_q.copy(), policy.release.progress_time,
              policy.release._started, policy.last_progress, policy.certified_angle)
    result = execution._admit_physical_release_reference(
        state, catalog, {"grip": limit}, .1, previous_positions=previous,
    )
    assert result == {"grip": current+direction*cap}
    assert not calls  # The private flow does not first repeat public raw-to-end admission.
    assert execution.diagnostics["release_reference_mode"] == "acknowledged_opening"
    assert execution._release_opening.sample_count == 51
    assert state.positions == before[0]
    physical.np.testing.assert_array_equal(execution.command_q, before[1])
    assert (policy.release.progress_time, policy.release._started, policy.last_progress,
            policy.certified_angle) == before[2:]


@pytest.mark.parametrize("direction", [1., -1.])
@pytest.mark.parametrize("invalid", ["missing", "nonfinite", "lower", "upper"])
def test_execution_rejects_invalid_reference_before_considering_a_budget_stop(
    physical_ordinary, direction, invalid,
):
    execution, policy, source, catalog, _ = physical_ordinary
    state = replace(source, positions={**source.positions, "grip": .002})
    limit = .04 if direction > 0 else 0.
    policy.pull = replace(policy.pull, open_joints={"grip": limit})
    policy.release.pull = policy.pull
    policy.release._directions["grip"] = direction
    previous = {"grip": -.001 if invalid == "lower" else .041}
    if invalid == "missing":
        previous = {}
    elif invalid == "nonfinite":
        previous = {"grip": float("nan")}
    progress = policy.release.progress_time, policy.release._started, policy.last_progress
    with pytest.raises((ValueError, RuntimeError), match="reference"):
        execution._admit_physical_release_reference(state, catalog, {"grip": limit}, .1,
                                                    previous_positions=previous)
    assert (policy.release.progress_time, policy.release._started, policy.last_progress) == progress


@pytest.mark.parametrize("failure", ["stationary", "angle", "quiet", "cleared"])
def test_original_fresh_stop_keeps_raw_start_even_with_an_outward_previous_drive(physical_ordinary, failure):
    execution, policy, source, catalog, calls = physical_ordinary
    state = replace(source, positions={**source.positions, "grip": .002})
    if failure == "stationary":
        policy.door_stationary = False
    elif failure == "angle":
        state = replace(state, measured_angle=state.measured_angle+.00653)
    elif failure == "quiet":
        panel = replace(state.obstacles[0], angular_velocity=physical.np.array([0., 0., 1.]))
        state = replace(state, obstacles=(panel, state.obstacles[1]))
    else:
        policy.primary_cleared = True
    assert execution._admit_physical_release_reference(
        state, catalog, {"grip": .04}, .1, previous_positions={"grip": .0021},
    ) == {"grip": .002}
    assert not calls and execution.diagnostics["release_reference_mode"] == "captured_stop_or_mixed"


def test_real_mixed_opening_and_stop_keeps_the_original_raw_path(physical_ordinary):
    execution, policy, state, catalog, calls = physical_ordinary
    stopped = "left_x"
    policy.pull = replace(policy.pull, open_joints={"grip": .04, stopped: state.positions[stopped]})
    policy.release.pull = policy.pull
    policy.release._directions[stopped] = 1.
    result = execution._admit_physical_release_reference(
        state, catalog, dict(policy.pull.open_joints), .1,
        previous_positions={"grip": state.positions["grip"]+.0001,
                            stopped: state.positions[stopped]+.0001},
    )
    assert result == {"grip": state.positions["grip"]+.000125, stopped: state.positions[stopped]}
    assert type(result) is dict
    assert len(calls) == 1 and calls[0][0] == state.positions
    assert execution._release_opening.sample_count == 17
    assert execution.diagnostics["release_reference_mode"] == "captured_stop_or_mixed"


def test_original_raw_collision_still_requires_a_captured_stop(physical_ordinary):
    import coal
    from fastsim_wholebody_qp import Obstacle

    execution, policy, state, catalog, _ = physical_ordinary
    execution.robot.update(execution.robot.configuration(state.positions))
    rim = Obstacle("new-raw-rim", coal.Sphere(.001), execution.robot.pose(policy.pull.contact_frames[0]))
    state = replace(state, obstacles=(*state.obstacles, rim))
    before = policy.release.progress_time, policy.release._started, execution.command_q.copy()
    assert execution._admit_physical_release_reference(
        state, catalog, {"grip": .04}, .1, previous_positions={"grip": state.positions["grip"]+.00005},
    ) == {"grip": state.positions["grip"]}
    assert execution._release_opening._reference_path_index == 0
    assert execution.diagnostics["release_reference_mode"] == "captured_stop_or_mixed"
    assert (policy.release.progress_time, policy.release._started) == before[:2]
    physical.np.testing.assert_array_equal(execution.command_q, before[2])


def test_real_passive_closure_continues_from_the_projected_ack_branch(opening_scene, tmp_path, monkeypatch):
    release, robot, facts, measured, handle = fixtures.mimic_scene.__wrapped__(opening_scene, tmp_path)
    sweep = ReleaseOpening(release.config, robot, release.pull, "handle", facts,
                           ("passive", "passive_two", "other_passive"))
    seeds, predicted = [], []
    original = sweep.projector.project

    def project(seed, driven):
        seeds.append(dict(seed))
        result = original(seed, driven)
        if result.success:
            predicted.append(dict(result.positions))
        return result

    monkeypatch.setattr(sweep.projector, "project", project)
    captured = dict(measured)
    assert sweep._admit_reference_path(measured, {"grip": .0002}, {"grip": .0005}, (handle,), .02)
    assert len(seeds) == len(predicted) == 51
    assert seeds[0] == seeds[17] == {name: measured[name] for name in robot.independent}
    assert seeds[34] == predicted[33]
    assert seeds[34]["passive"] == pytest.approx(.0002, abs=1e-6)
    assert seeds[34]["passive_two"] == pytest.approx(-.0002, abs=1e-6)
    assert predicted[-1]["passive"] == pytest.approx(.0005, abs=1e-6)
    assert predicted[-1]["other_passive"] == measured["other_passive"]
    assert measured == captured


@pytest.mark.parametrize("direction", [1., -1.])
def test_budget_intersection_shortens_a_raw_leading_opening_before_all_three_proofs(
    physical_ordinary, monkeypatch, direction,
):
    execution, policy, source, catalog, _ = physical_ordinary
    previous = .002
    current = previous+direction*.00005
    state = replace(source, positions={**source.positions, "grip": current})
    limit = .04 if direction > 0 else 0.
    policy.pull = replace(policy.pull, open_joints={"grip": limit})
    policy.release.pull = policy.pull
    policy.release._directions["grip"] = direction
    cap = policy.release._physical_opening_step("grip")
    checked = []
    original = physical.release_opening.ReleaseOpening._admit_reference_path

    def inspect(sweep, raw, acknowledged, targets, *args, **kwargs):
        checked.append((dict(raw), dict(acknowledged), dict(targets)))
        return original(sweep, raw, acknowledged, targets, *args, **kwargs)

    monkeypatch.setattr(physical.release_opening.ReleaseOpening, "_admit_reference_path", inspect)
    clocks = policy.release.progress_time, policy.release._started, policy.last_progress
    result = execution._admit_physical_release_reference(
        state, catalog, {"grip": limit}, .1, previous_positions={"grip": previous},
    )
    assert result == {"grip": previous+direction*cap}
    assert direction*(result["grip"]-current) < cap
    assert checked == [(state.positions, {"grip": previous}, result)]
    assert execution._release_opening.sample_count == 51
    assert (policy.release.progress_time, policy.release._started, policy.last_progress) == clocks


@pytest.mark.parametrize("direction", [1., -1.])
@pytest.mark.parametrize("offset", [1., 1.5, -1.5])
def test_budget_empty_intersection_returns_a_full_raw_stop_without_geometry_or_clock_credit(
    physical_ordinary, direction, offset,
):
    execution, policy, source, catalog, calls = physical_ordinary
    cap = policy.release._physical_opening_step("grip")
    previous = .002
    current = previous+direction*offset*cap
    state = replace(source, positions={**source.positions, "grip": current})
    limit = .04 if direction > 0 else 0.
    policy.pull = replace(policy.pull, open_joints={"grip": limit})
    policy.release.pull = policy.pull
    policy.release._directions["grip"] = direction
    clocks = policy.release.progress_time, policy.release._started, policy.last_progress
    command = execution.command_q.copy()
    result = execution._admit_physical_release_reference(
        state, catalog, {"grip": limit}, .1, previous_positions={"grip": previous},
    )
    assert result == {"grip": current} and isinstance(result, _FreshReleaseReferenceStopTargets)
    assert execution.diagnostics["release_reference_mode"] == "captured_reference_budget_hold"
    assert execution._release_opening is None and not calls
    assert (policy.release.progress_time, policy.release._started, policy.last_progress) == clocks
    physical.np.testing.assert_array_equal(execution.command_q, command)


@pytest.mark.parametrize("direction", [1., -1.])
def test_budget_intersection_can_keep_the_same_ack_endpoint_without_progress_credit(physical_ordinary, direction):
    execution, policy, source, catalog, _ = physical_ordinary
    current = .002
    cap = policy.release._physical_opening_step("grip")
    previous = current+direction*cap
    state = replace(source, positions={**source.positions, "grip": current})
    limit = .04 if direction > 0 else 0.
    policy.pull = replace(policy.pull, open_joints={"grip": limit})
    policy.release.pull = policy.pull
    policy.release._directions["grip"] = direction
    clocks = policy.release.progress_time, policy.release._started, policy.last_progress
    assert execution._admit_physical_release_reference(
        state, catalog, {"grip": limit}, .1, previous_positions={"grip": previous},
    ) == {"grip": previous}
    assert execution._release_opening.sample_count == 51
    assert (policy.release.progress_time, policy.release._started, policy.last_progress) == clocks


@pytest.mark.parametrize("direction", [1., -1.])
@pytest.mark.parametrize("nearer", ["request", "goal"])
def test_budget_intersection_cannot_move_a_nearer_request_or_authored_goal(physical_ordinary, direction, nearer):
    execution, policy, source, catalog, _ = physical_ordinary
    current, previous = .002+direction*.00005, .002
    endpoint = current+direction*.00002
    state = replace(source, positions={**source.positions, "grip": current})
    limit = .04 if direction > 0 else 0.
    policy.pull = replace(policy.pull, open_joints={"grip": endpoint if nearer == "goal" else limit})
    policy.release.pull = policy.pull
    policy.release._directions["grip"] = direction
    result = execution._admit_physical_release_reference(
        state, catalog, {"grip": endpoint if nearer == "request" else limit}, .1,
        previous_positions={"grip": previous},
    )
    assert result == {"grip": endpoint} and execution._release_opening.sample_count == 51


@pytest.mark.parametrize("invalid_other", [False, True])
def test_one_empty_axis_stops_the_whole_group_but_cannot_hide_an_invalid_other_ACK(
    physical_ordinary, invalid_other,
):
    execution, policy, source, catalog, calls = physical_ordinary
    # Two synthetic independently controlled axes isolate all-group admission.
    # No geometry path may run: one valid axis has no feasible forward budget.
    state = replace(source, positions={**source.positions, "grip": .002})
    other = "left_x"
    policy.pull = replace(policy.pull, open_joints={"grip": .04, other: state.positions[other]+.01})
    policy.release.pull = policy.pull
    policy.release._directions[other] = 1.
    policy.release.tolerances[other] = policy.release.tolerances["grip"]
    cap = policy.release._physical_opening_step("grip")
    previous = {"grip": state.positions["grip"]-2*cap,
                other: float("nan") if invalid_other else state.positions[other]}
    if invalid_other:
        with pytest.raises(ValueError, match="reference"):
            execution._admit_physical_release_reference(
                state, catalog, dict(policy.pull.open_joints), .1, previous_positions=previous,
            )
    else:
        assert execution._admit_physical_release_reference(
            state, catalog, dict(policy.pull.open_joints), .1, previous_positions=previous,
        ) == {name: state.positions[name] for name in policy.pull.open_joints}
    assert execution._release_opening is None and not calls


@pytest.mark.parametrize("direction", [1., -1.])
@pytest.mark.parametrize("gap", [None, .5e-12, 2e-12])
def test_budget_intersection_uses_the_existing_host_stop_comparison(physical_ordinary, direction, gap):
    execution, policy, source, catalog, _ = physical_ordinary
    previous = .002
    cap = policy.release._physical_opening_step("grip")
    endpoint = previous+direction*cap
    current = math.nextafter(endpoint, previous) if gap is None else endpoint-direction*gap
    stopped = math.isclose(endpoint, current, rel_tol=0., abs_tol=1e-12)
    assert stopped is (gap is None or gap < 1e-12)
    state = replace(source, positions={**source.positions, "grip": current})
    limit = .04 if direction > 0 else 0.
    policy.pull = replace(policy.pull, open_joints={"grip": limit})
    policy.release.pull = policy.pull
    policy.release._directions["grip"] = direction
    result = execution._admit_physical_release_reference(
        state, catalog, {"grip": limit}, .1, previous_positions={"grip": previous},
    )
    assert result == {"grip": current if stopped else endpoint}
    assert isinstance(result, _FreshReleaseReferenceStopTargets) is stopped
    assert execution.diagnostics["release_reference_mode"] == (
        "captured_reference_budget_hold" if stopped else "acknowledged_opening"
    )
    assert (execution._release_opening is None) is stopped
