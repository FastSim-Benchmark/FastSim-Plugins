"""Extra jaw clearance remains conditional at its own fresh physical capture."""

from copy import copy
from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task import test_serial_prepared_command as fixtures

from fastsim_plugin_mission.task.motions import cartesian_frame_plan

np = pytest.importorskip("numpy")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
prepared = fixtures.prepared


@pytest.fixture
def physical_case(prepared, monkeypatch):
    execution, policy, observed, _, _, _, _ = prepared
    robot = execution.robot
    robot.update(robot.configuration(observed.positions))
    policy.release_unloading = policy.release_clearance_opening = True
    policy._release_unload_goal_world = observed.world_from_model*robot.pose(policy.pull.frame)
    policy._release_unload_progress_time = observed.timestamp
    calls = []
    class Opening:
        owner = "robot"
        closure_signature = ()
        status = "admitted_model_path"
        minimum_clearance_m = .0025
        sample_count = 17
        refinement_count = 0

        def admit(self, raw, targets, obstacles, duration, *, retain_grasp_contact=True):
            calls.append((dict(raw), dict(targets), retain_grasp_contact))
            return True

    execution._release_opening = Opening()
    sequence = iter((None, "strict_tool_scene_clearance:finger:handle", None))
    monkeypatch.setattr(cartesian_frame_plan, "validate_cartesian_path", lambda *args, **kwargs: next(sequence))
    return execution, policy, observed, calls


def admit(case, observed=None):
    execution, _, source, _ = case
    observed = source if observed is None else observed
    requested = {"grip": observed.positions["grip"]+.0005}
    return execution.admit_physical_release(observed, SimpleNamespace(point_closures=()), requested, .05)


def test_extra_jaw_admission_checks_fresh_state_and_uses_strict_handle_sweep(physical_case):
    execution, policy, observed, calls = physical_case
    before = policy._release_unload_goal_world.homogeneous.copy()
    result = admit(physical_case)
    assert result["grip"] == pytest.approx(observed.positions["grip"]+.000125)
    assert len(calls) == 1 and calls[0][0] == observed.positions and calls[0][2] is False
    np.testing.assert_array_equal(policy._release_unload_goal_world.homogeneous, before)
    assert policy._release_unload_progress_time == observed.timestamp
    assert execution.diagnostics["release_opening_status"] == "admitted_model_path"


@pytest.mark.parametrize("failure", ["goal", "waiting", "carrier", "door", "quiet", "deadline"])
def test_extra_jaw_admission_rejects_fresh_invalid_conditions_with_full_actual_hold(physical_case, failure):
    execution, policy, observed, calls = physical_case
    positions = dict(observed.positions)
    if failure == "goal":
        positions["right_x"] += execution.config.alignment_tolerance_m+.0001
    elif failure == "waiting":
        positions["left_x"] += execution.config.alignment_tolerance_m+.0001
    elif failure == "carrier":
        displacement = execution.config.alignment_tolerance_m+.0001
        positions["carrier_x"] += displacement
        positions["left_x"] -= displacement
        positions["right_x"] -= displacement
    fresh = replace(observed, positions=positions)
    if failure == "door":
        fresh = replace(fresh, measured_angle=observed.measured_angle+.03)
    elif failure == "quiet":
        panel = replace(observed.obstacles[0], angular_velocity=np.array([0., 1., 0.]))
        fresh = replace(fresh, obstacles=(panel, observed.obstacles[1]))
    elif failure == "deadline":
        fresh = replace(fresh, timestamp=observed.timestamp+max(5., 100*execution.config.dt)+.001)
    assert admit(physical_case, fresh) == {"grip": fresh.positions["grip"]}
    assert not calls
    assert policy.release_clearance_opening and not policy.primary_cleared


@pytest.mark.parametrize("failure", ["raw", "drive_clear", "drive_invalid"])
def test_extra_jaw_admission_requires_clear_raw_and_still_valid_uncleared_driver(
    physical_case, monkeypatch, failure,
):
    execution, policy, observed, calls = physical_case
    if failure == "drive_clear":
        execution.command_q = execution.robot.configuration({
            **observed.positions, "right_x": observed.positions["right_x"]-.015,
        })
        assert policy._issued_release_handle_ready(execution.command_q, observed.obstacles)
    sequence = iter({"raw": ("strict_tool_scene_clearance",),
                     "drive_clear": (None, None),
                     "drive_invalid": (None, "handle_clearance", "self_collision")}[failure])
    monkeypatch.setattr(cartesian_frame_plan, "validate_cartesian_path", lambda *args, **kwargs: next(sequence))
    assert admit(physical_case) == {"grip": observed.positions["grip"]}
    assert not calls
    assert execution.diagnostics["release_opening_status"] == {
        "raw": "raw_clearance_lost", "drive_clear": "drive_already_clear",
        "drive_invalid": "drive_reference_invalid",
    }[failure]


def test_retained_extra_opening_cannot_reuse_an_old_at_goal_witness(prepared):
    execution, _, observed, _, _, _, _ = prepared
    snapshot = execution._prepared_command
    policy = copy(snapshot.policy)
    policy.release_unloading = policy.release_clearance_opening = True
    execution.robot.update(execution.robot.configuration(observed.positions))
    policy._release_unload_goal_world = observed.world_from_model*execution.robot.pose(policy.pull.frame)
    execution._prepared_command = replace(snapshot, policy=policy)
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions={**observed.positions, "right_x": observed.positions["right_x"]+.0021})
    before = fixtures.history(execution.handoff)
    with pytest.raises(RuntimeError, match="clearance opening lost its original unload goal"):
        fixtures.revalidate(execution, fresh)
    assert fixtures.history(execution.handoff) == before
    assert execution._prepared_revalidation_positions() is None


def test_extra_opening_requires_the_existing_drive_tracking_budget(physical_case):
    execution, _, observed, calls = physical_case
    execution.command_q = execution.robot.configuration({
        **observed.positions, "left_x": observed.positions["left_x"]+execution.config.max_tracking_error_si+.001,
    })
    assert admit(physical_case) == {"grip": observed.positions["grip"]}
    assert not calls and execution.diagnostics["release_opening_status"] == "drive_tracking_lost"


def test_extra_opening_rejects_a_nonfinite_capture_time(physical_case):
    with pytest.raises(ValueError, match="finite captured timestamp"):
        admit(physical_case, replace(physical_case[2], timestamp=float("nan")))


def test_extra_opening_preserves_raw_roundoff_geometry_and_checks_legal_recovery(physical_case, monkeypatch):
    execution, _, observed, calls = physical_case
    raw = replace(observed, positions={**observed.positions, "grip": .0400003})
    inspected = []

    def check(planner, configurations, obstacles, held, **kwargs):
        inspected.append(tuple(execution.robot.positions(q) for q in configurations))
        return None

    monkeypatch.setattr(cartesian_frame_plan, "validate_cartesian_path", check)
    assert admit(physical_case, raw) == {"grip": .0400003}
    assert len(inspected[0]) == 2
    assert inspected[0][0]["grip"] == .0400003 and inspected[0][1]["grip"] == .04
    assert raw.positions["grip"] == .0400003 and not calls
