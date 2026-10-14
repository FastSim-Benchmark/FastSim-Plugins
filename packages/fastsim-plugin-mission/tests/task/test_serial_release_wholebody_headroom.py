"""Whole-body release reserves headroom before handing off the carrier."""

from dataclasses import replace

import pytest
from tests.task import test_serial_release_readiness_consistency as fixtures

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
physical_ready = fixtures.physical_ready


def wholebody_case(physical_ready, gap):
    case = physical_ready(gap)
    execution, policy, actual, _, _ = case
    policy.withdrawal_strategy = "whole_body"
    required = policy.config.safe_distance+2*policy.config.alignment_tolerance_m
    if gap == required:
        # Keep an inclusive exact boundary without adding a production epsilon.
        for _ in range(8):
            if fixtures.reserve.issued_handle_gap(policy, actual) >= required:
                break
            policy._issued_positions["right_x"] = float(np.nextafter(policy._issued_positions["right_x"], -np.inf))
        execution.command_q = execution.robot.configuration(policy._issued_positions)
        assert required <= fixtures.reserve.issued_handle_gap(policy, actual) <= required+1e-14
    return case


@pytest.mark.parametrize("gap", [.004, .0041, .005999])
def test_four_to_six_mm_keeps_c0_pending_and_c2_opening(physical_ready, gap):
    case = wholebody_case(physical_ready, gap)
    execution, policy, actual, _, opening = case
    assert fixtures.reserve.issued_handle_gap(policy, actual) == pytest.approx(gap, abs=1e-14)
    assert not policy._release_references_clear(actual, actual.obstacles)
    assert not policy._issued_release_handle_ready(execution.command_q, actual.obstacles)
    assert fixtures.admit_without_history_changes(case) == {
        "grip": pytest.approx(actual.positions["grip"]+.000125),
    }
    assert opening.status == "admitted_model_path" and opening.sample_count == 17
    assert execution.diagnostics["release_opening_status"] == "admitted_model_path"
    assert policy.release_unloading and not policy.primary_cleared


@pytest.mark.parametrize("gap", [.006, .0061, .009])
def test_six_mm_boundary_and_larger_drive_stop_both_c0_and_c2(physical_ready, monkeypatch, gap):
    case = wholebody_case(physical_ready, gap)
    execution, policy, actual, _, opening = case
    assert policy._release_references_clear(actual, actual.obstacles)
    assert policy._issued_release_handle_ready(execution.command_q, actual.obstacles)
    monkeypatch.setattr(opening, "admit", lambda *args, **kwargs: pytest.fail("Ready drive must not open again"))
    assert fixtures.admit_without_history_changes(case) == {"grip": actual.positions["grip"]}
    assert execution.diagnostics["release_opening_status"] == "drive_already_clear"
    assert not policy.primary_cleared and policy.release_unloading


@pytest.mark.parametrize("phase,strategy", [
    ("release", "carrier_held"), ("withdraw", "whole_body"),
    ("enter", "whole_body"), ("settle", "whole_body"), ("pull", "whole_body"),
])
def test_other_stages_and_carrier_held_release_keep_the_four_mm_boundary(physical_ready, phase, strategy):
    execution, policy, actual, _, _ = physical_ready(.004)
    policy.phase, policy.withdrawal_strategy = phase, strategy
    assert policy._issued_release_handle_ready(execution.command_q, actual.obstacles)
    below = dict(policy._issued_positions)
    below["right_x"] += .000001
    assert not policy._issued_release_handle_ready(execution.robot.configuration(below), actual.obstacles)


def test_fixed_noncontact_palm_also_requires_six_mm_without_mutating_fk(physical_ready):
    from fastsim_wholebody_qp.model import distance

    execution, policy, actual, _, _ = wholebody_case(physical_ready, .007)
    robot = execution.robot
    robot.update(execution.command_q)
    handle = actual.obstacles[1]
    pose = robot.pose(policy.pull.frame).copy()
    pose.translation += pose.rotation@np.array([.011, 0., 0.])
    handle = replace(handle, pose=pose)
    gaps = {robot.model.frames[item.parentFrame].name:
            float(distance(item.geometry, robot.data.oMi[item.parentJoint]*item.placement,
                           handle.shape, handle.pose)[0]) for item in policy.pull_body_geometry}
    assert "right" not in policy.pull.contact_frames and gaps["right"] == pytest.approx(.005)
    assert min(gaps[name] for name in policy.pull.contact_frames) > .006
    robot.update(robot.configuration(actual.positions))
    poses = tuple(item.homogeneous.copy() for item in robot.data.oMi)
    assert not policy._issued_release_handle_ready(execution.command_q, (actual.obstacles[0], handle))
    for expected, pose in zip(poses, robot.data.oMi, strict=True):
        np.testing.assert_array_equal(expected, pose.homogeneous)


def test_headroom_does_not_raise_other_scene_two_mm_floor(physical_ready):
    case = wholebody_case(physical_ready, .007)
    execution, policy, actual, catalog, opening = case
    robot = execution.robot
    robot.update(execution.command_q)
    pose = robot.pose("finger").copy()
    pose.translation += pose.rotation@np.array([.009, 0., 0.])
    rim = fixtures.Obstacle("other_rim", fixtures.coal.Sphere(.003), pose)
    actual = replace(actual, obstacles=(*actual.obstacles, rim))
    assert policy._release_references_clear(actual, actual.obstacles)
    assert fixtures.admit_without_history_changes((execution, policy, actual, catalog, opening)) == {
        "grip": actual.positions["grip"],
    }
