import math

import pytest

from fastsim_plugin_mission.evaluation.grasp_motion import GraspMotionConfig, GraspMotionDetector
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, PoseFact


def snapshot(tick, object_xyz, gripper_xyz, *, speed=(0.0, 0.0, 0.0), object_degrees=0.0, time_s=None):
    stamp = EvidenceStamp("grasp-test", 1, tick, tick / 10 if time_s is None else time_s,
                          tick + 1, tick + 1, 1, "a" * 64, 1, tick)
    angle = math.radians(object_degrees) / 2
    poses = (
        PoseFact("objects.plate", None, "world", object_xyz, (0.0, 0.0, math.sin(angle), math.cos(angle)), speed),
        PoseFact("robots.g2", "right-gripper", "world", gripper_xyz, (0.0, 0.0, 0.0, 1.0), (0, 0, 0)),
    )
    return EvaluationSnapshot(
        stamp, ("objects.plate", "robots.g2"), (("right-gripper", "robots.g2"),), poses, (), ()
    )


def test_position_trigger_and_relative_pose_stability_ignore_velocity():
    detector = GraspMotionDetector(GraspMotionConfig(
        "objects.plate", "robots.g2", "right-gripper",
        motion_position_threshold_m=0.005,
        tau_s=0.2,
        stability_duration_s=0.2,
        position_tolerance_m=0.001,
        rotation_tolerance_rad=math.radians(1),
        max_gap_s=0.2,
    ))
    assert detector.update(snapshot(0, (0, 0, 0), (0, 0, 0.2), speed=(100, 0, 0)))["state"] == "waiting_for_motion"
    assert detector.update(snapshot(1, (0.005, 0, 0), (0, 0, 0.2)))["state"] == "grace"
    assert detector.update(snapshot(2, (0.005, 0, 0), (0, 0, 0.2)))["state"] == "grace"
    assert detector.update(snapshot(3, (0.005, 0, 0), (0.005, 0, 0.2)))["state"] == "verifying"
    assert detector.update(snapshot(4, (0.005, 0, 0), (0.005, 0, 0.2)))["state"] == "verifying"
    result = detector.update(snapshot(5, (0.005, 0, 0), (0.005, 0, 0.2)))
    assert result["state"] == "passed"
    assert result["passed"] is True


def test_default_grasp_rule_is_fifty_mm_thirty_degrees_and_three_quarter_second():
    config = GraspMotionConfig("objects.plate", "robots.g2", "right-gripper")
    assert config.position_tolerance_m == 0.050
    assert config.rotation_tolerance_rad == pytest.approx(math.radians(30))
    assert config.stability_duration_s == 0.75


@pytest.mark.parametrize("drift_m,degrees,passed", [
    (0.04999, 29.99, True),
    (0.05001, 0, False),
    (0, 30.01, False),
])
def test_default_grasp_rule_checks_both_tolerances_and_full_stability_interval(drift_m, degrees, passed):
    detector = GraspMotionDetector(GraspMotionConfig("objects.plate", "robots.g2", "right-gripper"))
    for time_s in (0, 0.25, 0.5, 0.75, 1.0, 1.25):
        moved = 0.01 if time_s else 0
        result = detector.update(snapshot(round(time_s * 60), (moved, 0, 0), (moved, 0, 0.2), time_s=time_s))
    assert result["state"] == "verifying"
    assert result["t0_s"] == 1.25
    for time_s in (1.5, 1.75, 1.99):
        result = detector.update(snapshot(round(time_s * 60), (0.01 + drift_m, 0, 0), (0.01, 0, 0.2),
                                          object_degrees=degrees, time_s=time_s))
    assert result["passed"] is False
    assert result["state"] == ("verifying" if passed else "failed")
    result = detector.update(snapshot(120, (0.01 + drift_m, 0, 0), (0.01, 0, 0.2),
                                      object_degrees=degrees, time_s=2.0))
    assert result["passed"] is passed
    assert result["state"] == ("passed" if passed else "failed")
    assert result["relative_position_error_m"] == pytest.approx(drift_m)
    assert result["relative_rotation_error_rad"] == pytest.approx(math.radians(degrees), abs=1e-12)
