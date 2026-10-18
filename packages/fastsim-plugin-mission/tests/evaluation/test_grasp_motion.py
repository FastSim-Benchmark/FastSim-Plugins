import math

from fastsim_plugin_mission.evaluation.grasp_motion import GraspMotionConfig, GraspMotionDetector
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, PoseFact


def snapshot(tick, object_xyz, gripper_xyz, *, speed=(0.0, 0.0, 0.0)):
    stamp = EvidenceStamp("grasp-test", 1, tick, tick / 10, tick + 1, tick + 1, 1, "a" * 64, 1, tick)
    poses = (
        PoseFact("objects.plate", None, "world", object_xyz, (0.0, 0.0, 0.0, 1.0), speed),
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
