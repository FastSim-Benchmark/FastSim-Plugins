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


def lifted_detector(**overrides):
    return GraspMotionDetector(GraspMotionConfig(
        'objects.plate', 'robots.g2', 'right-gripper',
        tau_s=.2, stability_duration_s=.3, minimum_lift_m=.03, **overrides))


def test_lift_policy_rejects_push_then_stationary_hand_and_object():
    detector = lifted_detector()
    for tick in range(31):
        x = .08 if tick else 0
        result = detector.update(snapshot(tick, (x, 0, 0), (x, 0, .2)))
        assert not result['passed']
    assert result['state'] == 'waiting_for_lift'
    assert result['reason'] == 'sustained_lift_not_observed'


def test_lift_policy_does_not_accumulate_brief_bounces():
    detector = lifted_detector()
    for tick in range(31):
        z = .04 if tick % 3 else 0
        result = detector.update(snapshot(tick, (0, 0, z), (0, 0, z + .2)))
        assert not result['passed']


def test_lift_policy_accepts_sustained_lift_and_stationary_hold():
    detector = lifted_detector()
    for tick in range(7):
        z = .04 if tick else 0
        result = detector.update(snapshot(tick, (0, 0, z), (0, 0, z + .2)))
        if tick < 6:
            assert not result['passed']
    assert result['passed'] and result['lift_m'] == pytest.approx(.04)


def test_lift_policy_can_observe_real_pickup_after_initial_push():
    detector = lifted_detector()
    for tick in range(20):
        z = .04 if tick >= 10 else 0
        result = detector.update(snapshot(tick, (.08 if tick else 0, 0, z), (.08, 0, z + .2)))
    assert result['passed']


def test_lift_policy_still_rejects_object_slipping_away_from_hand():
    detector = lifted_detector()
    for tick in range(7):
        z = .04 if tick else 0
        x = .06 if tick >= 4 else 0
        result = detector.update(snapshot(tick, (x, 0, z), (0, 0, z + .2)))
    assert not result['passed'] and result['state'] == 'failed'


def test_lift_policy_is_explicitly_versioned_and_frozen_policy_unchanged():
    from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
    atom = dict(id='pick', kind='grasp', object_entity_id='objects.plate',
                robot_entity_id='robots.g2', gripper_owner_link='right-gripper')
    def compile_atom(**extra):
        return compile_spec({'evaluation': {'atomic_tasks': [dict(atom, **extra)]}},
                            sample_id='lift-test', duration_s=60)['atoms'][0]
    old = compile_atom(grasp_policy='relative_stability/2')
    assert old['grasp_policy'] == 'relative_stability/2'
    assert old['grasp_rule']['minimum_lift_m'] == 0
    new = compile_atom()
    assert new['grasp_rule']['minimum_lift_m'] == .01
    assert compile_atom(grasp_policy='lift_once/1')['grasp_rule']['minimum_lift_m'] == .03
    assert compile_atom(grasp_rule={'minimum_lift_m': .02})['grasp_rule']['minimum_lift_m'] == .02
    for value in [0, -1, float('nan'), True]:
        with pytest.raises(ValueError):
            compile_atom(grasp_policy='lifted_relative_stability/1', grasp_rule={'minimum_lift_m': value})
    with pytest.raises(ValueError):
        compile_atom(grasp_policy='relative_stability/2', grasp_rule={'minimum_lift_m': .03})
