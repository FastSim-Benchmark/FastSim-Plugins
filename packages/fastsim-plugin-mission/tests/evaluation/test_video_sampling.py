import pytest

from fastsim_plugin_mission.evaluation.video_sampling import capture_gap_audit


def test_one_missing_camera_sample_uses_audited_bounded_hold():
    value = capture_gap_audit({"camera": [11838, 11844, 11856, 11862]}, physics_hz=60, capture_hz=10)
    assert value["maximum_allowed_gap_ticks"] == 15
    assert value["max_capture_gap_ticks"]["camera"] == 12
    assert value["held_frame_intervals"]["camera"] == [
        dict(
            from_tick=11844,
            to_tick=11856,
            gap_s=0.2,
            estimated_missing_frames=1,
        )
    ]
    assert value["fabricated_frames"] is False


def test_long_camera_freeze_still_rejects_video():
    with pytest.raises(ValueError, match="bounded video gap"):
        capture_gap_audit({"camera": [0, 6, 30]}, physics_hz=60, capture_hz=10)


def test_regular_sampling_needs_no_missing_frame_hold():
    value = capture_gap_audit({"arbitrary": [0, 6, 12, 18]}, physics_hz=60, capture_hz=10)
    assert value["held_frame_intervals"] == {"arbitrary": []}
    with pytest.raises(ValueError, match="unordered"):
        capture_gap_audit({"bad": [0, 6, 6]}, physics_hz=60, capture_hz=10)
