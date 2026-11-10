"""Progress slows before lost contact without enlarging acceptance tolerances."""

import pytest

from fastsim_plugin_mission.task.motions.grasp_progress import grasp_progress_scale


def test_aligned_grasp_keeps_nominal_progress():
    assert grasp_progress_scale(0., 0., .002, .01) == 1.
    assert grasp_progress_scale(.001, .005, .002, .01) == 1.
    assert grasp_progress_scale(.002, .01, .002, .01) == pytest.approx(.25)


def test_transverse_slip_and_tilt_independently_reduce_progress():
    radial = [grasp_progress_scale(value, 0., .002, .01) for value in (.001, .002, .004)]
    tilt = [grasp_progress_scale(0., value, .002, .01) for value in (.005, .01, .02)]
    assert 1. == radial[0] > radial[1] > radial[2] > 0.
    assert radial == tilt
    assert grasp_progress_scale(.004, .04, .002, .01) <= min(radial[1], tilt[2])


def test_tangential_preload_cannot_hide_accumulating_slip():
    assert grasp_progress_scale(0., 0., .002, .01, tangential_error_m=.002) == 1.
    assert grasp_progress_scale(0., 0., .002, .01, tangential_error_m=.004) == pytest.approx(.25)
    assert grasp_progress_scale(0., 0., .002, .01, tangential_error_m=.015) < .02
    for error in (-.001, float('nan')):
        with pytest.raises(ValueError, match="Grasp progress requires"):
            grasp_progress_scale(0., 0., .002, .01, tangential_error_m=error)


@pytest.mark.parametrize("values", [
    (-.001, 0., .002, .01), (0., -.01, .002, .01),
    (0., 0., 0., .01), (0., 0., .002, 0.),
    (float('nan'), 0., .002, .01), (0., float('inf'), .002, .01),
])
def test_unresolved_alignment_is_rejected(values):
    with pytest.raises(ValueError, match="Grasp progress requires"):
        grasp_progress_scale(*values)
