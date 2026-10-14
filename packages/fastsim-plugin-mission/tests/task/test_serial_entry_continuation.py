"""Entry pose continuation is bounded and retains the geometric route endpoints."""

import pytest

from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
pytest.importorskip("fastsim_wholebody_qp")


@pytest.fixture
def continuation():
    # This helper consumes only SE3 values; no robot, planner or policy state is needed.
    return object.__new__(SerialDoorHandoff)._entry_targets


def pose(translation=(0., 0., 0.), rotation=(0., 0., 0.)):
    return pin.SE3(pin.exp3(np.asarray(rotation, dtype=float)), np.asarray(translation, dtype=float))


def assert_pose_equal(actual, expected):
    np.testing.assert_allclose(actual.homogeneous, expected.homogeneous, atol=1e-14, rtol=0.)


def test_translation_and_rotation_are_bounded_without_losing_original_endpoints(continuation):
    start = pose((.1, .2, .3), (.25, -.15, .7))
    route = (pose((.33, -.12, .49), (.46, .35, 1.02)),
             pose((.12, .61, -.17), (-.2, .8, .4)))
    originals = [item.homogeneous.copy() for item in (start, *route)]
    targets = continuation(start, route)
    assert len(route) < len(targets) <= 600
    for previous, target in zip((start, *targets[:-1]), targets, strict=True):
        assert np.linalg.norm(target.translation-previous.translation) <= .05+1e-12
        assert np.linalg.norm(pin.log3(previous.rotation.T@target.rotation)) <= .05+1e-12
    cursor = 0
    for endpoint in route:
        indices = [index for index in range(cursor, len(targets))
                   if np.allclose(targets[index].homogeneous, endpoint.homogeneous, atol=1e-14, rtol=0.)]
        assert indices, "Every original endpoint must remain in the ordered continuation"
        cursor = indices[0]+1
    assert_pose_equal(targets[-1], route[-1])
    for actual, original in zip((start, *route), originals, strict=True):
        np.testing.assert_array_equal(actual.homogeneous, original)


def test_rotation_crossing_pi_follows_the_short_rotation(continuation):
    start = pose(rotation=(0., 0., np.pi-.03))
    endpoint = pose(rotation=(0., 0., -np.pi+.03))
    targets = continuation(start, (endpoint,))
    assert len(targets) == 2
    advances = [float(pin.log3(start.rotation.T@target.rotation)[2]) for target in targets]
    np.testing.assert_allclose(advances, [.03, .06], atol=1e-12, rtol=0.)
    for previous, target in zip((start, *targets[:-1]), targets, strict=True):
        assert np.linalg.norm(pin.log3(previous.rotation.T@target.rotation)) <= .05+1e-12
    assert_pose_equal(targets[-1], endpoint)


@pytest.mark.parametrize("route", [(), []])
def test_empty_route_is_rejected(continuation, route):
    with pytest.raises(ValueError, match="finite nonempty SE3"):
        continuation(pose(), route)


@pytest.mark.parametrize("location", ["start_translation", "start_rotation", "end_translation", "end_rotation"])
@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf")])
def test_nonfinite_start_or_endpoint_is_rejected(continuation, location, value):
    start, endpoint = pose(), pose((.1, 0., 0.))
    target = start if location.startswith("start") else endpoint
    if location.endswith("translation"):
        target.translation[0] = value
    else:
        target.rotation[0, 0] = value
    with pytest.raises(ValueError, match="finite nonempty SE3"):
        continuation(start, (endpoint,))


def test_zero_segment_preserves_the_endpoint(continuation):
    start = pose((.2, -.1, .5), (.4, -.2, .1))
    targets = continuation(start, (start.copy(),))
    assert len(targets) == 1
    assert_pose_equal(targets[0], start)


def test_zero_segment_does_not_drop_a_following_endpoint(continuation):
    start = pose()
    endpoint = pose((.09, 0., 0.))
    targets = continuation(start, (start.copy(), endpoint))
    assert_pose_equal(targets[0], start)
    assert_pose_equal(targets[-1], endpoint)


def test_total_600_target_boundary_is_accepted(continuation):
    start = pose()
    targets = continuation(start, (start.copy(),)*600)
    assert len(targets) == 600
    assert_pose_equal(targets[-1], start)


def test_total_601_target_request_is_rejected(continuation):
    start = pose()
    with pytest.raises(ValueError, match="target budget exceeded"):
        continuation(start, (start.copy(),)*601)


def test_single_segment_exceeding_total_target_budget_is_rejected(continuation):
    with pytest.raises(ValueError, match="target budget exceeded"):
        continuation(pose(), (pose((30.01, 0., 0.)),))
