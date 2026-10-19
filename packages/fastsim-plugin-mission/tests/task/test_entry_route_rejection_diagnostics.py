"""Entry rejection evidence comes from the original bounded distance checks."""

import json
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.motions.door_entry_routes import _route_clear_failure, route_clear

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
model = pytest.importorskip("fastsim_wholebody_qp.model")


def case(*, length=1., allowed_frames=(), geometry_name="finger-shape"):
    hand = pin.SE3(np.eye(3), np.array([.3, -.2, .1]))
    placement = pin.SE3(np.eye(3), np.array([.01, .02, .03]))
    geometry = SimpleNamespace(name=geometry_name, geometry=object(), parentJoint=0,
                               parentFrame=0, placement=placement)
    obstacle = SimpleNamespace(name="panel", shape=object(), pose=pin.SE3.Identity(),
                               allowed_frames=frozenset(allowed_frames))
    robot = SimpleNamespace(pose=lambda frame: hand, data=SimpleNamespace(oMi=[hand]),
                            model=SimpleNamespace(frames=[SimpleNamespace(name="finger")]))
    target = pin.SE3(hand.rotation, hand.translation + np.array([length, 0., 0.]))
    return dict(robot=robot, hand_frame="hand", hand_geometry=(geometry,), route=(target,),
                obstacles=(obstacle,), clearance=.002)


def measured(monkeypatch, value):
    calls = []

    def distance(shape, pose, obstacle_shape, obstacle_pose):
        calls.append((shape, pose.homogeneous.copy(), obstacle_shape, obstacle_pose.homogeneous.copy()))
        return value, np.zeros(3), np.zeros(3)

    monkeypatch.setattr(model, "distance", distance)
    return calls


@pytest.mark.parametrize("distance_value,reason,count", [
    (.001, "collision", 1),
    (float("nan"), "nonfinite", 1),
    (.002, "no_progress", 1),
    (.003, "budget", 256),
])
def test_first_rejection_preserves_boolean_result_and_exact_distance_count(
    monkeypatch, distance_value, reason, count,
):
    inputs = case()
    calls = measured(monkeypatch, distance_value)
    failure = _route_clear_failure(**inputs)
    assert failure is not None
    assert failure["reason"] == reason
    assert failure["hand_frame"] == "hand"
    assert failure["geometry_frame"] == "finger"
    assert failure["geometry_name"] == "finger-shape"
    assert failure["obstacle_name"] == "panel"
    assert failure["segment_index"] == 0
    assert failure["sample_index"] == count - 1
    assert failure["sample_count"] == count
    assert failure["length_m"] == pytest.approx(1.)
    assert failure["clearance_m"] == .002
    assert len(calls) == count
    diagnostic_calls = list(calls)
    calls.clear()
    assert route_clear(**inputs) is False
    assert len(calls) == count
    for diagnostic, boolean in zip(diagnostic_calls, calls, strict=True):
        assert diagnostic[0] is boolean[0]
        assert diagnostic[2] is boolean[2]
        np.testing.assert_array_equal(diagnostic[1], boolean[1])
        np.testing.assert_array_equal(diagnostic[3], boolean[3])
    if reason == "budget":
        # The last update has not been checked: report the actual 256th sample.
        assert failure["travelled_m"] == pytest.approx(255 * .9 * .001)
    expected_position = diagnostic_calls[-1][1][:3, 3]
    np.testing.assert_array_equal(failure["sample_pose"]["translation"], expected_position)
    np.testing.assert_array_equal(failure["segment_endpoint"]["translation"],
                                  inputs["route"][0].translation)


@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf")])
def test_nonfinite_distance_is_none_in_detached_json_evidence(monkeypatch, value):
    calls = measured(monkeypatch, value)
    failure = _route_clear_failure(**case())
    assert failure["reason"] == "nonfinite"
    assert failure["distance_m"] is None
    assert failure["gap_m"] is None
    assert json.loads(json.dumps(failure, allow_nan=False)) == failure
    assert len(calls) == 1


def test_success_uses_the_same_single_distance_and_returns_no_rejection(monkeypatch):
    inputs = case()
    calls = measured(monkeypatch, 2.)
    assert _route_clear_failure(**inputs) is None
    assert len(calls) == 1
    calls.clear()
    assert route_clear(**inputs) is True
    assert len(calls) == 1


@pytest.mark.parametrize("empty_route", [False, True])
def test_zero_length_certifies_its_start_before_no_progress(monkeypatch, empty_route):
    inputs = case(length=0.)
    if empty_route:
        inputs["route"] = ()
    calls = measured(monkeypatch, .002)
    assert _route_clear_failure(**inputs) is None
    assert len(calls) == 1
    calls = measured(monkeypatch, .001)
    failure = _route_clear_failure(**inputs)
    assert failure["reason"] == "collision"
    assert failure["length_m"] == 0.
    assert failure["travelled_m"] == 0.
    assert failure["sample_index"] == 0
    assert len(calls) == 1


def test_exemption_is_per_geometry_frame_and_records_the_first_remaining_pair(monkeypatch):
    inputs = case(allowed_frames={"finger"})
    hand_geometry = inputs["hand_geometry"][0]
    inputs["robot"].model.frames.append(SimpleNamespace(name="wrist"))
    wrist = SimpleNamespace(name="wrist-shape", geometry=object(), parentJoint=0,
                            parentFrame=1, placement=hand_geometry.placement.copy())
    inputs["hand_geometry"] += (wrist,)
    calls = measured(monkeypatch, .001)
    failure = _route_clear_failure(**inputs)
    assert failure["geometry_frame"] == "wrist"
    assert failure["geometry_name"] == "wrist-shape"
    assert len(calls) == 1
    assert calls[0][0] is wrist.geometry
    inputs["hand_geometry"] = (hand_geometry,)
    calls.clear()
    assert _route_clear_failure(**inputs) is None
    assert not calls


def test_later_segment_witness_uses_its_actual_collider_start_and_stops_first(monkeypatch):
    inputs = case()
    hand = inputs["robot"].pose("hand")
    first = pin.SE3(hand.rotation, hand.translation + np.array([.1, 0., 0.]))
    second = pin.SE3(hand.rotation, hand.translation + np.array([.1, 1., 0.]))
    inputs["route"] = first, second
    calls = []

    def distance(shape, pose, obstacle_shape, obstacle_pose):
        calls.append(pose.homogeneous.copy())
        return (.202 if len(calls) == 1 else .001), np.zeros(3), np.zeros(3)

    monkeypatch.setattr(model, "distance", distance)
    failure = _route_clear_failure(**inputs)
    assert failure["segment_index"] == 1
    assert failure["sample_index"] == 0
    assert len(calls) == 2
    np.testing.assert_array_equal(failure["sample_pose"]["translation"], calls[-1][:3, 3])
    np.testing.assert_allclose(calls[-1][:3, 3],
                               first.translation + inputs["hand_geometry"][0].placement.translation)
    np.testing.assert_array_equal(failure["segment_endpoint"]["translation"], second.translation)


def test_diagnostic_does_not_mutate_inputs_or_retain_mutable_owners(monkeypatch):
    inputs = case(geometry_name=None)
    robot, geometry, obstacle = inputs["robot"], inputs["hand_geometry"][0], inputs["obstacles"][0]
    target = inputs["route"][0]
    poses = robot.pose("hand"), robot.data.oMi[0], geometry.placement, obstacle.pose, target
    before = [pose.homogeneous.copy() for pose in poses]
    calls = measured(monkeypatch, .001)
    failure = _route_clear_failure(**inputs)
    assert failure["geometry_name"] is None
    assert len(calls) == 1
    for pose, previous in zip(poses, before, strict=True):
        np.testing.assert_array_equal(pose.homogeneous, previous)
    saved = json.dumps(failure, allow_nan=False)
    for pose in poses:
        pose.translation += np.array([4., 5., 6.])
    geometry.name, obstacle.name = "changed-geometry", "changed-obstacle"
    assert json.dumps(failure, allow_nan=False) == saved
