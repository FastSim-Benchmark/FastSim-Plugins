"""Evaluate simultaneous end-effector goals from one immutable publication."""

from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.evaluation.action_graph import ActionGraphTracker
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, PoseFact
from fastsim_plugin_mission.evaluation.typed_spec import compile_typed


def _target(ee, position, *, frame="world", trans=None, name=None):
    return {
        "name": name or "world_to_" + ee,
        "pose": {
            "source": "inline",
            "frame": frame,
            "data": [{"name": "goal", "position": [position, 0, 0], "quaternion": [1, 0, 0, 0]}],
        },
        "trans": trans or [],
    }


def _action(targets):
    return {"type": "move", "robot": "dual", "solver_profile": "arm", "targets": targets}


def _tracker(targets, *, catalog_frames=("left", "right")):
    blueprint = compile_blueprint({
        "schema": "mission-blueprint/3", "name": "dual-goal", "entry": "move",
        "move": {"kind": "action", "action": _action(targets)},
    })
    catalog = SimpleNamespace(
        links=tuple(SimpleNamespace(entity_id="robots.dual", authored_name=ee, link_id=ee + "-id")
                    for ee in catalog_frames),
        articulations=(),
    )
    scene = {"robots": {"dual": {"id": "robots.dual"}}, "objects": {"payload": {"id": "objects.payload"}}}
    return ActionGraphTracker(blueprint, scene, catalog)


def _snapshot(tick, *, left=1.0, right=4.0, right_quaternion=(0, 0, 0, 1), payload=10.0):
    poses = [
        PoseFact("robots.dual", None, "world", (0, 0, 0), (0, 0, 0, 1), (0, 0, 0)),
        PoseFact("objects.payload", None, "world", (payload, 0, 0), (0, 0, 0, 1), (0, 0, 0)),
    ]
    for ee, position, quaternion in (("left", left, (0, 0, 0, 1)), ("right", right, right_quaternion)):
        if position is not None:
            poses.append(PoseFact("robots.dual", ee + "-id", "world", (position, 0, 0), quaternion, (0, 0, 0)))
    return EvaluationSnapshot(
        EvidenceStamp("run", 1, tick, tick * 0.1, tick + 1, 1, 1, "a" * 64, 1, tick),
        ("robots.dual", "objects.payload"),
        (("left-id", "robots.dual"), ("right-id", "robots.dual")),
        tuple(poses), (), (),
    )


def test_both_end_effectors_must_pass_in_the_same_snapshot():
    tracker = _tracker({"left": _target("left", 2), "right": _target("right", 5)})
    tracker.update(_snapshot(1, left=2, right=4))
    assert tracker.states["move"].status == "active"
    tracker.update(_snapshot(2, left=1, right=5))
    assert tracker.states["move"].status == "active"
    tracker.update(_snapshot(3, left=2, right=5))
    assert tracker.states["move"].status == "completed"
    report = tracker.finish()
    assert report["total_score"] == 100
    assert set(report["actions"]["move"]["binding"]["motions"][0]["targets"]) == {"left", "right"}
    assert all(item["passed"] for item in tracker.states["move"].evidence["targets"].values())


def test_orientation_failure_on_either_end_effector_keeps_motion_active():
    tracker = _tracker({"left": _target("left", 1), "right": _target("right", 4)})
    tracker.update(_snapshot(1, right_quaternion=(0, 0, 1, 0)))
    assert tracker.states["move"].status == "active"
    evidence = tracker.states["move"].evidence["targets"]
    assert evidence["left"]["passed"] is True
    assert evidence["right"]["passed"] is False
    tracker.update(_snapshot(2))
    assert tracker.states["move"].status == "completed"


@pytest.mark.parametrize("catalog_frames", [("left",), ("left", "right")])
def test_missing_end_effector_facts_never_use_robot_root(catalog_frames):
    tracker = _tracker({"left": _target("left", 1), "right": _target("right", 0)},
                       catalog_frames=catalog_frames)
    tracker.update(_snapshot(1, right=None))
    assert tracker.states["move"].status == "active"
    assert tracker.states["move"].evidence["targets"]["right"]["passed"] is None
    assert tracker.finish()["actions"]["move"]["status"] == "unknown"


def test_ee_relative_frames_are_captured_independently_and_held():
    tracker = _tracker({ee: _target(ee, 1, frame="ee") for ee in ("left", "right")})
    tracker.update(_snapshot(1))
    frames = tracker.states["move"].captured_frames
    assert len(frames) == 2
    assert {value[0][0] for value in frames.values()} == {1, 4}
    tracker.update(_snapshot(2, left=2, right=5))
    assert tracker.states["move"].status == "completed"


def test_incomplete_snapshot_does_not_partially_capture_start_frames():
    tracker = _tracker({ee: _target(ee, 1, frame="ee") for ee in ("left", "right")})
    tracker.update(_snapshot(1, right=None))
    assert tracker.states["move"].captured_frames == {}
    tracker.update(_snapshot(2, left=2, right=4))
    assert {value[0][0] for value in tracker.states["move"].captured_frames.values()} == {2, 4}
    tracker.update(_snapshot(3, left=3, right=5))
    assert tracker.states["move"].status == "completed"


def test_lookup_transforms_have_per_end_effector_capture_scopes():
    targets = {
        ee: _target(ee, 11, name="world_to_payload", trans=[{
            "name": "payload_to_" + ee, "from_object": "payload", "to_link": ee,
        }])
        for ee in ("left", "right")
    }
    tracker = _tracker(targets)
    state = tracker.states["move"]
    state.captured_relations["payload_to_left"] = ((100, 0, 0), (0, 0, 0, 1))
    tracker.update(_snapshot(1))
    assert len(state.captured_relations) == 3
    assert state.evidence["targets"]["left"]["goal_xyz_m"] == (2, 0, 0)
    assert state.evidence["targets"]["right"]["goal_xyz_m"] == (5, 0, 0)
    tracker.update(_snapshot(2, left=2, right=5, payload=20))
    assert state.status == "completed"


def _source(action):
    return {"scenario": {
        "scene": {"robots": {"dual": {}}, "objects": {}},
        "behavior": {"task": {"entry": "move", "move": {"kind": "action", "action": action}}},
    }}


@pytest.mark.parametrize("custom", [False, True])
@pytest.mark.parametrize("typed", [False, True])
def test_unsupported_atomic_lowering_rejects_multi_pose_explicitly(custom, typed):
    action = _action({"left": _target("left", 1), "right": _target("right", 4)})
    if custom:
        action = {"type": "custom", "robot": "dual", "motions": [{
            "name": "together", "kind": "multi_pose", "targets": action["targets"], "solver_profile": "arm",
        }]}
    compiler = compile_typed if typed else compile_spec
    with pytest.raises(ValueError, match="does not support multi-pose targets at move"):
        compiler(_source(action), sample_id="dual", duration_s=1, robot_manifests={})
