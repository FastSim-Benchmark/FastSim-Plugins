"""State-driven Action scoring with arbitrary YAML object names."""

from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.evaluation.action_graph import ActionGraphTracker
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, JointFact, PoseFact
from fastsim_plugin_mission.evaluation.snapshot_log import (
    decode_catalog,
    decode_snapshot,
    encode_catalog,
    encode_snapshot,
)


def _catalog():
    return SimpleNamespace(
        links=(SimpleNamespace(entity_id="robots.armbot", authored_name="tool", link_id="tool-id"),),
        articulations=(
            SimpleNamespace(
                entity_id="robots.armbot",
                joints=(
                    SimpleNamespace(
                        authored_name="finger",
                        joint_id="finger-id",
                        position_unit="rad",
                        joint_type="revolute",
                        child_link_id="tool-id",
                    ),
                ),
            ),
        ),
    )


def _scene():
    return {
        "objects": {"fruit7": {"id": "objects.fruit7"}},
        "robots": {"armbot": {"id": "robots.armbot"}},
        "articulations": {},
    }


def _snapshot(tick, *, tool_x=1.0, finger=0.04, robot_x=0.0, fruit_x=1.0):
    return EvaluationSnapshot(
        EvidenceStamp("run-a", 1, tick, tick * 0.1, tick + 1, tick + 1, 1, "a" * 64, 1, tick),
        ("objects.fruit7", "robots.armbot"),
        (("tool-id", "robots.armbot"),),
        (
            PoseFact("objects.fruit7", None, "world", (fruit_x, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0)),
            PoseFact("robots.armbot", None, "world", (robot_x, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0)),
            PoseFact("robots.armbot", "tool-id", "world", (tool_x, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0)),
        ),
        (JointFact("robots.armbot", "finger-id", finger, "rad"),),
        (),
    )


def _pick(name, next_node=None):
    result = {
        "kind": "action",
        "action": {
            "type": "pick",
            "robot": "armbot",
            "ee": "tool",
            "solver_profile": "arm",
            "gripper": {"open": {"finger": 0.04}, "close": {"finger": 0.0}},
            "pose": {
                "name": "world_to_ee",
                "pose": {
                    "source": "inline",
                    "frame": "object",
                    "object": "fruit7",
                    "data": [{"name": "grasp", "position": [0, 0, 0], "quaternion": [1, 0, 0, 0]}],
                },
                "trans": [],
            },
        },
    }
    if next_node:
        result["next"] = {"success": [next_node]}
    return result


def test_pick_requires_pose_then_closed_gripper_and_does_not_use_lift():
    blueprint = compile_blueprint(
        {"schema": "mission-blueprint/3", "name": "fruit", "entry": "pick_first", "pick_first": _pick("pick_first")}
    )
    tracker = ActionGraphTracker(blueprint, _scene(), _catalog())
    tracker.update(_snapshot(1, tool_x=1.3, finger=0.0))
    assert tracker.states["pick_first"].status == "active"
    tracker.update(_snapshot(2, tool_x=1.0, finger=0.04))
    assert tracker.states["pick_first"].motion_index == 1
    tracker.update(_snapshot(3, tool_x=1.0, finger=0.0))
    assert tracker.states["pick_first"].status == "completed"
    assert tracker.finish()["total_score"] == 100


def test_repeated_pick_nodes_have_separate_scores():
    blueprint = compile_blueprint(
        {
            "schema": "mission-blueprint/3",
            "name": "repeated",
            "entry": "first",
            "first": _pick("first", "second"),
            "second": _pick("second"),
        }
    )
    tracker = ActionGraphTracker(blueprint, _scene(), _catalog())
    tracker.update(_snapshot(1, finger=0.04))
    tracker.update(_snapshot(2, finger=0.0))
    assert tracker.states["first"].status == "completed"
    assert tracker.states["second"].status == "active"
    tracker.update(_snapshot(3, finger=0.04))
    tracker.update(_snapshot(4, finger=0.0))
    assert tracker.states["second"].status == "completed"
    report = tracker.finish()
    assert set(report["actions"]) == {"first", "second"}
    assert report["coverage"] == {"scored": 2, "eligible": 2}


def test_navigation_uses_robot_yaml_goal_not_object_region():
    blueprint = compile_blueprint(
        {
            "schema": "mission-blueprint/3",
            "name": "nav",
            "entry": "navigate",
            "navigate": {
                "kind": "action",
                "action": {
                    "type": "navigate",
                    "robot": "armbot",
                    "solver_profile": "nav",
                    "position": [2, 0],
                    "yaw": 3.0,
                },
            },
        }
    )
    tracker = ActionGraphTracker(blueprint, _scene(), _catalog())
    tracker.update(_snapshot(1, robot_x=1.499))
    assert tracker.states["navigate"].status == "active"
    tracker.update(_snapshot(2, robot_x=1.5))
    assert tracker.states["navigate"].score == 100

    catalog = _catalog()
    names = ("joint_mobile_forward", "joint_mobile_side", "joint_mobile_yaw")
    catalog.articulations[0].joints += tuple(
        SimpleNamespace(authored_name=name, joint_id=name, position_unit=unit,
                        joint_type=kind, child_link_id=f"base-{index}")
        for index, (name, unit, kind) in enumerate(zip(names, ("m", "m", "rad"),
                                                       ("prismatic", "prismatic", "revolute")))
    )
    tracker = ActionGraphTracker(blueprint, _scene(), catalog)
    snapshot = _snapshot(1)
    tracker.update(replace(snapshot, joints=(*snapshot.joints,
        JointFact("robots.armbot", names[0], 1.5, "m"), JointFact("robots.armbot", names[1], 0.0, "m"))))
    assert tracker.states["navigate"].score == 100


def test_place_scores_manipulated_object_distance_after_release():
    blueprint = compile_blueprint(
        {
            "schema": "mission-blueprint/3",
            "name": "place-fruit",
            "entry": "place",
            "place": {
                "kind": "action",
                "action": {
                    "type": "place",
                    "robot": "armbot",
                    "ee": "tool",
                    "solver_profile": "arm",
                    "gripper": {"open": {"finger": 0.04}, "close": {"finger": 0.0}},
                    "pose": {
                        "name": "world_to_fruit7",
                        "pose": {
                            "source": "inline",
                            "frame": "world",
                            "data": [{"name": "goal", "position": [1.055, 0, 0], "quaternion": [1, 0, 0, 0]}],
                        },
                        "trans": [],
                    },
                },
            },
        }
    )
    tracker = ActionGraphTracker(blueprint, _scene(), _catalog())
    tracker.update(_snapshot(1, finger=0.0))
    tracker.update(_snapshot(2, finger=0.04))
    assert tracker.states["place"].status == "completed"
    assert tracker.states["place"].score == 60

    shifted = ActionGraphTracker(blueprint, _scene(), _catalog())
    shifted.update(_snapshot(1, finger=0.0))
    shifted.update(_snapshot(2, finger=0.04, fruit_x=1.13))
    assert shifted.states["place"].score == 40


def test_click_requires_real_button_displacement_and_rebound():
    blueprint = compile_blueprint(
        {
            "schema": "mission-blueprint/3",
            "name": "button",
            "entry": "click",
            "click": {
                "kind": "action",
                "action": {
                    "type": "click",
                    "robot": "armbot",
                    "ee": "tool",
                    "solver_profile": "arm",
                    "gripper": {"open": {"finger": 0.04}, "close": {"finger": 0.0}},
                    "pose": {
                        "name": "world_to_ee",
                        "pose": {
                            "source": "inline",
                            "frame": "object_link",
                            "object": "device",
                            "link": "button",
                            "data": [{"name": "push", "position": [0, 0, 0], "quaternion": [1, 0, 0, 0]}],
                        },
                        "trans": [],
                    },
                },
            },
        }
    )
    scene = {**_scene(), "articulations": {"device": {"id": "articulations.device"}}}
    catalog = _catalog()
    catalog.links += (SimpleNamespace(entity_id="articulations.device", authored_name="button", link_id="button-link"),)
    catalog.articulations += (
        SimpleNamespace(
            entity_id="articulations.device",
            joints=(
                SimpleNamespace(
                    authored_name="button_joint",
                    joint_id="button-joint",
                    position_unit="m",
                    joint_type="prismatic",
                    child_link_id="button-link",
                ),
            ),
        ),
    )

    def snapshot(tick, button):
        original = _snapshot(tick)
        return EvaluationSnapshot(
            original.evidence,
            (*original.entities, "articulations.device"),
            (*original.link_owners, ("button-link", "articulations.device")),
            original.poses,
            (*original.joints, JointFact("articulations.device", "button-joint", button, "m")),
            (),
        )

    tracker = ActionGraphTracker(blueprint, scene, catalog)
    tracker.update(snapshot(1, 0.0))
    tracker.update(snapshot(2, 0.0003))
    assert tracker.states["click"].status == "active"
    tracker.update(snapshot(3, 0.0002))
    assert tracker.states["click"].score == 100
    assert tracker.states["click"].ended_s == pytest.approx(0.3)


def test_choice_skips_unselected_action_and_waits_for_selected_join():
    def joint_goal(value, **fields):
        return {
            "kind": "action",
            "action": {"type": "move_to_joint_state", "robot": "armbot", "joints": {"finger": value}},
            **fields,
        }

    blueprint = compile_blueprint(
        {
            "schema": "mission-blueprint/3",
            "name": "choice",
            "entry": "start",
            "start": {"kind": "success", "next": {"success": ["left", "right"]}},
            "left": joint_goal(0.01, feedback=True, next={"success": [{"node": "selected", "input": "left"}]}),
            "right": joint_goal(0.02, feedback=True, next={"success": [{"node": "selected", "input": "right"}]}),
            "selected": {
                "kind": "join",
                "mode": "choice",
                "fork": {"node": "start", "port": "success"},
                "inputs": ["left", "right"],
                "next": {"success": ["done"]},
            },
            "done": joint_goal(0.04),
        }
    )
    tracker = ActionGraphTracker(blueprint, _scene(), _catalog())
    tracker.update(_snapshot(1, finger=0.04))
    assert tracker.states["done"].status == "blocked"
    tracker.update(_snapshot(2, finger=0.02))
    assert tracker.states["left"].status == "skipped"
    assert tracker.states["right"].status == "completed"
    assert tracker.states["done"].status == "active"
    tracker.update(_snapshot(3, finger=0.04))
    assert tracker.finish()["coverage"] == {"scored": 2, "eligible": 2}


def test_retreat_anchors_relative_ee_target_at_activation():
    blueprint = compile_blueprint(
        {
            "schema": "mission-blueprint/3",
            "name": "retreat",
            "entry": "retreat",
            "retreat": {
                "kind": "action",
                "action": {
                    "type": "retreat",
                    "robot": "armbot",
                    "ee": "tool",
                    "solver_profile": "arm",
                    "directions": [[1, 0, 0]],
                    "distance": {"minimum": 0.1, "maximum": 0.1, "count": 1},
                },
            },
        }
    )
    tracker = ActionGraphTracker(blueprint, _scene(), _catalog())
    tracker.update(_snapshot(1, tool_x=1.0))
    assert tracker.states["retreat"].status == "active"
    tracker.update(_snapshot(2, tool_x=1.1))
    assert tracker.states["retreat"].score == 100


def test_move_resolves_manipulated_object_from_trans():
    blueprint = compile_blueprint(
        {
            "schema": "mission-blueprint/3",
            "name": "move-fruit",
            "entry": "move-fruit",
            "move-fruit": {
                "kind": "action",
                "action": {
                    "type": "move",
                    "robot": "armbot",
                    "ee": "tool",
                    "solver_profile": "arm",
                    "pose": {
                        "name": "world_to_fruit7",
                        "pose": {
                            "source": "inline",
                            "frame": "world",
                            "data": [{"name": "goal", "position": [2, 0, 0], "quaternion": [1, 0, 0, 0]}],
                        },
                        "trans": [{"name": "fruit7_to_tool", "from_object": "fruit7", "to_link": "tool"}],
                    },
                },
            },
        }
    )
    tracker = ActionGraphTracker(blueprint, _scene(), _catalog())
    tracker.update(_snapshot(1, tool_x=2.0, fruit_x=1.0))
    assert tracker.states["move-fruit"].status == "active"
    tracker.update(_snapshot(2, tool_x=1.0, fruit_x=2.0))
    assert tracker.states["move-fruit"].score == 100


def test_unknown_evidence_and_interruption_do_not_create_full_score():
    blueprint = compile_blueprint(
        {"schema": "mission-blueprint/3", "name": "fruit", "entry": "pick_first", "pick_first": _pick("pick_first")}
    )
    tracker = ActionGraphTracker(blueprint, _scene(), _catalog())
    tracker.update(_snapshot(1, tool_x=1.4, finger=0.04))
    report = tracker.finish(failure={"code": "MODEL_INFERENCE_ERROR", "source": "model"})
    assert report["total_score"] is None
    assert report["coverage"] == {"scored": 0, "eligible": 1}
    assert report["actions"]["pick_first"]["status"] == "interrupted"
    tracker = ActionGraphTracker(blueprint, _scene(), _catalog())
    report = tracker.finish()
    assert report["actions"]["pick_first"]["status"] == "unknown"
    assert report["total_score"] is None


def test_public_snapshot_and_catalog_round_trip():
    snapshot = _snapshot(4)
    assert decode_snapshot(encode_snapshot(snapshot)) == snapshot
    catalog = decode_catalog(encode_catalog(_catalog()))
    assert catalog.links[0].link_id == "tool-id"
    assert catalog.articulations[0].joints[0].joint_id == "finger-id"


def test_place_uses_moved_object_not_reference_machine():
    blueprint = compile_blueprint(
        {
            "schema": "mission-blueprint/3",
            "name": "place-in-machine",
            "entry": "place",
            "place": {
                "kind": "action",
                "action": {
                    "type": "place",
                    "robot": "armbot",
                    "ee": "tool",
                    "solver_profile": "arm",
                    "gripper": {"open": {"finger": 0.04}, "close": {"finger": 0.0}},
                    "pose": {
                        "name": "world_to_fruit7",
                        "pose": {
                            "source": "inline",
                            "frame": "object",
                            "object": "machine",
                            "data": [{"name": "on-tray", "position": [0.3, 0, 0], "quaternion": [1, 0, 0, 0]}],
                        },
                        "trans": [{"name": "fruit7_to_tool", "from_object": "fruit7", "to_link": "tool"}],
                    },
                },
            },
        }
    )
    scene = {**_scene(), "articulations": {"machine": {"id": "articulations.machine"}}}

    def snapshot(tick, fruit_x, finger):
        original = _snapshot(tick, fruit_x=fruit_x, finger=finger, tool_x=5.3)
        return EvaluationSnapshot(
            original.evidence,
            (*original.entities, "articulations.machine"),
            original.link_owners,
            (*original.poses, PoseFact("articulations.machine", None, "world", (5, 0, 0), (0, 0, 0, 1), (0, 0, 0))),
            original.joints,
            original.attachments,
        )

    tracker = ActionGraphTracker(blueprint, scene, _catalog())
    tracker.update(snapshot(1, 5.31, 0.0))
    tracker.update(snapshot(2, 5.31, 0.04))
    assert tracker.states["place"].score == 100
    binding = tracker.finish()["actions"]["place"]["binding"]["motions"][0]
    assert binding["manipulated_entity_id"] == "objects.fruit7"
    assert binding["reference_entity_id"] == "articulations.machine"


def test_pick_and_place_is_one_node_with_component_average():
    target = {
        "name": "world_to_fruit7",
        "pose": {
            "source": "inline",
            "frame": "world",
            "data": [{"name": "tray", "position": [2.055, 0, 0], "quaternion": [1, 0, 0, 0]}],
        },
        "trans": [],
    }
    blueprint = compile_blueprint(
        {
            "schema": "mission-blueprint/3",
            "name": "combination",
            "entry": "both",
            "both": {
                "kind": "action",
                "action": {
                    "type": "pick_and_place",
                    "robot": "armbot",
                    "ee": "tool",
                    "solver_profile": "arm",
                    "gripper": {"open": {"finger": 0.04}, "close": {"finger": 0.0}},
                    "pick_pose": _pick("ignored")["action"]["pose"],
                    "place_pose": target,
                },
            },
        }
    )
    tracker = ActionGraphTracker(blueprint, _scene(), _catalog())
    tracker.update(_snapshot(1, tool_x=1.0, finger=0.04))
    tracker.update(_snapshot(2, tool_x=1.0, finger=0.0))
    tracker.update(_snapshot(3, fruit_x=2.05, finger=0.0))
    tracker.update(_snapshot(4, fruit_x=2.08, finger=0.04))
    assert tracker.states["both"].status == "completed"
    assert tracker.states["both"].score == 90
    assert tracker.finish()["coverage"] == {"scored": 1, "eligible": 1}
