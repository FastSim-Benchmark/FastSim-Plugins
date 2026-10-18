"""Five physical boundaries: invariance and negative cases, no action labels."""

from pathlib import Path
from types import SimpleNamespace

import yaml

from fastsim_plugin_mission.evaluation.config import EvaluationProgram
from fastsim_plugin_mission.evaluation.models import (
    AttachmentFact,
    EvaluationSnapshot,
    EvidenceStamp,
    JointFact,
    PoseFact,
)
from fastsim_plugin_mission.evaluation.stages import StageTracker, bind_stage_joints


def tracker():
    cfg = yaml.safe_load((Path(__file__).parents[2] / "examples/stages/1e-progress.yaml").read_text())
    p = bind_stage_joints(
        EvaluationProgram.from_document(cfg["evaluation"]),
        [
            SimpleNamespace(
                entity_id="articulations.coffee_machine",
                joints=[SimpleNamespace(authored_name="CoffeeMachine003_Button03_PrismaticJoint", joint_id="button")],
            )
        ],
    )
    return StageTracker(p, cfg["stage_recognition"])


def sample(i, xyz=(2, 0, 0), attached=False, button=0, shift=(0, 0, 0), rotate=False, missing=None, time_scale=1):
    # Translation and rotation move machine AND cup together.
    def world(v):
        v = (-v[1], v[0], v[2]) if rotate else v
        return tuple(a + b for a, b in zip(v, shift, strict=True))

    q = (0, 0, 2**-0.5, 2**-0.5) if rotate else (0, 0, 0, 1)
    poses = []
    if missing != "mug":
        poses.append(PoseFact("objects.mug", None, "frame.world", world(xyz), q, (0, 0, 0)))
    if missing != "machine":
        poses.append(PoseFact("articulations.coffee_machine", None, "frame.world", world((0, 0, 0)), q, (0, 0, 0)))
    return EvaluationSnapshot(
        EvidenceStamp("test", 1, i, i * 0.02 * time_scale, i + 1, 1, 1, "a" * 64, 1, i),
        ("objects.mug", "robots.g2", "articulations.coffee_machine"),
        (),
        tuple(poses),
        () if missing == "button" else (JointFact("articulations.coffee_machine", "button", button, "m"),),
        (AttachmentFact("robots.g2", "objects.mug"),) if attached else (),
    )


def run_chain(**kwargs):
    t = tracker()
    events = []
    for s in [
        sample(0, **kwargs),
        sample(1, attached=True, **kwargs),
        sample(2, xyz=(2, 0, 0.02), attached=True, **kwargs),
        sample(3, xyz=(0.7, -0.3, 0), attached=True, **kwargs),
        sample(4, xyz=(0.228, -0.245, 0.023), attached=True, **kwargs),
        sample(5, xyz=(0.228, -0.245, 0.023), **kwargs),
        sample(6, xyz=(0.228, -0.245, 0.023), button=0.0003, **kwargs),
        sample(7, xyz=(0.228, -0.245, 0.023), button=0.001, **kwargs),
        sample(8, xyz=(0.228, -0.245, 0.023), button=0.00099, **kwargs),
        sample(9, xyz=(0.228, -0.245, 0.023), button=0.0009, **kwargs),
    ]:
        events.extend(t.update(s))
    return t, [(e["stage"], e["evidence"]["sim_tick"]) for e in events if e["event"] == "completed"]


def test_five_boundaries():
    t, events = run_chain()
    assert events == [
        ("pick_mug", 2),
        ("carry_to_machine", 3),
        ("place_on_tray", 5),
        ("approach_button", 6),
        ("press_button", 9),
    ]
    assert all(s == "completed" for s in t.state.values())


def test_attachment_alone_is_not_lift():
    t = tracker()
    t.update(sample(0))
    t.update(sample(1, attached=True))
    assert t.state["pick_mug"] == "active"
    t.update(sample(2, xyz=(2, 0, 0.02), attached=False))
    assert t.state["pick_mug"] == "completed"


def test_release_away_from_tray_is_not_placement():
    t = tracker()
    for s in [sample(0), sample(1, xyz=(2, 0, 0.02)), sample(2, xyz=(0.7, -0.3, 0)), sample(3, xyz=(2, 0, 0))]:
        t.update(s)
    assert t.state["carry_to_machine"] == "completed"
    assert t.state["place_on_tray"] == "active"


def test_region_follows_machine_translation_and_rotation():
    assert run_chain()[1] == run_chain(shift=(30, -12, 4), rotate=True)[1]


def test_playback_timing_does_not_determine_boundaries():
    assert run_chain()[1] == run_chain(time_scale=5)[1]


def test_missing_object_or_joint_stays_unknown():
    t = tracker()
    t.update(sample(0))
    t.update(sample(1, missing="mug"))
    assert t.latest["mug_lifted"] is None
    assert t.latest["mug_at_machine"] is None
    t.update(sample(2, missing="button"))
    assert t.latest["button_started"] is None
    assert t.latest["button_rebounding"] is None


def test_navigation_does_not_require_stopping_or_attachment():
    t = tracker()
    for s in [sample(0), sample(1, xyz=(2, 0, 0.02)), sample(2, xyz=(0.7, -0.3, 0))]:
        t.update(s)
    assert t.state["carry_to_machine"] == "completed"
