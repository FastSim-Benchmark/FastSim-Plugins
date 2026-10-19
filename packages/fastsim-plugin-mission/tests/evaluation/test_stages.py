from dataclasses import replace

import pytest

from fastsim_plugin_mission.evaluation.config import EvaluationProgram
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, PoseFact
from fastsim_plugin_mission.evaluation.stages import StageTracker


def tracker(stages, **kw):
    p = EvaluationProgram.from_document(
        {
            "schema": "mission-evaluation/2",
            "metrics": {
                k: {"kind": "position_error", "entity_id": k, "target": [1, 0, 0], "tolerance": 0.05}
                for k in ("a", "b", "c", "d")
            },
        }
    )
    return StageTracker(p, {"stages": stages, **kw})


def snap(tick, **positions):
    return EvaluationSnapshot(
        EvidenceStamp("run", 1, tick, tick / 10, tick + 1, 1, 1, "a" * 64, 1, tick),
        ("a", "b", "c", "d"),
        (),
        tuple(PoseFact(k, None, "world", (v, 0, 0), (0, 0, 0, 1), (0, 0, 0)) for k, v in positions.items()),
        (),
        (),
    )


def completed(events):
    return [e["stage"] for e in events if e["event"] == "completed"]


def test_sequence_intervals_hold_and_duplicates():
    t = tracker(
        {"pick": {"finish": ["a"], "hold_s": 0.1}, "place": {"after": ["pick"], "finish": ["b"], "hold_s": 0.1}}
    )
    assert not completed(t.update(snap(0, a=0, b=0)))
    assert not completed(t.update(snap(1, a=1, b=0)))
    assert not t.update(snap(1, a=1, b=0))
    assert completed(t.update(snap(2, a=1, b=0))) == ["pick"]
    t.update(snap(3, a=1, b=1))
    event = next(e for e in t.update(snap(4, a=1, b=1)) if e["event"] == "completed")
    assert event["interval_start"]["sim_tick"] == 2
    assert event["interval_end"]["sim_tick"] == 4
    assert event["duration_s"] == pytest.approx(0.2)


def test_initial_true_not_completion():
    t = tracker({"a": {"finish": ["a"], "hold_s": 0}})
    for tick in range(3):
        assert not completed(t.update(snap(tick, a=1)))
    t.update(snap(3, a=0))
    assert completed(t.update(snap(4, a=1))) == ["a"]


def test_missing_and_gap_break_hold():
    t = tracker({"a": {"finish": ["a"], "hold_s": 0.2}})
    t.update(snap(0, a=0))
    t.update(snap(1, a=1))
    t.update(snap(2))
    assert not completed(t.update(snap(3, a=1)))
    t.update(snap(4, a=0))
    t.update(snap(5, a=1))
    assert not completed(t.update(snap(9, a=1)))
    t.update(snap(10, a=0))
    t.update(snap(11, a=1))
    t.update(snap(12, a=1))
    assert completed(t.update(snap(13, a=1))) == ["a"]


def test_parallel_and_or():
    t = tracker(
        {
            "a": {"finish": ["a"], "hold_s": 0},
            "b": {"finish": ["b"], "hold_s": 0},
            "both": {"after": ["a", "b"], "finish": ["c"], "hold_s": 0},
            "either": {"after": ["a", "b"], "join": "any", "finish": ["d"], "hold_s": 0},
        }
    )
    t.update(snap(0, a=0, b=0, c=0, d=0))
    assert completed(t.update(snap(1, a=1, b=0, c=0, d=0))) == ["a"]
    assert completed(t.update(snap(2, a=1, b=0, c=1, d=1))) == ["either"]
    assert t.state["both"] == "blocked"
    t.update(snap(3, a=1, b=1, c=0, d=1))
    assert completed(t.update(snap(4, a=1, b=1, c=1, d=1))) == ["both"]


def test_choice_requires_unambiguous_start():
    t = tracker(
        {
            "direct": {"start": ["a"], "finish": ["c"], "choice": "route", "hold_s": 0},
            "temporary": {"start": ["b"], "finish": ["d"], "choice": "route", "hold_s": 0},
        }
    )
    t.update(snap(0, a=0, b=0, c=0, d=0))
    t.update(snap(1, a=1, b=1, c=0, d=0))
    assert not t.choices
    t.update(snap(2, a=0, b=1, c=0, d=0))
    assert t.choices == {"route": "temporary"}
    assert t.state["direct"] == "skipped"
    assert completed(t.update(snap(3, a=1, b=1, c=1, d=1))) == ["temporary"]


def test_generation_and_regression():
    t = tracker({"a": {"finish": ["a"]}})
    t.update(snap(2, a=0))
    with pytest.raises(ValueError, match="regressed"):
        t.update(snap(1, a=1))
    sample = snap(3, a=1)
    with pytest.raises(ValueError, match="generation"):
        t.update(replace(sample, evidence=replace(sample.evidence, generation=2)))


@pytest.mark.parametrize(
    "stages",
    [
        {"a": {"after": ["b"], "finish": ["a"]}, "b": {"after": ["a"], "finish": ["b"]}},
        {"a": {"finish": ["missing"]}},
        {"a": {"finish": []}},
        {"a": {"finish": ["a"], "choice": "route"}},
    ],
)
def test_invalid_graph(stages):
    with pytest.raises(ValueError):
        tracker(stages)


def test_or_merge_survives_excluded_branch_and_descendants():
    t = tracker(
        {
            "direct": {"start": ["a"], "finish": ["a"], "choice": "route", "hold_s": 0},
            "temp": {"start": ["b"], "finish": ["b"], "choice": "route", "hold_s": 0},
            "repick": {"after": ["temp"], "finish": ["c"], "hold_s": 0},
            "place": {"after": ["direct", "repick"], "join": "any", "finish": ["d"], "hold_s": 0},
        }
    )
    t.update(snap(0, a=0, b=0, c=0, d=0))
    t.update(snap(1, a=1, b=0, c=0, d=0))
    assert completed(t.update(snap(2, a=1, b=0, c=0, d=1))) == ["place"]
    assert t.state["repick"] == "skipped"
    assert t.report()["complete"] is True


def test_region_and_live_world_frame():
    from fastsim_plugin_mission.evaluation.engine import evaluate_metric

    p = EvaluationProgram.from_document(
        {
            "schema": "mission-evaluation/2",
            "metrics": {
                "inside": {"kind": "position_region", "entity_id": "a", "target": [0, 0, 0, 1, 1, 1], "tolerance": 0}
            },
        }
    )
    s = snap(1, a=0.5)
    s = replace(s, poses=(replace(s.poses[0], frame_id="frame.world"),))
    assert evaluate_metric(p, "inside", s).passed is True
    assert evaluate_metric(p, "inside", snap(2, a=2)).passed is False
    assert EvaluationProgram.from_document(p.to_document()) == p


def test_1e_config_covers_pick_carry_place_press_release():
    from pathlib import Path

    import yaml

    from fastsim_plugin_mission.evaluation.models import AttachmentFact, JointFact

    config = yaml.safe_load((Path(__file__).parents[2] / "examples/stages/1e.yaml").read_text())
    t = StageTracker(EvaluationProgram.from_document(config["evaluation"]), config["stage_recognition"])
    events = []
    for tick in range(30):
        xyz = (
            (6.55, 4.65, 1.002)
            if tick < 2
            else (6.55, 4.65, 1.10)
            if tick < 7
            else (0.8, 4.2, 1.10)
            if tick < 12
            else (0.656, 3.36, 1.097)
        )
        attachments = (AttachmentFact("robots.g2", "objects.mug"),) if 2 <= tick < 12 else ()
        button = 0.001 if 19 <= tick < 24 else 0.0
        s = EvaluationSnapshot(
            EvidenceStamp("run", 1, tick, tick / 10, tick + 1, 1, 1, "a" * 64, 1, tick),
            ("objects.mug", "robots.g2", "articulations.coffee_machine"),
            (),
            (PoseFact("objects.mug", None, "frame.world", xyz, (0, 0, 0, 1), (0, 0, 0)),),
            (JointFact("articulations.coffee_machine", "CoffeeMachine003_Button03_PrismaticJoint", button, "m"),),
            attachments,
        )
        events.extend(t.update(s))
    assert completed(events) == ["pick_mug", "carry_to_machine", "place_on_tray", "press_button", "release_button"]
    assert t.report()["complete"]


def test_wait_uses_simulation_time_and_resets_on_violation():
    t = tracker({"wait": {"finish": ["a"], "hold_s": 30, "transition": False}}, max_gap_s=1)
    for tick in range(300):
        assert not completed(t.update(snap(tick, a=1)))
    assert completed(t.update(snap(300, a=1))) == ["wait"]
    t = tracker({"wait": {"finish": ["a"], "hold_s": 0.2, "transition": False}})
    t.update(snap(0, a=1))
    t.update(snap(1, a=1))
    t.update(snap(2, a=0))
    t.update(snap(3, a=1))
    t.update(snap(4, a=1))
    assert completed(t.update(snap(5, a=1))) == ["wait"]


def test_read_failure_clears_current_evidence_but_keeps_history():
    t = tracker({"a": {"finish": ["a"], "hold_s": 0}})
    t.update(snap(0, a=0))
    t.update(snap(1, a=1))
    t.unavailable("EVIDENCE_STALE")
    assert t.report()["read_error"] == "EVIDENCE_STALE"
    assert t.report()["predicates"]["a"] is None
    assert t.state["a"] == "completed"
