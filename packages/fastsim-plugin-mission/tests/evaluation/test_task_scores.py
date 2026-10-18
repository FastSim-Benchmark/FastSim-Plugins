"""Mission task-score behavior across physical boundaries and missing evidence."""

from pathlib import Path
from types import SimpleNamespace

import pytest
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
from fastsim_plugin_mission.evaluation.task_scores import TaskScoreTracker, render_score_report


def trackers():
    cfg = yaml.safe_load((Path(__file__).parents[2] / "examples/stages/1e-progress.yaml").read_text())
    program = bind_stage_joints(
        EvaluationProgram.from_document(cfg["evaluation"]),
        [
            SimpleNamespace(
                entity_id="articulations.coffee_machine",
                joints=[SimpleNamespace(authored_name="CoffeeMachine003_Button03_PrismaticJoint", joint_id="button")],
            )
        ],
    )
    stages = StageTracker(program, cfg["stage_recognition"])
    return stages, TaskScoreTracker(stages, cfg["stage_recognition"]["task_scoring"])


def sample(i, xyz=(2, 0, 0), button=0, attached=False, missing=None):
    poses = tuple(
        p
        for p in (
            None if missing == "mug" else PoseFact("objects.mug", None, "frame.world", xyz, (0, 0, 0, 1), (0, 0, 0)),
            PoseFact("articulations.coffee_machine", None, "frame.world", (0, 0, 0), (0, 0, 0, 1), (0, 0, 0)),
        )
        if p is not None
    )
    return EvaluationSnapshot(
        EvidenceStamp("test", 1, i, i * 0.02, i + 1, 1, 1, "a" * 64, 1, i),
        ("objects.mug", "robots.g2", "articulations.coffee_machine"),
        (),
        poses,
        (JointFact("articulations.coffee_machine", "button", button, "m"),),
        (AttachmentFact("robots.g2", "objects.mug"),) if attached else (),
    )


def apply(stages, scorer, snapshot):
    events = stages.update(snapshot)
    return scorer.update(snapshot, events)


def test_band_scores_and_average_from_state_only():
    stages, scorer = trackers()
    apply(stages, scorer, sample(0))
    apply(stages, scorer, sample(1, xyz=(2, 0, 0.02), attached=True))
    assert scorer.scores["pick"] == 80
    assert scorer.current_average == 80
    apply(stages, scorer, sample(2, xyz=(0.7, -0.3, 0), attached=True))
    assert scorer.scores["navigation"] == 100
    assert "pick" in scorer.finalized
    target = (0.22799125874147874, -0.245471316277981, 0.023151024648044194)
    placed = (target[0] + 0.07, target[1], target[2])
    apply(stages, scorer, sample(3, xyz=placed, attached=True))
    apply(stages, scorer, sample(4, xyz=placed))
    assert scorer.scores["placement"] == 40
    apply(stages, scorer, sample(5, xyz=placed, button=0.0003))
    assert scorer.scores["button"] == 100
    assert "button" not in scorer.finalized
    apply(stages, scorer, sample(6, xyz=placed, button=0.001))
    apply(stages, scorer, sample(7, xyz=placed, button=0.0009))
    assert scorer.scores["button"] == 100
    assert "button" in scorer.finalized
    assert scorer.report()["total_score"] == 80
    assert "80.0 / 100" in render_score_report(
        scorer.report(), source="sample", config="rules", mission_status="complete"
    )


def test_pick_score_rises_after_boundary_until_horizontal_departure():
    stages, scorer = trackers()
    apply(stages, scorer, sample(0))
    apply(stages, scorer, sample(1, xyz=(2, 0, 0.01)))
    assert scorer.scores["pick"] == 60
    apply(stages, scorer, sample(2, xyz=(2, 0, 0.02)))
    assert scorer.scores["pick"] == 80
    apply(stages, scorer, sample(3, xyz=(2, 0, 0.03)))
    assert scorer.scores["pick"] == 100
    apply(stages, scorer, sample(4, xyz=(1.89, 0, 0.03)))
    assert "pick" in scorer.finalized
    apply(stages, scorer, sample(5, xyz=(1.89, 0, 0.01)))
    assert scorer.scores["pick"] == 100


def test_no_navigation_or_button_is_zero_and_missing_mug_unknown():
    stages, scorer = trackers()
    for s in [sample(0), sample(1, xyz=(2, 0, 0.01)), sample(2, xyz=(2, 0, 0.01))]:
        apply(stages, scorer, s)
    scorer.finish()
    assert scorer.report()["scores"] == {"pick": 60, "navigation": 0, "placement": 0, "button": 0}
    assert scorer.report()["total_score"] == 15
    stages, scorer = trackers()
    apply(stages, scorer, sample(0, missing="mug"))
    scorer.finish()
    assert scorer.report()["scores"]["pick"] is None
    assert scorer.report()["total_score"] is None
    assert not scorer.report()["evidence_complete"]


def test_button_press_scores_even_if_rebound_never_happens():
    stages, scorer = trackers()
    target = (0.22799125874147874, -0.245471316277981, 0.023151024648044194)
    for s in [
        sample(0),
        sample(1, xyz=(2, 0, 0.03)),
        sample(2, xyz=(0.7, -0.3, 0)),
        sample(3, xyz=target, attached=True),
        sample(4, xyz=target),
        sample(5, xyz=target, button=0.0003),
        sample(6, xyz=target, button=0.001),
    ]:
        apply(stages, scorer, s)
    assert stages.state["press_button"] == "active"
    scorer.finish()
    assert scorer.report()["scores"]["button"] == 100
    assert scorer.report()["total_score"] == 100


def test_missing_terminal_cup_pose_does_not_reuse_earlier_distance():
    stages, scorer = trackers()
    apply(stages, scorer, sample(0))
    apply(stages, scorer, sample(1, xyz=(2, 0, 0.03)))
    apply(stages, scorer, sample(2, xyz=(0.7, -0.3, 0)))
    apply(stages, scorer, sample(3, xyz=(0.227991, -0.245471, 0.023151), attached=True))
    apply(stages, scorer, sample(4, missing="mug"))
    scorer.finish()
    assert scorer.report()["scores"]["placement"] is None
    assert scorer.report()["total_score"] is None


def test_invalid_score_tiers_rejected():
    stages, _ = trackers()
    cfg = yaml.safe_load((Path(__file__).parents[2] / "examples/stages/1e-progress.yaml").read_text())[
        "stage_recognition"
    ]["task_scoring"]
    cfg["placement"]["distance_tiers_m"] = [[0.04, 80], [0.02, 100]]
    with pytest.raises(ValueError, match="ordered"):
        TaskScoreTracker(stages, cfg)


def test_failed_partial_score_report_uses_observed_lift_and_keeps_missing_tasks_unknown():
    report = {
        "scores": {"pick": 100, "navigation": None, "placement": None, "button": None},
        "total_score": None,
        "events": [
            {
                "task": "pick",
                "score": 100,
                "final": False,
                "sim_time_s": 11.067,
                "evidence": {"max_lift_m": 0.030315756797790527},
                "current_average": 100.0,
            }
        ],
    }
    text = render_score_report(
        report, source="online Mission run", config="stage_recognition.task_scoring",
        mission_status="运行失败",
        outcome={"status": "failed", "failure": {
            "code": "MODEL_INFERENCE_ERROR", "source": "fastsim_model",
            "message": "model inference failed",
        }},
    )
    assert "| 拿杯 | 100 | 最大上移 3.03 cm |" in text
    assert "| 携杯导航 | 未知 | 尚无该分任务的物理状态证据 |" in text
    assert "| 放置 | 未知 | 尚无该分任务的物理状态证据 |" in text
    assert "| 按按钮及回弹 | 未知 | 尚无该分任务的物理状态证据 |" in text
    assert "抬升证据缺失" not in text
    assert "杯子未进入咖啡机操作区域" not in text
    assert "未检测到有效按钮位移" not in text
    assert "未结算" in text
