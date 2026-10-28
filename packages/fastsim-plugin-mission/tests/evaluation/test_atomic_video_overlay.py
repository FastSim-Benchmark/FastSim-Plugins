# ruff: noqa: RUF001
"""Exercise captions through actual encoded execution-video frames."""

import json
import shutil

import pytest
from PIL import Image

from fastsim_plugin_mission.evaluation import atomic_video


@pytest.mark.skipif(not shutil.which("ffmpeg") or not shutil.which("ffprobe"), reason="video encoder unavailable")
@pytest.mark.parametrize("policy,released,confirmed", [
    ("root_distance_only/2", False, True),
    ("root_distance_only/2", True, False),
    (None, False, False),
    (None, True, False),
])
def test_encoded_video_captions_follow_actual_scoring_basis(tmp_path, monkeypatch, policy, released, confirmed):
    run, scoring = tmp_path / "run", tmp_path / "scoring"
    run.mkdir()
    scoring.mkdir()
    result = dict(sample_id="video-overlay", sim_duration_s=4/60)
    (run / "run-result.json").write_text(json.dumps(result))
    placement = dict(id="place-1", label="item · 放置", kind="place", status="completed", score=80,
                     metrics=dict(position=dict(value=.075), released=dict(passed=released)),
                     rule=dict(position_tolerance_m=.1))
    if policy is not None:
        placement["placement_policy"] = policy
    grasp = dict(id="grasp-1", label="item · 抓取", kind="grasp", status="completed", score=100,
                 success_basis="placement_confirmation" if confirmed else "independent_relative_pose_stability")
    if confirmed:
        grasp.update(confirmed_by_place_id="place-1", independent_grasp_metrics=dict(state="failed"))
    final = dict(actions={"grasp-1": grasp, "place-1": placement}, total_score=90, success=True,
                 scoring_contract="source-bound root distance and grasp confirmation")
    (scoring / "scoring-final.json").write_text(json.dumps(final))
    (scoring / "scoring-timeline.jsonl").write_text(json.dumps(dict(final, sim_time_s=0))+"\n")
    captures = []
    for tick in (0, 2, 4):
        image = run / f"head-{tick}.png"
        Image.new("RGB", (64, 48), "#336699").save(image)
        captures.append(dict(camera="head", tick=tick, path=str(image)))
    (run / "rgb-timestamps.jsonl").write_text("".join(json.dumps(row)+"\n" for row in captures))

    captions = []
    draw_factory = atomic_video.ImageDraw.Draw

    class CaptureDraw:
        def __init__(self, *args, **kwargs):
            self.draw = draw_factory(*args, **kwargs)

        def text(self, xy, text, **kwargs):
            captions.append(text)
            return self.draw.text(xy, text, **kwargs)

    monkeypatch.setattr(atomic_video.ImageDraw, "Draw", CaptureDraw)
    video = tmp_path / "execution.mp4"
    audit = atomic_video.export(run, scoring, video, cameras=["head"])
    assert audit["frames"] == 2 and audit["decoded_without_errors"] is True
    assert video.stat().st_size > 0 and audit["total_score"] == 90
    if policy == "root_distance_only/2":
        assert "物体根位置3D误差 7.50 cm / 10 cm" in captions
        assert not any("松爪" in caption for caption in captions)
    else:
        expected = "已松爪" if released else "未确认松爪"
        assert "位置误差 7.50 cm；" + expected in captions
        assert not any("物体根位置3D" in caption for caption in captions)
    confirmation_caption = "由 place-1 放置成功确认：抓取100分"
    assert (confirmation_caption in captions) is confirmed


@pytest.mark.skipif(not shutil.which("ffmpeg") or not shutil.which("ffprobe"), reason="video encoder unavailable")
def test_three_fruit_video_preserves_fractional_contributions(tmp_path, monkeypatch):
    from fastsim_plugin_mission.evaluation.completion_policy import FRUIT_CURRENT_SUCCESS

    run, scoring = tmp_path / "run", tmp_path / "scoring"
    run.mkdir()
    scoring.mkdir()
    (run / "run-result.json").write_text(json.dumps(dict(sample_id="three-fruit", sim_duration_s=4/60)))
    actions = {name: dict(label=name, kind="containment", status="completed", score=100/3,
                         max_score=100/3, metrics=dict(inside=True, stable_s=1))
               for name in ("apple", "pear", "lemon")}
    final = dict(actions=actions, total_score=100.0, success=True, score_aggregation="sum",
                 success_policy=FRUIT_CURRENT_SUCCESS, scoring_contract="fruit equal share",
                 fruit_score_contract=dict(fruit_count=3, points_per_fruit=100/3))
    (scoring / "scoring-final.json").write_text(json.dumps(final))
    (scoring / "scoring-timeline.jsonl").write_text(json.dumps(dict(final, sim_time_s=0))+"\n")
    captures = []
    for tick in (0, 2, 4):
        frame = run / f"head-{tick}.png"
        Image.new("RGB", (64, 48), "#336699").save(frame)
        captures.append(dict(camera="head", tick=tick, path=str(frame)))
    (run / "rgb-timestamps.jsonl").write_text("".join(json.dumps(r)+"\n" for r in captures))
    captions = []
    factory = atomic_video.ImageDraw.Draw

    class CaptureDraw:
        def __init__(self, *args, **kwargs):
            self.draw = factory(*args, **kwargs)

        def text(self, xy, text, **kwargs):
            captions.append(text)
            return self.draw.text(xy, text, **kwargs)

    monkeypatch.setattr(atomic_video.ImageDraw, "Draw", CaptureDraw)
    audit = atomic_video.export(run, scoring, tmp_path / "fruit.mp4", cameras=["head"])
    assert audit["frames"] == 2 and audit["decoded_without_errors"]
    assert audit["total_score"] == 100
    for name in actions:
        assert any(name+": 达标   33.3 分" == text for text in captions)
    assert any("源3个，每个当前在盘内得33.3分" in text for text in captions)
    assert any("最终总分 100.00" in text for text in captions)
    assert not any("25分" in text or "四个" in text for text in captions)
