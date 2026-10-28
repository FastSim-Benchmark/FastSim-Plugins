"""Coffee particle HUD values must never change the export frame count."""

import json
import shutil

import pytest
from PIL import Image

from fastsim_plugin_mission.evaluation import atomic_video


@pytest.mark.skipif(not shutil.which("ffmpeg") or not shutil.which("ffprobe"), reason="video encoder unavailable")
@pytest.mark.parametrize("contained,last,caption", [(None, None, "—"), (None, 7, "7"), (0, 43, "0"), (37, None, "37")])
def test_coffee_full_export_keeps_frame_count_and_final_unknown_caption(tmp_path, monkeypatch, contained, last, caption):
    run, scoring = tmp_path / "run", tmp_path / "scoring"
    run.mkdir()
    scoring.mkdir()
    (run / "run-result.json").write_text(json.dumps(dict(sample_id="coffee-hud", sim_duration_s=4/60,
                                                        evaluation_mode="fsr_mock_inference")))
    action = dict(id="coffee", kind="coffee", label="接咖啡", status="unknown", score=None,
                  metrics=dict(contained_particles=999),
                  current_metrics=dict(peak_displacement_m=None, contained_particles=contained,
                                       last_observed_contained_particles=last, completion_ready=False))
    final = dict(actions={"coffee": action}, total_score=None, success=None,
                 scoring_contract="physical button and fluid evidence")
    (scoring / "scoring-final.json").write_text(json.dumps(final))
    (scoring / "scoring-timeline.jsonl").write_text(json.dumps(dict(final, sim_time_s=0))+"\n")
    rows = []
    for tick in (0, 2, 4):
        frame = run / f"head-{tick}.png"
        Image.new("RGB", (64, 48), "#336699").save(frame)
        rows.append(dict(camera="head", tick=tick, path=str(frame)))
    (run / "rgb-timestamps.jsonl").write_text("".join(json.dumps(row)+"\n" for row in rows))
    captions, factory = [], atomic_video.ImageDraw.Draw

    class Draw:
        def __init__(self, *args, **kwargs):
            self.draw = factory(*args, **kwargs)

        def text(self, xy, text, **kwargs):
            captions.append(text)
            return self.draw.text(xy, text, **kwargs)

    monkeypatch.setattr(atomic_video.ImageDraw, "Draw", Draw)
    video = tmp_path / "coffee.mp4"
    audit = atomic_video.export(run, scoring, video, cameras=["head"])
    assert audit["frames"] == 2 and audit["decoded_without_errors"] is True
    assert audit["total_score"] is audit["success"] is None
    assert video.stat().st_size > 0
    assert any("杯内粒子 " + caption + "；等待液量停止增长" in value for value in captions)
    assert any("本条已结束 · 最终总分 未知 · 证据不足" in value for value in captions)
    assert not any("杯内粒子 999" in value for value in captions)
