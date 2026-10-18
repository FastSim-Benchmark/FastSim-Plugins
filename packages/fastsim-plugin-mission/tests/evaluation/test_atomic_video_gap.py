import json

import pytest

from fastsim_plugin_mission.evaluation import atomic_video


@pytest.mark.parametrize("limit,accepted", [(None, False), (2, False), (3, True), (0, False), (True, False)])
def test_capture_jitter_requires_explicit_budget(tmp_path, monkeypatch, limit, accepted):
    (tmp_path / "run-result.json").write_text(json.dumps({"sim_duration_s": 3 / 60}))
    (tmp_path / "scoring-final.json").write_text(json.dumps({"actions": {}}))
    (tmp_path / "scoring-timeline.jsonl").write_text(json.dumps({"sim_time_s": 0}))
    (tmp_path / "rgb-timestamps.jsonl").write_text("\n".join(
        json.dumps({"camera": "head", "tick": tick}) for tick in (0, 3)
    ))

    class EncodingReached(Exception):
        pass

    def writer(*args):
        raise EncodingReached

    monkeypatch.setattr(atomic_video.cv2, "VideoWriter", writer)
    with pytest.raises(EncodingReached if accepted else ValueError):
        atomic_video.export(tmp_path, tmp_path, tmp_path / "video.mp4", max_capture_gap_ticks=limit)
