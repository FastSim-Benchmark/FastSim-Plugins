"""The RGB exporter may display missing physical boundaries but cannot invent times."""

import json

from fastsim_plugin_mission.evaluation.video import load_stage_times, stage_at


def test_failed_run_keeps_unobserved_stage_times_unknown(tmp_path):
    report = {
        "runs": [{
            "events": [
                {"event": "completed", "stage": "pick_mug", "evidence": {"sim_time_s": 10.5}},
            ],
        }],
    }
    path = tmp_path / "report.json"
    path.write_text(json.dumps(report))
    stages = load_stage_times(path)
    assert [stage[3] for stage in stages] == [10.5, None, None, None, None]
    assert stage_at(10.0, stages)[1] == "pick_mug"
    assert stage_at(11.0, stages)[1] == "carry_to_machine"
    assert stage_at(100.0, stages)[1] == "carry_to_machine"
