import copy
import json
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from types import SimpleNamespace

import pytest
import yaml

from fastsim_plugin_mission.evaluation.production import model_run
from fastsim_plugin_mission.evaluation.result_events import EvaluationEvents
from fastsim_plugin_mission.evaluation.result_portal import handler
from fastsim_plugin_mission.evaluation.result_store import receive_result, register_batch
from fastsim_plugin_mission.evaluation.failure_classification import controller_failure


def test_only_explicit_execution_failure_counts_as_model_failure():
    def item(message):
        return dict(role='control_producer', failure=dict(error_type='ModelServiceError', message=message))
    assert controller_failure([item('callback_error:control_ik_failure; inspect model service logs')])
    assert controller_failure([item('Model callback raised IKFailure; inspect model service logs')])
    assert controller_failure([item('Model callback raised RuntimeError; inspect model service logs')]) is None
    assert controller_failure([item('callback_error:callback_timeout; inspect model service logs')]) is None
    assert controller_failure([item('callback_error:control_ik_failure; inspect model service logs'),
                               dict(role='data_consumer', failure=dict(message='record error'))]) is None


def test_production_input_remains_immutable_and_only_model_owns_control(tmp_path):
    source = dict(schema="fastsim/2", scenario=dict(behavior=dict(task=dict(entry="done", done=dict(kind="success")))),
                  control=dict(precedence=["mission"]), plugins=dict(mission=dict(use="plugin://fastsim/mission")))
    before = copy.deepcopy(source)
    path = model_run(source, dict(model_plugin=dict(use="plugin://fastsim/model")), tmp_path / "run.yaml")
    actual = yaml.safe_load(path.read_text())
    assert source == before
    assert actual["scenario"]["behavior"] == {}
    assert "mission" not in actual["plugins"] and actual["control"]["precedence"] == ["model"]
    assert actual["plugins"]["record"]["use"] == "plugin://fastsim/record"


def test_production_dependency_must_not_escape_asset_volume(tmp_path):
    source = dict(schema="fastsim/2", scenario=dict(behavior=dict(task=dict(entry="end"))), value="asset://../secret")
    with pytest.raises(ValueError, match="dependency"):
        model_run(source, dict(model_plugin=dict(use="plugin://fastsim/model"), asset_root=str(tmp_path)), tmp_path/"run.yaml")


def test_production_solver_section_resolves_file_and_preserves_selector(tmp_path):
    asset_root = tmp_path / "assets"
    resource = asset_root / "configs/solvers.yaml"
    resource.parent.mkdir(parents=True)
    resource.write_text("button: {type: lula}\ncoffee: {type: navigation}\n")
    source = dict(schema="fastsim/2", scenario=dict(behavior=dict(task=dict(entry="end"))),
                  solvers=dict(button="asset://configs/solvers.yaml#button",
                               navigation="asset://configs/solvers.yaml#coffee"))
    before = copy.deepcopy(source)
    path = model_run(source, dict(model_plugin=dict(use="plugin://fastsim/model"),
                                 asset_root=str(asset_root)), tmp_path / "run.yaml")
    actual = yaml.safe_load(path.read_text())
    assert source == before
    assert actual["solvers"] == dict(button=str(resource) + "#button", navigation=str(resource) + "#coffee")


def test_production_solver_section_does_not_bypass_asset_boundary(tmp_path):
    asset_root = tmp_path / "assets"
    asset_root.mkdir()
    (tmp_path / "secret.yaml").write_text("button: {}\n")
    source = dict(schema="fastsim/2", scenario=dict(behavior=dict(task=dict(entry="end"))),
                  solver="asset://../secret.yaml#button")
    with pytest.raises(ValueError, match="dependency"):
        model_run(source, dict(model_plugin=dict(use="plugin://fastsim/model"),
                               asset_root=str(asset_root)), tmp_path / "run.yaml")


def test_final_result_is_idempotent_and_rejects_overwrite(tmp_path):
    report = dict(sample_id="one", run_id="run-1", success=False, total_score=25)
    first = receive_result(tmp_path, report)
    assert receive_result(tmp_path, report) == first
    with pytest.raises(ValueError, match="immutable"):
        receive_result(tmp_path, dict(report, total_score=100))


def test_record_and_live_consumer_receive_the_identical_fact(tmp_path):
    received = []
    publisher = SimpleNamespace(publish=lambda topic, value: received.append((topic, value)))
    context = SimpleNamespace(run_id="run-2", binding=SimpleNamespace(),
                              services=SimpleNamespace(require=lambda key:publisher))
    events = EvaluationEvents(context, tmp_path)
    fact = events.publish("sample", dict(score=None, success=None, tick=12))
    saved = json.loads((tmp_path/"evaluation-events.jsonl").read_text())
    assert all(topic == "evaluation.sample" for topic, _ in received)
    assert json.loads("".join(value["json_fragment"] for _, value in received)) == fact == saved
    assert saved["sequence"] == 1 and saved["payload"]["score"] is None


def test_portal_preserves_history_after_restart_and_streams_ranges(tmp_path):
    batch = tmp_path/"batch-one";batch.mkdir()
    (batch/"clip.mp4").write_bytes(b"0123456789")
    (batch/"runner-status.json").write_text(json.dumps(dict(status="running")))
    manifest = dict(batch_id="batch-1", results_root=str(tmp_path), cameras={}, display=dict(title="测试"))
    register_batch(batch, manifest, dict(planned_count=2, completed_count=0, mean_score=None, success_rate=None))
    # Reconstruct the handler from persistent files, with no in-memory batch registration.
    server = ThreadingHTTPServer(("127.0.0.1",0),handler(tmp_path))
    worker = threading.Thread(target=server.serve_forever,daemon=True);worker.start()
    base = "http://127.0.0.1:"+str(server.server_port)
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with opener.open(base+"/api/v1/batches") as response:
            index=json.load(response)
        assert index["batches"]["batch-1"]["status"]=="running"
        with opener.open(base+"/batches/batch-1/") as response:
            text=response.read().decode()
        assert "href=\"report.md\"" in text and "fetch('status?" in text
        request=urllib.request.Request(base+"/batches/batch-1/artifacts/clip.mp4",headers={"Range":"bytes=2-5"})
        with opener.open(request) as response:
            assert response.status==206 and response.read()==b"2345"
        with pytest.raises(urllib.error.HTTPError) as error:
            opener.open(base+"/batches/batch-1/artifacts/%2e%2e/result-index.json")
        assert error.value.code==404
    finally:
        server.shutdown();server.server_close();worker.join(timeout=5)
