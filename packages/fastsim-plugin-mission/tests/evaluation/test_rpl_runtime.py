"""Single-entry generation and owned process lifecycle, without a model or GPU."""

import copy
import json
import signal
import subprocess
import sys
import venv
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from fastsim_plugin_mission.evaluation import rpl_entry, rpl_runtime
from fastsim_plugin_mission.evaluation.batch_config import load_config
from fastsim_plugin_mission.evaluation.artifacts import sha256


@pytest.fixture
def setup(tmp_path, monkeypatch):
    repository = tmp_path / "robot-policy-lab"
    (repository / "integrations/fastsim_opentau").mkdir(parents=True)
    (repository / "integrations/fastsim_opentau/server.py").write_text("# CPU fixture only\n")
    urdf = tmp_path / "robot.urdf"
    urdf.write_text("<robot/>\n")
    configs = tmp_path / "ik"
    configs.mkdir()
    contract = dict(schema="fastsim-rpl-inference-contract/1", model="pi05", instruction="Authored task.", seed=42,
        checkpoint=dict(path=str(tmp_path / "checkpoint"), model_sha256="a"*64),
        effective_execution=dict(chunk_steps=32, rendering_visibility_policy="camera-primary-ray-partition-post2"),
        timing=dict(predicted_rows=50, executed_rows=32, ticks_per_row=2, physics_hz=60, source_hz=30),
        resources=dict(urdf=None, ik_config_directory=None), runtime={}, provenance={},
        normalization_dataset_repo_id="published/dataset")
    calls = []

    def resolve(reference, **kwargs):
        calls.append((reference, kwargs))
        return copy.deepcopy(contract)

    monkeypatch.setattr(rpl_entry, "resolve_rpl_entry", resolve)
    monkeypatch.setitem(sys.modules, "fastsim_plugin_mission.evaluation.rpl_checkpoint",
                        SimpleNamespace(prepare_serving_checkpoint=lambda c, p: p))
    cfg = dict(output_directory=str(tmp_path / "results"), rpl_inference=dict(uri="configs/infer/model.yaml", instruction="Explicit."),
               rpl_runtime=dict(repository_root=str(repository), model_python=sys.executable, sdk_python=sys.executable,
                                urdf=str(urdf), ik_config_directory=str(configs), ports=dict(native=50101, sdk=8011),
                                startup_timeout_s=.01, shutdown_timeout_s=.01))
    return SimpleNamespace(cfg=cfg, contract=contract, calls=calls, root=tmp_path, repository=repository)


def prepare(setup):
    cfg = copy.deepcopy(setup.cfg)
    rpl_runtime.prepare_rpl_runtime(cfg, base=setup.root)
    return cfg


def test_generated_service_has_one_contract_and_no_model_timing_overrides(setup, monkeypatch):
    monkeypatch.setattr(rpl_runtime.subprocess, "Popen", lambda *a, **k: pytest.fail("prepare launched a process"))
    cfg = prepare(setup)
    folder = Path(cfg["rpl_runtime_resolved"]["directory"])
    service = yaml.safe_load((folder / "service.yaml").read_text())["config"]
    assert service["rpl_contract"] == str(folder / "contract.json")
    assert not {"executed_rows", "predicted_rows", "ticks_per_row", "physics_hz", "seed", "inference_yaml", "execution_yaml"} & set(service)
    assert cfg["model_deployment"]["uri"] == str(folder / "deployment.yaml")
    assert setup.calls[0][1]["instruction"] == "Explicit."
    deployment = yaml.safe_load((folder / "deployment.yaml").read_text())
    assert deployment["model_plugin"]["config"]["policy"]["config"]["instruction"] == "Authored task."
    assert deployment["runtime_overrides"]["physics_hz"] == 60
    assert "fruit" not in (folder / "deployment.yaml").read_text().lower()


def test_builtin_robot_profile_selects_this_distributions_current_adapter(setup, monkeypatch):
    from fastsim_plugin_mission.evaluation import sdk_adapter

    # Simulate a subsequent release without changing the historical robot profile.
    # Generation must follow the installed factory, preserving the robot bindings.
    monkeypatch.setattr(sdk_adapter, "ADAPTER_VERSION", "9.8.7")
    cfg = prepare(setup)
    folder = Path(cfg["rpl_runtime_resolved"]["directory"])
    deployment = yaml.safe_load((folder / "deployment.yaml").read_text())
    policy = deployment["model_plugin"]["config"]["policy"]
    assert policy["use"] == sdk_adapter.ADAPTER_ID + "@9.8.7"
    assert policy["config"]["required_channels"]
    assert policy["config"]["targets"]
    assert deployment["cameras"] == {
        "head": "sensors.head.camera.rgb",
        "left_hand": "sensors.left_hand.camera.rgb",
        "right_hand": "sensors.right_hand.camera.rgb",
    }


def test_real_symlink_venv_interpreters_preserve_their_environment(setup):
    environment = setup.root / "machine-env"
    venv.EnvBuilder(with_pip=False, symlinks=True).create(environment)
    interpreter = environment / "bin/python"
    assert interpreter.is_symlink()
    setup.cfg["rpl_runtime"]["model_python"] = "./machine-env/bin/../bin/python"
    setup.cfg["rpl_runtime"]["sdk_python"] = str(interpreter)
    runtime = prepare(setup)["rpl_runtime_resolved"]
    assert runtime["model_python"] == str(interpreter)
    assert runtime["sdk_python"] == str(interpreter)
    assert Path(runtime["model_python"]) != interpreter.resolve()
    actual = json.loads(subprocess.check_output([
        runtime["model_python"], "-c",
        "import json,sys; print(json.dumps(dict(executable=sys.executable,prefix=sys.prefix)))",
    ], text=True))
    assert actual == dict(executable=str(interpreter), prefix=str(environment))


@pytest.mark.parametrize("field", ["model_deployment", "model_plugin", "cameras", "runtime_overrides"])
def test_single_entry_rejects_parallel_manual_contracts(setup, field):
    setup.cfg[field] = {}
    with pytest.raises(ValueError, match="manual deployment"):
        prepare(setup)


def test_unknown_selection_or_runtime_fields_are_not_silently_ignored(setup):
    setup.cfg["rpl_inference"]["seed"] = 7
    with pytest.raises(ValueError, match="unsupported selection"):
        prepare(setup)
    setup.cfg["rpl_inference"].pop("seed")
    setup.cfg["rpl_runtime"]["executed_rows"] = 8
    with pytest.raises(ValueError, match="machine bindings"):
        prepare(setup)


def test_existing_output_contract_cannot_change_on_resume(setup):
    prepare(setup)
    prepare(setup)
    setup.contract["timing"]["executed_rows"] = 8
    with pytest.raises(ValueError, match="existing output"):
        prepare(setup)


def test_batch_physics_hz_must_match_the_official_timing(setup):
    setup.cfg["physics_hz"] = 30
    with pytest.raises(ValueError, match="physics_hz conflicts"):
        prepare(setup)
    setup.cfg["physics_hz"] = 60
    assert prepare(setup)["physics_hz"] == 60


def test_machine_urdf_mapping_can_only_relocate_identical_robot_bytes(setup):
    urdf = Path(setup.cfg["rpl_runtime"]["urdf"])
    setup.contract["resources"]["urdf"] = dict(path="/official/source.urdf", sha256=sha256(urdf))
    urdf.write_text("<robot name='different_robot'/>\n")
    with pytest.raises(ValueError, match="URDF bytes"):
        prepare(setup)


def test_load_config_generates_deployment_but_never_starts_model(setup, monkeypatch):
    monkeypatch.setattr(rpl_runtime.subprocess, "Popen", lambda *a, **k: pytest.fail("load_config launched a process"))
    cfg = dict(setup.cfg, schema="fastsim-evaluation-batch/1", project="project.yaml",
               episodes=[dict(id="example", source_yaml="source.yaml")])
    path = setup.root / "batch.yaml"
    path.write_text(yaml.safe_dump(cfg))
    loaded = load_config(path)
    assert loaded["model_plugin"]["config"]["transport"]["config"]["endpoint"] == "http://127.0.0.1:8011"
    assert loaded["cameras"] == {"head": "sensors.head.camera.rgb", "left_hand": "sensors.left_hand.camera.rgb",
                                  "right_hand": "sensors.right_hand.camera.rgb"}


class Process:
    def __init__(self, pid, exit_code=None):
        self.pid, self.returncode = pid, exit_code

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        self.returncode = self.returncode if self.returncode is not None else -signal.SIGTERM
        return self.returncode


def process_fixture(monkeypatch, fail_sdk=False, never_ready=False):
    created, killed, connections = [], [], {}

    def spawn(command, **kwargs):
        process = Process(2000000+len(created), 3 if fail_sdk and created else None)
        created.append((process, command, kwargs))
        return process

    def opened(port):
        connections[port] = connections.get(port, 0)+1
        return False if never_ready or (fail_sdk and port == 8011) else connections[port] > 1

    def kill(group, number):
        killed.append((group, number))
        raise ProcessLookupError

    monkeypatch.setattr(rpl_runtime.subprocess, "Popen", spawn)
    monkeypatch.setattr(rpl_runtime, "_port_open", opened)
    monkeypatch.setattr(rpl_runtime, "_group_owns_listener", lambda group, port: True)
    monkeypatch.setattr(rpl_runtime.os, "killpg", kill)
    return created, killed


def test_real_cli_commands_and_failure_cleanup_only_owned_groups(setup, monkeypatch):
    created, killed = process_fixture(monkeypatch)
    manager = rpl_runtime.ManagedRPLRuntime(prepare(setup))
    previous = signal.getsignal(signal.SIGTERM)
    manager.start()
    assert len(created) == 2
    assert created[0][1][1].endswith("integrations/fastsim_opentau/server.py")
    assert "--dataset-repo-id" in created[0][1]
    assert created[1][1][1:4] == ["-m", "fastsim_model", "serve"]
    assert created[0][2]["env"]["PYTHONPATH"].split(":")[0] == str(setup.repository / "repos/OpenTau/src")
    manager.close()
    assert {pid for pid, _ in killed} == {p.pid for p, _, _ in created}
    assert all(p.poll() is not None for p, _, _ in created)
    assert signal.getsignal(signal.SIGTERM) is previous
    manager.close()
    assert len(killed) == 2


@pytest.mark.parametrize("failure", ["native_timeout", "sdk_exit"])
def test_partial_startup_timeout_or_exception_cleans_started_services(setup, monkeypatch, failure):
    created, killed = process_fixture(monkeypatch, fail_sdk=failure == "sdk_exit", never_ready=failure == "native_timeout")
    manager = rpl_runtime.ManagedRPLRuntime(prepare(setup))
    with pytest.raises((TimeoutError, RuntimeError)):
        manager.start()
    assert all(p.poll() is not None for p, _, _ in created)
    assert {pid for pid, _ in killed} == {p.pid for p, _, _ in created}
    manager.close()
    audit = json.loads((Path(manager.settings["directory"]) / "processes.json").read_text())
    assert audit["status"] == "startup_failed_cleaned"


def test_occupied_service_port_is_not_reused_or_terminated(setup, monkeypatch):
    monkeypatch.setattr(rpl_runtime, "_port_open", lambda port: True)
    monkeypatch.setattr(rpl_runtime.subprocess, "Popen", lambda *a, **k: pytest.fail("occupied port replaced"))
    monkeypatch.setattr(rpl_runtime.os, "killpg", lambda *a: pytest.fail("unowned process signalled"))
    manager = rpl_runtime.ManagedRPLRuntime(prepare(setup))
    with pytest.raises(RuntimeError, match="existing process"):
        manager.start()


def test_exited_parent_still_cleans_its_owned_descendant_group(setup, monkeypatch):
    created, killed = process_fixture(monkeypatch)
    manager = rpl_runtime.ManagedRPLRuntime(prepare(setup))
    manager.start()
    for process, _, _ in created:
        process.returncode = 0
    manager.close()
    assert {pid for pid, _ in killed} == {p.pid for p, _, _ in created}


def test_unrelated_listener_appearing_during_startup_is_not_accepted(setup, monkeypatch):
    created, killed = process_fixture(monkeypatch)
    monkeypatch.setattr(rpl_runtime, "_group_owns_listener", lambda group, port: False)
    manager = rpl_runtime.ManagedRPLRuntime(prepare(setup))
    with pytest.raises(TimeoutError):
        manager.start()
    assert len(created) == 1
    assert killed[0][0] == created[0][0].pid
