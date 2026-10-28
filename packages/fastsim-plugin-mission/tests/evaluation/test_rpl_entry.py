"""CPU contract tests against the selected official RPL configuration modules.

Set FASTSIM_TEST_RPL_REPOSITORY in a standalone checkout.  The integration
fixtures use tiny synthetic weights and never allocate a model or simulator.
"""
import hashlib
import json
import os
from pathlib import Path
import shutil

import pytest
import yaml

from fastsim_plugin_mission.evaluation.rpl_entry import _preset_data, resolve_rpl_entry


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@pytest.fixture
def repository(tmp_path):
    candidates = [Path(os.environ["FASTSIM_TEST_RPL_REPOSITORY"])] if os.environ.get("FASTSIM_TEST_RPL_REPOSITORY") else []
    upstream = next((path for path in candidates if (path / "src/robot_policy_lab/infer_config.py").is_file()), None)
    if upstream is None:
        pytest.skip("set FASTSIM_TEST_RPL_REPOSITORY to test official RPL entry semantics")
    root = tmp_path / "rpl"
    ee = root / "src/robot_policy_lab/ee"
    shutil.copytree(upstream / "src/robot_policy_lab/ee", ee, ignore=shutil.ignore_patterns("__pycache__"))
    shutil.copy(upstream / "src/robot_policy_lab/infer_config.py", ee.parent / "infer_config.py")
    preset = root / "integrations/fastsim_models/run_hybrid_rollout_chunked.py"
    preset.parent.mkdir(parents=True)
    shutil.copy(upstream / "integrations/fastsim_models/run_hybrid_rollout_chunked.py", preset)
    for relative in ("integrations/fastsim_models/mobile_ik.py", "integrations/fastsim_models/posture_ik.py",
                     "integrations/fastsim_models/run_rollout.py", "src/robot_policy_lab/rollout/planners.py",
                     "src/robot_policy_lab/rollout/servo.py", "src/robot_policy_lab/rollout/config.py"):
        target = root / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(upstream / relative, target)
    runtime = root / "configs/runtime/local.yaml"
    runtime.parent.mkdir(parents=True)
    runtime.write_text(yaml.safe_dump(dict(model_python={"pi05": "python-model"}, sim_python="python-sim",
                                          eval_python="python-cpu", ports={"pi05": 50000})))
    return root


@pytest.fixture
def case(repository):
    root = repository
    inference = dict(
        schema_version=1, scene="test-config-start", action_profile="mobile_dual_hybrid_body_velocity_rc_v3_1",
        state_dim=23, action_dim=24, source_hz=30, physics_hz=60, chunk_steps=8, mode_threshold=0.,
        mode_values=[-1, 1], gripper_threshold=0., gripper_speed=2/15, reset_desired_on_chunk=False,
        gate_arm_base_actions=False, arm_integral_enabled=False, base_velocity_limits_root=[2., 2., 5.],
        hold_left=False, hold_base_motion=True,
        convention="g2-hybrid-body-vxy-omega-step-ee-rot6d-rows-rc-mode-pm1-gripper-binary-desired-v3.1",
        label_tick_offset=2, arm_reference="desired", joint_interpolation=True,
        execution_preset="simple-ik-frozen-32", latch_left_state="none", arm_deadband_mm=.3,
        arm_deadband_deg=.1, desired_reanchor_enabled=False, rendering_visibility_policy="camera-primary-ray-partition-post2",
    )
    checkpoint = root / "cache/checkpoint"
    checkpoint.mkdir(parents=True)
    (checkpoint / "inference.yaml").write_text(yaml.safe_dump(inference))
    (checkpoint / "model.safetensors").write_bytes(b"synthetic test weights, not a model")
    train = dict(policy=dict(type="pi05", chunk_size=50), action_chunk=50,
                 dataset_mixture=dict(datasets=[dict(repo_id="local/test-model", control_mode=inference["action_profile"])]))
    (checkpoint / "train_config.json").write_text(json.dumps(train))
    (checkpoint / "run-manifest.json").write_text(json.dumps(dict(settings=dict(horizon=50, action_profile=inference["action_profile"]))))
    def publish():
        """Explicit fixture publication; resolve never refreshes admitted hashes."""
        manifest = dict(model="pi05", step=123, source_run="test-model", files=[
            dict(path=name, size=(checkpoint / name).stat().st_size, sha256=digest(checkpoint / name))
            for name in ("model.safetensors", "train_config.json", "run-manifest.json", "inference.yaml")])
        (checkpoint / "export-manifest.json").write_text(json.dumps(manifest))

    publish()
    scene = root / "configs/scenes/test-config-start.yaml"
    scene.parent.mkdir(parents=True)
    scene.write_text(yaml.safe_dump(dict(name="test-config-start", prompt="Perform the configured test task.",
                                       kinematics="assets/test.urdf")))
    entry = dict(schema="rpl-infer/1", name="test-model", policy=dict(model="pi05", checkpoint="cache/checkpoint"),
                 execution=dict(execution_preset="simple-ik-frozen-32", arm_deadband_mm=.7),
                 defaults=dict(gt_state="placeholder.npy", arm_deadband_mm=.6),
                 cases=[dict(name="test-one", label="Test case", sample="arbitrary-layout", frames=50, seed=42)],
                 runtime=dict(profile="local"))
    path = root / "configs/infer/test.yaml"
    path.parent.mkdir(parents=True)

    def save():
        path.write_text(yaml.safe_dump(entry))
        return path

    def resolve(**kwargs):
        save()
        return resolve_rpl_entry(path, repository_root=root, cache_directory=root / "cache/contract", **kwargs)

    return dict(root=root, checkpoint=checkpoint, scene=scene, entry=entry, path=path,
                inference=inference, save=save, resolve=resolve, publish=publish)


def test_official_preset_is_read_as_data_without_running_rollout(tmp_path):
    path = tmp_path / "rollout.py"
    path.write_text("raise RuntimeError('must never run')\nPRESETS = {'parent': dict(chunk_steps=11)}\n"
                    "PRESETS['simple'] = dict(PRESETS['parent'], chunk_steps=29)\nDEFAULT_PRESET = 'simple'\n")
    presets, default = _preset_data(path)
    assert default == "simple" and presets[default]["chunk_steps"] == 29


def test_official_preset_can_refer_to_a_static_path_without_importing_rollout(tmp_path):
    path = tmp_path / "scripts/rollout.py"
    path.parent.mkdir()
    path.write_text("raise RuntimeError('must never run')\n"
                    "PRESETS = {'base': dict(chunk_steps=32)}\n"
                    "_TABLE = Path(__file__).resolve().parents[1] / 'cache/table.npz'\n"
                    "PRESETS['lookup'] = dict(PRESETS['base'], table=_TABLE)\n"
                    "DEFAULT_PRESET = 'base'\n")
    presets, default = _preset_data(path)
    assert default == "base"
    assert presets["lookup"]["table"] == tmp_path / "cache/table.npz"


def test_preset_data_cannot_execute_arbitrary_named_expression(tmp_path):
    path = tmp_path / "rollout.py"
    marker = tmp_path / "must-not-exist"
    path.write_text("PRESETS = {'base': dict(chunk_steps=32)}\n"
                    f"_VALUE = Path({str(marker)!r}).write_text('unsafe')\n"
                    "PRESETS['bad'] = dict(value=_VALUE)\nDEFAULT_PRESET = 'base'\n")
    with pytest.raises(ValueError, match="Unsupported official preset expression"):
        _preset_data(path)
    assert not marker.exists()


def test_c4_contract_reads_actual_official_curobo_both_elbow_hold120_preset(case):
    case["entry"]["execution"]["execution_preset"] = "simple-ik-frozen-32-curobo-elbow-both-hold120"
    result = case["resolve"]()
    effective = result["effective_execution"]
    assert effective["left_curobo"] is True and effective["both_elbow_cap"] is True
    assert effective["ik_hold_max"] == 120
    assert effective["torso_ik"] == "frozen" and effective["arm_planning"] == "per_target"
    assert result["timing"] == dict(predicted_rows=50, executed_rows=32, ticks_per_row=2,
                                   physics_hz=60, source_hz=30)
    assert effective["action_profile"] == case["inference"]["action_profile"]
    for name in ("mobile_ik", "posture_ik", "run_rollout", "planners", "servo", "rollout_config"):
        reference = result["provenance"]["official_semantics"][name]
        assert reference["sha256"] == digest(reference["local"])


def test_c4_name_cannot_hide_a_changed_official_hold_budget(case):
    source = case["root"] / "integrations/fastsim_models/run_hybrid_rollout_chunked.py"
    case["entry"]["execution"]["execution_preset"] = "simple-ik-frozen-32-curobo-elbow-both-hold120"
    source.write_text(source.read_text() + "\nPRESETS['simple-ik-frozen-32-curobo-elbow-both-hold120'] = dict("
                      "PRESETS['simple-ik-frozen-32-curobo-elbow-both-hold120'], ik_hold_max=121)\n")
    with pytest.raises(ValueError, match="unsupported execution behavior"):
        case["resolve"]()


def test_unknown_nested_preset_mutation_fails_closed(case):
    source = case["root"] / "integrations/fastsim_models/run_hybrid_rollout_chunked.py"
    source.write_text(source.read_text() + "\nPRESETS['simple-ik-frozen-32']['chunk_steps'] = 121\n")
    with pytest.raises(ValueError, match="Unsupported official preset assignment"):
        case["resolve"]()


def test_resolves_one_source_of_behavior_using_official_priority(case):
    case["entry"]["cases"][0]["arm_deadband_mm"] = .4
    result = case["resolve"]()
    assert result["schema"] == "fastsim-rpl-inference-contract/1"
    assert result["timing"] == dict(predicted_rows=50, executed_rows=32, ticks_per_row=2, physics_hz=60, source_hz=30)
    assert result["effective_execution"]["chunk_steps"] == 32  # official preset supersedes raw 8
    assert result["effective_execution"]["arm_deadband_mm"] == .4  # case > defaults > execution > inference
    assert result["seed"] == 42
    assert result["instruction"] == "Perform the configured test task."
    assert result["normalization_dataset_repo_id"] == "local/test-model"
    assert result["provenance"]["checkpoint_files_sha256_verified"]
    json.dumps(result, allow_nan=False)
    assert yaml.safe_load((case["checkpoint"] / "inference.yaml").read_text())["chunk_steps"] == 8
    assert not (case["checkpoint"] / "_LOCAL_VERIFIED.json").exists()


def test_selected_inference_requires_hash_and_preserves_label_contract(case):
    selected = case["root"] / "configs/selected.yaml"
    changed = dict(case["inference"], scene="another-scene")
    selected.write_text(yaml.safe_dump(changed))
    case["entry"]["defaults"].update(inference_config="configs/selected.yaml", inference_config_sha256="0" * 64)
    with pytest.raises(ValueError, match="SHA256 mismatch"):
        case["resolve"]()
    case["entry"]["defaults"]["inference_config_sha256"] = digest(selected)
    result = case["resolve"](instruction="An explicit binding instruction.")
    assert result["instruction"] == "An explicit binding instruction."
    changed["label_tick_offset"] = 1
    selected.write_text(yaml.safe_dump(changed))
    case["entry"]["defaults"]["inference_config_sha256"] = digest(selected)
    with pytest.raises(ValueError, match="convention/profile/tick-offset"):
        case["resolve"]()


def test_unknown_behavior_and_unsupported_preset_fail_closed(case):
    inference = case["checkpoint"] / "inference.yaml"
    changed = dict(case["inference"], hidden_motion_override=True)
    inference.write_text(yaml.safe_dump(changed))
    case["publish"]()
    with pytest.raises(ValueError, match="Unsupported inference behavior fields"):
        case["resolve"]()
    inference.write_text(yaml.safe_dump(case["inference"]))
    case["publish"]()
    case["entry"]["execution"]["execution_preset"] = "joint-line-h2"
    with pytest.raises(ValueError, match="simple-ik-frozen-32 only"):
        case["resolve"]()


def test_case_behavior_conflicts_are_not_silently_discarded(case):
    second = dict(case["entry"]["cases"][0], name="different-seed", seed=7)
    case["entry"]["cases"].append(second)
    with pytest.raises(ValueError, match="different model execution contracts"):
        case["resolve"]()


def test_checkpoint_cache_mapping_must_be_bound_to_export_manifest(case):
    case["entry"]["policy"]["checkpoint"] = "s3://example/checkpoints/some-model/123/"
    with pytest.raises(ValueError, match="requires export_manifest_sha256"):
        case["resolve"](checkpoint_directory=str(case["checkpoint"]))
    with pytest.raises(ValueError, match="export manifest SHA256 mismatch"):
        case["resolve"](checkpoint_directory=dict(local=str(case["checkpoint"]), export_manifest_sha256="0" * 64))
    result = case["resolve"](checkpoint_directory=dict(local=str(case["checkpoint"]),
                         export_manifest_sha256=digest(case["checkpoint"] / "export-manifest.json")))
    assert result["checkpoint"]["uri"] == case["entry"]["policy"]["checkpoint"]
    (case["checkpoint"] / "model.safetensors").write_bytes(b"synthetic test weights, not a MODEl")
    with pytest.raises(ValueError, match="Checkpoint file SHA256 mismatch"):
        case["resolve"](checkpoint_directory=dict(local=str(case["checkpoint"]),
                             export_manifest_sha256=digest(case["checkpoint"] / "export-manifest.json")))


def test_missing_instruction_requires_a_binding_instead_of_task_guess(case):
    case["scene"].unlink()
    with pytest.raises(ValueError, match="explicit instruction binding"):
        case["resolve"]()
    assert case["resolve"](instruction="Task chosen by the model owner.")["instruction"] == "Task chosen by the model owner."


def test_machine_ports_and_interpreters_do_not_change_behavior(case):
    before = case["resolve"]()
    case["entry"]["runtime"].update(model_python={"pi05": "/another/python"}, ports={"pi05": 54321})
    after = case["resolve"]()
    for key in ("effective_execution", "timing", "seed", "instruction", "normalization_dataset_repo_id"):
        assert before[key] == after[key]
    assert after["runtime"]["ports"]["pi05"] == 54321


def _raw_measured(case):
    checkpoint = case['checkpoint']
    inference = dict(case['inference'], action_profile='mobile_dual_hybrid_body_velocity_rc_v3',
        convention='g2-hybrid-body-vxy-omega-step-ee-rot6d-rows-rc-mode-pm1-gripper-binary-v3',
        arm_reference='measured', desired_reanchor_enabled=False)
    reference = case['root']/'configs/raw-measured.yaml'
    reference.write_text(yaml.safe_dump(inference))
    train = json.loads((checkpoint/'train_config.json').read_text())
    train['dataset_mixture']['datasets'][0]['control_mode'] = inference['action_profile']
    (checkpoint/'train_config.json').write_text(json.dumps(train))
    for name in ('inference.yaml', 'export-manifest.json', 'run-manifest.json'):
        (checkpoint/name).unlink()
    uri = 's3://example/owner/raw-checkpoint/015000/'
    receipt = dict(schema='fastsim-rpl-model-content/1', authority='deployment_content_receipt',
        model='pi05', step=15000, checkpoint_uri=uri, instruction='Authored model instruction.',
        files=[dict(path=name, sha256=digest(checkpoint/name), size=(checkpoint/name).stat().st_size)
               for name in ('train_config.json', 'model.safetensors')])
    content = case['root']/'configs/content.json'
    content.write_text(json.dumps(receipt))
    case['entry']['model_artifacts'] = dict(uri=str(content), sha256=digest(content))
    case['entry']['policy']['checkpoint'] = uri
    case['entry']['defaults'].update(inference_config=str(reference), inference_config_sha256=digest(reference))
    return checkpoint, content, reference, receipt


def test_raw_measured_checkpoint_uses_pinned_receipt_without_fabricated_export(case):
    checkpoint, _, _, _ = _raw_measured(case)
    result = case['resolve'](checkpoint_directory=dict(local=str(checkpoint)))
    assert result['effective_execution']['arm_reference'] == 'measured'
    assert result['effective_execution']['desired_reanchor_enabled'] is False
    assert result['effective_execution']['hold_left'] is False
    assert result['timing']['executed_rows'] == 32
    assert result['instruction'] == 'Authored model instruction.'
    assert result['checkpoint']['authority'] == 'deployment_content_receipt'
    assert 'export_manifest_sha256' not in result['checkpoint']
    assert result['provenance']['checkpoint_export_manifest'] is None
    assert not (checkpoint/'export-manifest.json').exists()
    (checkpoint/'model.safetensors').write_bytes(b'different model')
    with pytest.raises(ValueError, match='size mismatch|SHA256 mismatch'):
        case['resolve'](checkpoint_directory=dict(local=str(checkpoint)))


@pytest.mark.parametrize('hold_left', [False, True])
def test_raw_measured_candidate_keeps_explicit_hold_and_interpolation(case, hold_left):
    checkpoint, _, reference, receipt = _raw_measured(case)
    inference = yaml.safe_load(reference.read_text())
    inference.update(hold_left=hold_left, joint_interpolation=True,
                     execution_preset='simple-ik-frozen-32', hold_base_motion=True,
                     scene=str(case['root'] / 'unavailable-author-machine/scene.yaml'))
    reference.write_text(yaml.safe_dump(inference))
    case['entry']['defaults']['inference_config_sha256'] = digest(reference)
    # The selected candidate owns hold_left: no copied entry override may mask it.
    assert 'hold_left' not in case['entry']['execution']
    result = case['resolve'](checkpoint_directory=dict(local=str(checkpoint)),
                             instruction=receipt['instruction'])
    assert result['effective_execution']['hold_left'] is hold_left
    assert result['effective_execution']['joint_interpolation'] is True
    assert result['effective_execution']['arm_reference'] == 'measured'
    assert result['effective_execution']['desired_reanchor_enabled'] is False
    assert result['timing'] == dict(predicted_rows=50, executed_rows=32, ticks_per_row=2,
                                  physics_hz=60, source_hz=30)
    assert result['instruction'] == receipt['instruction']
    assert result['checkpoint']['model_sha256'] == digest(checkpoint / 'model.safetensors')
    assert result['provenance']['scene'] is None


@pytest.mark.parametrize('hold_left', [0, 1, 'false', 'true', None, [], {}])
def test_hold_left_requires_strict_boolean_in_selected_inference(case, hold_left):
    checkpoint, _, reference, _ = _raw_measured(case)
    inference = yaml.safe_load(reference.read_text())
    inference['hold_left'] = hold_left
    reference.write_text(yaml.safe_dump(inference))
    case['entry']['defaults']['inference_config_sha256'] = digest(reference)
    with pytest.raises(ValueError, match='hold_left must be a boolean'):
        case['resolve'](checkpoint_directory=dict(local=str(checkpoint)))


@pytest.mark.parametrize("reference_type", ["uri", "local", "string"])
def test_raw_content_receipt_requires_a_pinned_reference(case, reference_type):
    checkpoint, content, _, _ = _raw_measured(case)
    case['entry']['model_artifacts'] = str(content) if reference_type == 'string' else {reference_type: str(content)}
    with pytest.raises(ValueError, match='model_artifacts requires an explicit SHA256'):
        case['resolve'](checkpoint_directory=dict(local=str(checkpoint)))


def test_raw_content_receipt_accepts_a_verified_content_addressed_uri(case):
    checkpoint, content, _, _ = _raw_measured(case)
    receipt_sha = digest(content)
    case['entry']['model_artifacts'] = dict(
        uri='s3://example/.objects/models/' + receipt_sha + '/content.json', local=str(content))
    result = case['resolve'](checkpoint_directory=dict(local=str(checkpoint)))
    assert result['checkpoint']['content_receipt']['sha256'] == receipt_sha
    assert result['instruction'] == 'Authored model instruction.'


def test_raw_content_receipt_tampering_cannot_change_a_pinned_instruction(case):
    checkpoint, content, _, receipt = _raw_measured(case)
    case['resolve'](checkpoint_directory=dict(local=str(checkpoint)))
    receipt['instruction'] = 'A different unapproved instruction.'
    content.write_text(json.dumps(receipt))
    with pytest.raises(ValueError, match='Artifact SHA256 mismatch'):
        case['resolve'](checkpoint_directory=dict(local=str(checkpoint)))


def test_export_manifest_must_cover_its_inference_configuration(case):
    manifest = case['checkpoint'] / 'export-manifest.json'
    published = json.loads(manifest.read_text())
    published['files'] = [row for row in published['files'] if row['path'] != 'inference.yaml']
    manifest.write_text(json.dumps(published))
    with pytest.raises(ValueError, match='export manifest is missing inference.yaml'):
        case['resolve']()


def test_cached_inference_tampering_is_rejected_without_republishing_manifest(case):
    case['resolve']()  # Also exercises the verified-hash cache on a later read.
    manifest = case['checkpoint'] / 'export-manifest.json'
    published = manifest.read_bytes()
    inference = case['checkpoint'] / 'inference.yaml'
    before = inference.read_text()
    after = before.replace('gripper_speed: 0.13333333333333333', 'gripper_speed: 0.10000000000000000')
    assert before != after and len(before) == len(after)
    inference.write_text(after)
    with pytest.raises(ValueError, match='Checkpoint file SHA256 mismatch: inference.yaml'):
        case['resolve']()
    assert manifest.read_bytes() == published


def test_raw_measured_receipt_cannot_relabel_profile_or_checkpoint(case):
    checkpoint, content, _, receipt = _raw_measured(case)
    receipt['checkpoint_uri'] = 's3://example/another-checkpoint/'
    content.write_text(json.dumps(receipt))
    case['entry']['model_artifacts']['sha256'] = digest(content)
    with pytest.raises(ValueError, match='selected checkpoint URI'):
        case['resolve'](checkpoint_directory=dict(local=str(checkpoint)))


def test_measured_profile_rejects_desired_reanchor(case):
    checkpoint, _, reference, _ = _raw_measured(case)
    inference = yaml.safe_load(reference.read_text())
    inference['desired_reanchor_enabled'] = True
    reference.write_text(yaml.safe_dump(inference))
    case['entry']['defaults']['inference_config_sha256'] = digest(reference)
    with pytest.raises(ValueError, match='reanchor'):
        case['resolve'](checkpoint_directory=dict(local=str(checkpoint)))


def test_unvalidated_visibility_policy_is_rejected(case):
    case["entry"]["execution"]["rendering_visibility_policy"] = "fixed-hidden-union"
    with pytest.raises(ValueError, match="requires camera-primary-ray-partition-post2"):
        case["resolve"]()


def test_reanchor_and_interpolation_come_from_model_configuration(case):
    path = case["checkpoint"] / "inference.yaml"
    value = dict(case["inference"], desired_reanchor_enabled=True, joint_interpolation=False)
    path.write_text(yaml.safe_dump(value))
    case["publish"]()
    result = case["resolve"]()
    assert result["effective_execution"]["desired_reanchor_enabled"] is True
    assert result["effective_execution"]["joint_interpolation"] is False
    assert "frames" in result["provenance"]["case_fields_not_used_for_mission_control"]


def test_published_robot_metadata_is_preserved_and_urdf_identity_is_enforced(case):
    urdf = case["root"] / "assets/test.urdf"
    urdf.parent.mkdir(parents=True)
    urdf.write_text("<robot name='test'/>")
    value = dict(case["inference"], production_configuration_verified=False,
                 robot_sha256=dict(urdf=digest(urdf), usd="a" * 64))
    path = case["checkpoint"] / "inference.yaml"
    path.write_text(yaml.safe_dump(value))
    case["publish"]()
    result = case["resolve"]()
    assert result["effective_execution"]["production_configuration_verified"] is False
    assert result["resources"]["urdf"]["expected_sha256"] == digest(urdf)
    assert result["provenance"]["published_robot_sha256"]["usd"] == "a" * 64
    assert "provenance only" in result["provenance"]["usd_sha256_scope"]
    value["robot_sha256"]["urdf"] = "0" * 64
    path.write_text(yaml.safe_dump(value))
    case["publish"]()
    with pytest.raises(ValueError, match="scene URDF SHA256 conflicts"):
        case["resolve"]()


@pytest.mark.parametrize("field,value,error", [
    ("production_configuration_verified", "false", "must be a boolean"),
    ("robot_sha256", {"urdf": "not-a-hash"}, "64-digit SHA256"),
    ("robot_sha256", ["a" * 64], "must be a mapping"),
])
def test_malformed_published_metadata_is_rejected(case, field, value, error):
    path = case["checkpoint"] / "inference.yaml"
    path.write_text(yaml.safe_dump(dict(case["inference"], **{field: value})))
    case["publish"]()
    with pytest.raises(ValueError, match=error):
        case["resolve"]()


def test_declared_urdf_hash_is_kept_when_machine_binding_is_required(case):
    case["scene"].unlink()
    path = case["checkpoint"] / "inference.yaml"
    path.write_text(yaml.safe_dump(dict(case["inference"], robot_sha256={"urdf": "b" * 64})))
    case["publish"]()
    result = case["resolve"](instruction="Explicit task instruction.")
    assert result["resources"]["urdf"]["path"] is None
    assert result["resources"]["urdf"]["sha256"] == "b" * 64


def test_official_checkpoint_locator_can_be_explicitly_relocated_without_changing_model(case):
    case["entry"]["policy"]["checkpoint"] = "/unavailable/model-publisher/checkpoint"
    canonical = "s3://example/checkpoints/the-published-model/123/"
    result = case["resolve"](checkpoint_uri=canonical, checkpoint_directory=dict(
        local=str(case["checkpoint"]), export_manifest_sha256=digest(case["checkpoint"] / "export-manifest.json")))
    assert result["checkpoint"]["uri"] == canonical
    assert result["provenance"]["published_checkpoint_locator"] == "/unavailable/model-publisher/checkpoint"
    assert result["provenance"]["explicit_checkpoint_locator"] == canonical
    assert result["effective_execution"]["arm_reference"] == "desired"


def test_no_explicit_checkpoint_selection_is_recorded_as_none(case):
    assert case["resolve"]()["provenance"]["explicit_checkpoint_locator"] is None


def test_checkpoint_scene_fallback_requires_manifest_membership_and_matching_name(case):
    checkpoint = case["checkpoint"]
    published = checkpoint / "scene-config.yaml"
    published.write_bytes(case["scene"].read_bytes())
    case["scene"].unlink()
    with pytest.raises(ValueError, match="explicit instruction binding"):
        case["resolve"]()
    manifest = checkpoint / "export-manifest.json"
    document = json.loads(manifest.read_text())
    document["files"].append(dict(path="scene-config.yaml", size=published.stat().st_size, sha256=digest(published)))
    manifest.write_text(json.dumps(document))
    result = case["resolve"]()
    assert result["instruction"] == "Perform the configured test task."
    assert result["provenance"]["scene"]["sha256"] == digest(published)
    scene = yaml.safe_load(published.read_text())
    scene["name"] = "another-scene"
    published.write_text(yaml.safe_dump(scene))
    document["files"][-1].update(size=published.stat().st_size, sha256=digest(published))
    manifest.write_text(json.dumps(document))
    with pytest.raises(ValueError, match="scene-config name conflicts"):
        case["resolve"]()


def test_instruction_metadata_fallback_records_its_file_evidence(case):
    case["scene"].unlink()
    metadata = case["checkpoint"] / "dataset-meta/meta/tasks.jsonl"
    metadata.parent.mkdir(parents=True)
    metadata.write_text(json.dumps(dict(task="One published metadata instruction."))+"\n")
    result = case["resolve"]()
    assert result["instruction"] == "One published metadata instruction."
    assert result["provenance"]["instruction"]["source"] == "checkpoint_task_metadata"
    assert result["provenance"]["instruction"]["files"][0]["sha256"] == digest(metadata)
