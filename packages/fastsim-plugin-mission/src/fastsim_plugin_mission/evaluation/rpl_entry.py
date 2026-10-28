"""Resolve an official RPL entry into one audited Mission inference contract.

Official RPL validation, label validation, execution defaults and preset data are
read from the selected checkout.  This module does not load a model, prepare a
simulation asset, or change a source configuration.  Mission currently supports
the published PI0.5 rc_v3 and rc_v3.1, both-arm, held-base simple-IK execution profile.
"""
from __future__ import annotations

import ast
import hashlib
import importlib
import importlib.util
import json
import math
from pathlib import Path
import re
import sys
import types
import urllib.parse

import yaml

from .artifacts import sha256


SCHEMA = "fastsim-rpl-inference-contract/1"
PROFILE = "mobile_dual_hybrid_body_velocity_rc_v3_1"
MEASURED_PROFILE = "mobile_dual_hybrid_body_velocity_rc_v3"
SUPPORTED_EXECUTION_PRESETS = (
    "simple-ik-frozen-32",
    "simple-ik-frozen-32-curobo-elbow-both-hold120",
)
_C4_RUNTIME_SOURCES = {
    "mobile_ik": "integrations/fastsim_models/mobile_ik.py",
    "posture_ik": "integrations/fastsim_models/posture_ik.py",
    "run_rollout": "integrations/fastsim_models/run_rollout.py",
    "planners": "src/robot_policy_lab/rollout/planners.py",
    "servo": "src/robot_policy_lab/rollout/servo.py",
    "rollout_config": "src/robot_policy_lab/rollout/config.py",
}
_INFERENCE_KEYS = {
    "schema_version", "scene", "action_profile", "state_dim", "action_dim", "source_hz", "physics_hz",
    "chunk_steps", "mode_threshold", "mode_values", "gripper_threshold", "gripper_speed",
    "reset_desired_on_chunk", "gate_arm_base_actions", "arm_integral_enabled", "base_velocity_limits_root",
    "hold_left", "convention", "label_tick_offset", "arm_reference", "joint_interpolation", "execution_preset",
    "latch_left_state", "arm_deadband_mm", "arm_deadband_deg", "desired_reanchor_enabled",
    "desired_reanchor_translation_m", "desired_reanchor_rotation_deg", "dataset", "hold_base_motion",
    "rendering_visibility_policy", "base_tick_shift",
    "production_configuration_verified", "robot_sha256",
}


def _mapping(value, name):
    if not isinstance(value, dict):
        raise ValueError(name + " must be a mapping")
    return value


def _reference(path, *, uri=None):
    path = Path(path).resolve()
    return dict(uri=str(uri or path), local=str(path), sha256=sha256(path))


def _document(path):
    return _mapping(yaml.safe_load(Path(path).read_text()), str(path))


def _load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise ValueError("Cannot load official RPL configuration module: " + str(path))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _official(root):
    paths = {
        "infer_config": root / "src/robot_policy_lab/infer_config.py",
        "hybrid_execution": root / "src/robot_policy_lab/ee/hybrid_execution.py",
        "hybrid_v2": root / "src/robot_policy_lab/ee/hybrid_v2.py",
        "presets": root / "integrations/fastsim_models/run_hybrid_rollout_chunked.py",
    }
    refs = {name: _reference(path) for name, path in paths.items()}
    # A private package namespace avoids picking up another installed RPL checkout.
    token = hashlib.sha256((str(root) + json.dumps(refs, sort_keys=True)).encode()).hexdigest()[:16]
    namespace = "_fastsim_rpl_contract_" + token
    for name, directory in ((namespace, root / "src/robot_policy_lab"),
                            (namespace + ".ee", root / "src/robot_policy_lab/ee")):
        if name not in sys.modules:
            package = types.ModuleType(name)
            package.__path__ = [str(directory)]
            sys.modules[name] = package
    infer = _load_module(namespace + ".infer_config", paths["infer_config"])
    hybrid = importlib.import_module(namespace + ".ee.hybrid_v2")
    execution = importlib.import_module(namespace + ".ee.hybrid_execution")
    presets, default = _preset_data(paths["presets"])
    return infer, hybrid, execution, presets, default, refs


def _preset_data(path):
    """Read official data assignments without importing the GPU rollout module."""
    values = {}
    tree = ast.parse(Path(path).read_text())
    definitions = {node.targets[0].id: node.value for node in tree.body
                   if isinstance(node, ast.Assign) and len(node.targets) == 1
                   and isinstance(node.targets[0], ast.Name)}
    resolving = set()

    def value(node):
        if isinstance(node, ast.Constant):
            return node.value
        if isinstance(node, ast.Name):
            if node.id == "__file__":
                return str(Path(path).resolve())
            if node.id in values:
                return values[node.id]
            if node.id in definitions and node.id not in resolving:
                resolving.add(node.id)
                try:
                    values[node.id] = value(definitions[node.id])
                    return values[node.id]
                finally:
                    resolving.remove(node.id)
        if isinstance(node, ast.Dict):
            return {value(k): value(v) for k, v in zip(node.keys, node.values, strict=True)}
        if isinstance(node, (ast.List, ast.Tuple)):
            return [value(item) for item in node.elts]
        if isinstance(node, ast.Subscript):
            return value(node.value)[value(node.slice)]
        if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
            return -value(node.operand)
        # New official presets refer to a local posture-table Path constant.
        # Resolve only this static pathlib syntax; do not execute the rollout,
        # import its GPU dependencies, or evaluate arbitrary Python calls.
        if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Div):
            left, right = value(node.left), value(node.right)
            if isinstance(left, Path) and isinstance(right, str):
                return left / right
        if isinstance(node, ast.Attribute) and node.attr == "parents":
            owner = value(node.value)
            if isinstance(owner, Path):
                return owner.parents
        if isinstance(node, ast.Call) and not node.keywords:
            if isinstance(node.func, ast.Name) and node.func.id == "Path" and len(node.args) == 1:
                return Path(value(node.args[0]))
            if isinstance(node.func, ast.Attribute) and node.func.attr == "resolve" and not node.args:
                owner = value(node.func.value)
                if isinstance(owner, Path):
                    return owner.resolve()
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "dict":
            result = dict(value(node.args[0])) if node.args else {}
            if len(node.args) > 1 or any(item.arg is None for item in node.keywords):
                raise ValueError("Unsupported official preset expression")
            result.update({item.arg: value(item.value) for item in node.keywords})
            return result
        raise ValueError("Unsupported official preset expression: " + type(node).__name__)

    for node in tree.body:
        if not isinstance(node, ast.Assign) or len(node.targets) != 1:
            continue
        target = node.targets[0]
        if isinstance(target, ast.Name) and target.id in ("PRESETS", "DEFAULT_PRESET"):
            values[target.id] = value(node.value)
        elif isinstance(target, ast.Subscript) and isinstance(target.value, ast.Name) and target.value.id == "PRESETS":
            values["PRESETS"][value(target.slice)] = value(node.value)
        elif any(isinstance(item, ast.Name) and item.id == "PRESETS" for item in ast.walk(target)):
            raise ValueError("Unsupported official preset assignment")
    if not isinstance(values.get("PRESETS"), dict) or not isinstance(values.get("DEFAULT_PRESET"), str):
        raise ValueError("Official RPL preset definitions are unavailable")
    return values["PRESETS"], values["DEFAULT_PRESET"]


def _supported_preset(presets, name):
    """Admit only implementations supported by the native Mission backend."""
    if name not in SUPPORTED_EXECUTION_PRESETS or name not in presets:
        raise ValueError("Mission RPL entry supports simple-ik-frozen-32 only or the official C4 hold120 preset")
    expected = dict(arm_planning="per_target", torso_ik="frozen", chunk_sides="both",
                    base_smoothing=2., chunk_steps=32)
    if name == SUPPORTED_EXECUTION_PRESETS[1]:
        expected.update(left_curobo=True, both_elbow_cap=True, ik_hold_max=120)
    source = presets[name]
    if (set(source) != set(expected)
            or any(source[key] != target or (type(target) is bool and type(source[key]) is not bool)
                   for key, target in expected.items())):
        raise ValueError("Official simple-IK preset has unsupported execution behavior fields or values")
    return dict(source)


def _artifact(reference, root, cache, connection):
    # Import lazily: batch_config itself may use this module when expanding entries.
    from .batch_config import resolve_artifact

    return resolve_artifact(reference, root, cache, connection=connection)


def _checkpoint(policy, override, root, cache, connection, *, content_reference=None):
    policy = _mapping(policy, "policy")
    uri = policy.get("checkpoint")
    if uri is None:
        required = {"oss_prefix", "model", "train_run", "step"}
        if set(policy) != required:
            raise ValueError("policy needs checkpoint or the official OSS checkpoint locator")
        uri = "/".join(str(policy[k]).strip("/") for k in ("oss_prefix", "model", "train_run", "step"))
    if not isinstance(uri, str) or not uri:
        raise ValueError("policy.checkpoint must be a nonempty path or S3 directory URI")
    parsed = urllib.parse.urlparse(uri)
    original = None
    if parsed.scheme in ("", "file"):
        original = Path(urllib.parse.unquote(parsed.path)).expanduser()
        original = (root / original).resolve() if not original.is_absolute() else original.resolve()
    expected = None
    if override is not None:
        mapping = override if isinstance(override, dict) else {"local": str(override)}
        if set(mapping) - {"local", "path", "export_manifest_sha256"}:
            raise ValueError("Unknown checkpoint cache mapping fields")
        raw = mapping.get("local", mapping.get("path"))
        if not isinstance(raw, str) or not raw:
            raise ValueError("checkpoint cache mapping needs a local path")
        path = (root / Path(raw).expanduser()).resolve()
        expected = mapping.get("export_manifest_sha256")
        if original is not None and (original / "export-manifest.json").is_file():
            source_digest = sha256(original / "export-manifest.json")
            if expected is not None and expected != source_digest:
                raise ValueError("Checkpoint cache mapping conflicts with the original checkpoint")
            expected = source_digest
        if expected is None and content_reference is None:
            raise ValueError("A checkpoint cache mapping requires export_manifest_sha256 when its source is unavailable")
    elif original is not None:
        path = original
    else:
        raise ValueError("An OSS checkpoint needs an explicit verified checkpoint_directory cache mapping")
    if content_reference is not None:
        from .oss import pinned_digest

        content_info = content_reference if isinstance(content_reference, dict) else {"uri": str(content_reference)}
        content_uri = content_info.get("uri", content_info.get("local"))
        if content_uri is None or pinned_digest(content_uri, content_info.get("sha256")) is None:
            raise ValueError("model_artifacts requires an explicit SHA256 or a content-addressed URI")
        manifest_path, manifest_ref = _artifact(content_reference, root, cache, connection)
    else:
        manifest_path = path / "export-manifest.json"
        manifest_ref = _reference(manifest_path, uri=uri.rstrip("/") + "/export-manifest.json")
    if expected is not None and expected != manifest_ref["sha256"]:
        raise ValueError("Checkpoint export manifest SHA256 mismatch")
    manifest = _mapping(json.loads(manifest_path.read_text()), "checkpoint export manifest")
    if content_reference is not None:
        if (manifest.get("schema") != "fastsim-rpl-model-content/1"
                or manifest.get("authority") != "deployment_content_receipt"
                or str(manifest.get("checkpoint_uri", "")).rstrip("/") != uri.rstrip("/")):
            raise ValueError("Content receipt must explicitly identify its authority and selected checkpoint URI")
        if expected is not None:
            raise ValueError("A content receipt is not an upstream export_manifest_sha256")
    files = manifest.get("files")
    if not isinstance(files, list) or not files:
        raise ValueError("Checkpoint export manifest needs file hashes")
    entries = {}
    for entry in files:
        relative = Path(entry["path"])
        if relative.is_absolute() or ".." in relative.parts or str(relative) in entries:
            raise ValueError("Unsafe or duplicate checkpoint manifest file")
        target = path / relative
        digest = entry.get("sha256")
        if not isinstance(digest, str) or len(digest) != 64 or not target.is_file():
            raise ValueError("Checkpoint manifest file/hash is missing: " + str(relative))
        if entry.get("size") is not None and target.stat().st_size != entry["size"]:
            raise ValueError("Checkpoint file size mismatch: " + str(relative))
        entries[str(relative)] = entry
    required_files = ("model.safetensors", "train_config.json") if content_reference is not None else (
        "model.safetensors", "train_config.json", "run-manifest.json", "inference.yaml")
    for required in required_files:
        if required not in entries:
            raise ValueError("Checkpoint export manifest is missing " + required)
    # Cache only verified hashes, keyed by source manifest plus file identity.  Do
    # not write RPL's marker into an immutable checkpoint or trust an unrelated one.
    identities = {name: [int((path / name).stat().st_size), (path / name).stat().st_mtime_ns,
                         (path / name).stat().st_ino] for name in entries}
    marker = cache / ("checkpoint-" + hashlib.sha256(str(path).encode()).hexdigest() + ".json")
    previous = json.loads(marker.read_text()) if marker.is_file() else {}
    if previous.get("manifest_sha256") != manifest_ref["sha256"] or previous.get("file_identities") != identities:
        for name, entry in entries.items():
            if sha256(path / name) != entry["sha256"]:
                raise ValueError("Checkpoint file SHA256 mismatch: " + name)
        cache.mkdir(parents=True, exist_ok=True)
        marker.write_text(json.dumps(dict(manifest_sha256=manifest_ref["sha256"], file_identities=identities), sort_keys=True))
    return path, uri, manifest, manifest_ref, entries


def _positive(value, name, *, integer=False):
    if type(value) not in ((int,) if integer else (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(name + " must be a positive " + ("integer" if integer else "number"))
    return value


def _instruction(scene, checkpoint, explicit):
    if explicit is not None:
        if not isinstance(explicit, str) or not explicit.strip():
            raise ValueError("Explicit model instruction must be nonempty text")
        return explicit.strip(), dict(source="explicit_runtime_binding")
    prompt = scene.get("prompt")
    if isinstance(prompt, str) and prompt.strip():
        return prompt.strip(), dict(source="rpl_scene_prompt")
    candidates = set()
    provenance = []
    for relative in ("dataset-meta/meta/tasks.jsonl", "dataset-meta/tasks.jsonl", "meta/tasks.jsonl", "metadata/tasks.jsonl"):
        path = checkpoint / relative
        if path.is_file():
            provenance.append(_reference(path))
            for line in path.read_text().splitlines():
                task = json.loads(line).get("task")
                if isinstance(task, str) and task.strip():
                    candidates.add(task.strip())
    if len(candidates) != 1:
        raise ValueError("Cannot resolve one model instruction; provide a scene prompt or an explicit instruction binding")
    return candidates.pop(), dict(source="checkpoint_task_metadata", files=provenance)


def resolve_rpl_entry(reference, *, repository_root, cache_directory, s3_config=None,
                      checkpoint_directory=None, instruction=None, checkpoint_uri=None):
    """Resolve the standard entry; paths are relative to the chosen RPL checkout.

    ``checkpoint_directory`` can map a published locator to an existing verified
    cache using ``{local: ..., export_manifest_sha256: ...}``.  No checkpoint or
    simulation asset is downloaded here.  The only optional artifact download is
    an explicitly referenced entry/inference YAML through Mission's OSS reader.
    """
    root, cache = Path(repository_root).expanduser().resolve(), Path(cache_directory).expanduser().resolve()
    entry_path, entry_ref = _artifact(reference, root, cache, s3_config)
    entry = _document(entry_path)
    official, hybrid, hybrid_execution, presets, default_preset, semantics = _official(root)
    # Some model publishers supply a raw training checkpoint rather than RPL's
    # export format. Its explicitly hashed content receipt is an admission
    # extension, never an invented official export-manifest or action contract.
    official.validate({key: value for key, value in entry.items() if key != "model_artifacts"})
    if entry.get("openloop"):
        raise ValueError("Open-loop dataset probes are not part of live Mission inference")
    runtime = official.runtime_values(entry, root)
    # Official suite priority: top execution, defaults, then each case.  One SDK
    # service needs one behavior contract; reject heterogeneous cases explicitly.
    suite = official.compile_suite({key: value for key, value in entry.items() if key != "model_artifacts"}, root, runtime)
    cases = list(official.case_configs(suite).values())
    selected = cases[0]
    keys = set(official.EXECUTION_KEYS) | {"inference_config", "inference_config_sha256", "seed", "normalization_dataset_repo_id"}
    for case in cases:
        if any(case.get(key, 42 if key == "seed" else None) != selected.get(key, 42 if key == "seed" else None) for key in keys):
            raise ValueError("RPL cases contain different model execution contracts; use one homogeneous entry per model service")
        if (case.get("diagnostic_reference") is not None or case.get("openloop_probe")
                or case.get("sim_pythonpath") or case.get("grasp_targets")
                or case.get("source_start_frame", 0) != 0 or case.get("source_end_frame_exclusive") is not None
                or case.get("post_grasp_seconds") is not None):
            raise ValueError("RPL diagnostic/replay/runtime-overlay cases are not supported by live Mission inference")
    explicit_checkpoint_locator = checkpoint_uri
    selected_policy = dict(entry.get("policy", {}))
    published_checkpoint_locator = selected_policy.get("checkpoint")
    if checkpoint_uri is not None:
        # Like RPL's --checkpoint, this explicit selection relocates the model
        # artifact. It cannot replace the verified cache/content hash contract.
        if not isinstance(checkpoint_uri, str) or not checkpoint_uri.strip():
            raise ValueError("checkpoint_uri must be a nonempty model directory locator")
        selected_policy = dict(model=selected_policy.get("model", "pi05"), checkpoint=checkpoint_uri)
    checkpoint, checkpoint_uri, exported, export_ref, files = _checkpoint(
        selected_policy, checkpoint_directory, root, cache, s3_config,
        content_reference=entry.get("model_artifacts"))
    raw_content = entry.get("model_artifacts") is not None
    model = exported.get("model")
    if model != "pi05" or entry.get("policy", {}).get("model", model) != model:
        raise ValueError("Mission RPL entry currently supports matching PI0.5 checkpoints only")
    packaged = checkpoint / "inference.yaml"
    if raw_content:
        if not selected.get("inference_config") or not selected.get("inference_config_sha256"):
            raise ValueError("A raw checkpoint requires an explicit hashed RPL inference_config reference")
        chosen_path, chosen_ref = _artifact(dict(uri=selected["inference_config"],
            sha256=selected["inference_config_sha256"]), root, cache, s3_config)
        baseline = _document(chosen_path)
    else:
        baseline = _document(packaged)
        chosen_path, chosen_ref = packaged, _reference(packaged, uri=checkpoint_uri.rstrip("/") + "/inference.yaml")
    if selected.get("inference_config"):
        expected = selected.get("inference_config_sha256")
        if not isinstance(expected, str):
            raise ValueError("An RPL inference_config override requires inference_config_sha256")
        chosen_path, chosen_ref = _artifact(dict(uri=selected["inference_config"], sha256=expected), root, cache, s3_config)
    candidate = _document(chosen_path)
    published_robot = {}
    published_configuration = {}
    for origin, document in (("checkpoint", baseline), ("selected_inference", candidate)):
        if "production_configuration_verified" in document:
            flag = document["production_configuration_verified"]
            if type(flag) is not bool:
                raise ValueError("production_configuration_verified must be a boolean")
            published_configuration[origin] = flag
        if "robot_sha256" in document:
            declared = _mapping(document["robot_sha256"], "robot_sha256")
            for name, value in declared.items():
                if not isinstance(name, str) or not name or not isinstance(value, str) or re.fullmatch(r"[0-9a-fA-F]{64}", value) is None:
                    raise ValueError("robot_sha256 must map resource names to 64-digit SHA256 hashes")
                if name in published_robot and published_robot[name] != value.lower():
                    raise ValueError("Selected inference robot SHA256 conflicts with the checkpoint: " + name)
                published_robot[name] = value.lower()
    if baseline.get("action_profile") != candidate.get("action_profile") or hybrid.validate_manifest(baseline) != hybrid.validate_manifest(candidate):
        raise ValueError("Selected inference configuration changes checkpoint action semantics")
    profile = candidate.get("action_profile")
    if profile not in (PROFILE, MEASURED_PROFILE):
        raise ValueError("Mission RPL entry supports the official rc_v3 and rc_v3_1 hybrid profiles")
    arm_reference = "measured" if profile == MEASURED_PROFILE else "desired"
    unknown = set(candidate) - _INFERENCE_KEYS
    if unknown:
        raise ValueError("Unsupported inference behavior fields: " + ", ".join(sorted(unknown)))
    effective = dict(candidate)
    if published_configuration and "production_configuration_verified" not in effective:
        effective["production_configuration_verified"] = published_configuration["checkpoint"]
    if published_robot:
        effective["robot_sha256"] = dict(published_robot)
    effective.update({key: selected[key] for key in official.EXECUTION_KEYS if key in selected})
    preset = effective.get("execution_preset", default_preset)
    preset_settings = _supported_preset(presets, preset)
    if preset == SUPPORTED_EXECUTION_PRESETS[1]:
        semantics.update({name: _reference(root / relative) for name, relative in _C4_RUNTIME_SOURCES.items()})
    # This is the official chunked wrapper order: preset defaults replace the
    # raw YAML chunk_steps; the rpl-infer schema has no --chunk-steps override.
    effective.update(preset_settings)
    effective["execution_preset"] = preset
    effective.update(hybrid_execution.resolve_execution(effective))
    for key, expected in {"schema_version": 1, "state_dim": 23, "action_dim": 24, "source_hz": 30, "physics_hz": 60,
                          "mode_threshold": 0.0, "gripper_threshold": 0.0,
                          "reset_desired_on_chunk": False, "gate_arm_base_actions": False,
                          "hold_base_motion": True,
                          "arm_reference": arm_reference, "latch_left_state": "none"}.items():
        if effective.get(key) != expected or (type(expected) is bool and type(effective.get(key)) is not bool):
            raise ValueError("Unsupported live RPL execution field: " + key)
    if type(effective.get("hold_left")) is not bool:
        raise ValueError("RPL hold_left must be a boolean")
    if effective.get("mode_values") != [-1, 1] or effective.get("arm_integral_enabled", False) is not False:
        raise ValueError("Unsupported binary mode/integral execution contract")
    if effective.get("rendering_visibility_policy") != "camera-primary-ray-partition-post2":
        raise ValueError("Mission's validated G2 runtime requires camera-primary-ray-partition-post2 visibility")
    hybrid.GripperRamp(0.0, effective.get("gripper_speed"))
    for key in ("arm_deadband_mm", "arm_deadband_deg"):
        value = effective.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
            raise ValueError("Invalid RPL arm deadband: " + key)
    train = _mapping(json.loads((checkpoint / "train_config.json").read_text()), "train config")
    policy = _mapping(train.get("policy"), "train policy")
    if raw_content:
        training_datasets = train.get("dataset_mixture", {}).get("datasets", [])
        modes = {row.get("control_mode") for row in training_datasets}
        if modes != {profile}:
            raise ValueError("Raw checkpoint dataset action profile conflicts with its inference reference")
        settings = dict(action_profile=profile, horizon=policy.get("chunk_size"))
    else:
        run_manifest = _mapping(json.loads((checkpoint / "run-manifest.json").read_text()), "run manifest")
        settings = _mapping(run_manifest.get("settings"), "run settings")
    if settings.get("action_profile") != profile or policy.get("type") != model:
        raise ValueError("Checkpoint run/train model action contract conflicts with inference YAML")
    horizon = _positive(settings.get("horizon"), "checkpoint horizon", integer=True)
    if (policy.get("chunk_size") != horizon or train.get("action_chunk", horizon) != horizon
            or policy.get("n_action_steps", horizon) != horizon):
        raise ValueError("Checkpoint policy/run action horizons conflict")
    rows = _positive(effective.get("chunk_steps"), "effective executed rows", integer=True)
    if rows > horizon:
        raise ValueError("Effective execution prefix exceeds model horizon")
    datasets = train.get("dataset_mixture", {}).get("datasets")
    if not isinstance(datasets, list) or not datasets:
        raise ValueError("Checkpoint normalization dataset contract is unavailable")
    dataset_id = selected.get("normalization_dataset_repo_id")
    matching = [item for item in datasets if dataset_id is None or item.get("repo_id") == dataset_id]
    if len(matching) != 1:
        raise ValueError("Checkpoint needs one unambiguous normalization_dataset_repo_id")
    dataset = matching[0]
    if dataset.get("control_mode") != profile:
        raise ValueError("Checkpoint normalization control mode conflicts with the action contract")
    seed = selected.get("seed", 42)
    if type(seed) is not int or not 0 <= seed < 2**32:
        raise ValueError("RPL inference seed must be a uint32")
    scene_ref, scene = None, {}
    if candidate.get("scene"):
        name = Path(candidate["scene"])
        scene_path = name if name.is_absolute() else root / (name if name.suffix else Path("configs/scenes") / (str(name) + ".yaml"))
        if scene_path.is_file():
            scene, scene_ref = _document(scene_path), _reference(scene_path)
        elif "scene-config.yaml" in files:
            published_scene = _document(checkpoint / "scene-config.yaml")
            if published_scene.get("name") != candidate["scene"]:
                raise ValueError("Checkpoint scene-config name conflicts with inference scene")
            scene = published_scene
            scene_ref = _reference(checkpoint / "scene-config.yaml", uri=checkpoint_uri.rstrip("/") + "/scene-config.yaml")
    receipt_instruction = exported.get("instruction") if raw_content else None
    if instruction is not None and receipt_instruction is not None and instruction != receipt_instruction:
        raise ValueError("Explicit instruction conflicts with the selected model content receipt")
    prompt, instruction_ref = _instruction(scene, checkpoint, instruction or receipt_instruction)
    if receipt_instruction is not None:
        instruction_ref = dict(source="model_content_receipt", receipt=export_ref,
                               published_evidence=exported.get("instruction_evidence"))
    if profile == MEASURED_PROFILE:
        if effective.get("desired_reanchor_enabled", False) is not False:
            raise ValueError("Measured-reference rc_v3 must not enable desired reanchoring")
        effective["desired_reanchor_enabled"] = False
    urdf = None
    if scene.get("kinematics"):
        path = (root / Path(scene["kinematics"]).expanduser()).resolve()
        urdf = dict(path=str(path), source="rpl_scene_kinematics", sha256=sha256(path) if path.is_file() else None)
    if published_robot.get("urdf"):
        expected_urdf = published_robot["urdf"]
        if urdf is not None and urdf["sha256"] is not None and urdf["sha256"] != expected_urdf:
            raise ValueError("RPL scene URDF SHA256 conflicts with the checkpoint robot declaration")
        urdf = dict(urdf or {"path": None, "source": "checkpoint_robot_declaration"},
                    sha256=expected_urdf, expected_sha256=expected_urdf)
    effective["arm_integral_enabled"] = False
    result = dict(
        schema=SCHEMA, model=model, repository_root=str(root), instruction=prompt, seed=seed,
        normalization_dataset_repo_id=dataset["repo_id"],
        checkpoint=dict(path=str(checkpoint), uri=checkpoint_uri,
                        **(dict(files=list(files.values()), content_receipt=export_ref,
                               authority="deployment_content_receipt") if raw_content
                           else dict(export_manifest_sha256=export_ref["sha256"])),
                        model_sha256=files["model.safetensors"]["sha256"], step=exported.get("step"), source_run=exported.get("source_run")),
        effective_execution=effective,
        timing=dict(predicted_rows=horizon, executed_rows=rows, ticks_per_row=2, physics_hz=effective["physics_hz"], source_hz=effective["source_hz"]),
        resources=dict(urdf=urdf, ik_config_directory=None), runtime=runtime,
        cases=[{key: case[key] for key in ("name", "label", "sample", "frames", "seed", "evaluation_scope") if key in case} for case in cases],
        provenance=dict(entry=dict(entry_ref, name=entry["name"]), inference=chosen_ref,
                        checkpoint_inference=None if raw_content else _reference(packaged),
                        checkpoint_export_manifest=None if raw_content else export_ref,
                        checkpoint_content_receipt=export_ref if raw_content else None,
                        train_config=_reference(checkpoint / "train_config.json"),
                        run_manifest=None if raw_content else _reference(checkpoint / "run-manifest.json"),
                        scene=scene_ref, instruction=instruction_ref, official_semantics=semantics,
                        published_production_configuration_verified=published_configuration,
                        published_robot_sha256=published_robot,
                        usd_sha256_scope="publication provenance only; no scene substitution or asset preparation",
                        execution_priority=["selected inference YAML", "entry execution", "entry defaults", "case fields", "official execution preset"],
                        checkpoint_files_sha256_verified=True, simulation_assets_prepared=False,
                        published_checkpoint_locator=published_checkpoint_locator,
                        explicit_checkpoint_locator=explicit_checkpoint_locator,
                        reference_frames_are_not_a_mission_score=True,
                        case_fields_not_used_for_mission_control={
                            "frames": "RPL reproduction reference budget; Mission source episodes own their duration and 300s maximum",
                            "gt_state": "RPL reference metadata; never used as simulated state or Mission scoring evidence",
                            "gt_times": "RPL reference metadata; never used as Mission scoring evidence",
                            "sample": "RPL case provenance; the batch source Run YAML selects the physical simulation state",
                        }),
    )
    json.dumps(result, allow_nan=False)
    return result
