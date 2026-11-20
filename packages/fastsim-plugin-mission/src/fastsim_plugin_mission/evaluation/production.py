"""Derive a model-controlled run from an immutable production task document."""
from __future__ import annotations

import copy
import hashlib
import json
from pathlib import Path

import yaml


def source_plugin_exclusions(source, configuration):
    """Explicitly omit production-only observers from a derived model Run."""
    if "source_plugin_excludes" not in configuration:
        return None
    names = configuration["source_plugin_excludes"]
    if (not isinstance(names, list) or any(not isinstance(n, str) or not n.strip() for n in names)
            or len(names) != len(set(names))):
        raise ValueError("source_plugin_excludes must be a list of distinct nonempty source plugin instance names")
    effects = configuration.get("environment_plugins", {})
    if not isinstance(effects, dict):
        raise ValueError("environment_plugins must be a mapping")
    forbidden = {"model", "record", "mission_evaluation", "recorded_mission_evaluation"} | set(effects)
    if set(names) & forbidden:
        raise ValueError("source_plugin_excludes cannot exclude injected model, Record, evaluation or environment plugins")
    excluded = []
    for name in names:
        original = source.get("plugins", {}).get(name)
        if original is not None:
            data = json.dumps(original, sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode()
            excluded.append(dict(instance=name, use=original.get("use") if isinstance(original, dict) else None,
                                 sha256=hashlib.sha256(data).hexdigest(),
                                 hash_scope="canonical_json_of_original_source_plugin_definition"))
    return dict(schema="mission-source-plugin-exclusions/1", requested_instances=list(names), excluded=excluded)


def bind_environment_outputs(run, *, episode_id, output_directory, config_base, cache_directory):
    """Scope the button/fluid journal to one batch episode without editing its input.

    The configured directory remains the output root. A deterministic batch,
    episode and plugin suffix keeps independent Runs from sharing an event file,
    including repeated source YAMLs and batches that reuse sample identifiers.
    """
    from .artifacts import atomic_bytes, sha256

    run = Path(run)
    if not isinstance(episode_id, str) or not episode_id:
        raise ValueError("Environment output binding requires a nonempty episode id")
    document = yaml.safe_load(run.read_text())
    batch = Path(output_directory).resolve()
    batch_key = hashlib.sha256(str(batch).encode()).hexdigest()[:24]
    episode_key = hashlib.sha256(episode_id.encode()).hexdigest()[:24]
    outputs = []
    for name, plugin in document.get("plugins", {}).items():
        selector = plugin.get("use") if isinstance(plugin, dict) else None
        if not isinstance(selector, str) or selector.split("@", 1)[0] != "plugin://fastsim/button-fluid-environment":
            continue
        if not isinstance(plugin.get("config"), dict):
            raise ValueError("Button/fluid environment configuration must be a mapping")
        configured = plugin["config"].get("output_directory")
        if not isinstance(configured, str) or not configured.strip() or "://" in configured:
            raise ValueError("Button/fluid output_directory must be a nonempty local directory")
        root = Path(configured).expanduser()
        root = (Path(config_base) / root).resolve() if not root.is_absolute() else root.resolve()
        plugin_key = hashlib.sha256(name.encode()).hexdigest()[:16]
        target = root / ("batch-" + batch_key) / ("episode-" + episode_key) / ("effect-" + plugin_key)
        plugin["config"]["output_directory"] = str(target)
        outputs.append(dict(instance=name, configured_output_directory=configured,
                            resolved_output_root=str(root), output_directory=str(target)))
    if not outputs:
        return run, None
    target = Path(cache_directory) / "environment" / (
        sha256(run) + "-" + batch_key + "-" + episode_key + ".yaml")
    target.parent.mkdir(parents=True, exist_ok=True)
    atomic_bytes(target, yaml.safe_dump(document, sort_keys=False, allow_unicode=True).encode())
    return target, dict(schema="mission-environment-output-bindings/1", episode_id=episode_id,
                        batch_output_directory=str(batch), plugins=outputs)


def model_run(source, configuration, output):
    model = configuration.get("model_plugin")
    if not isinstance(model, dict) or not str(model.get("use", "")).startswith("plugin://fastsim/model"):
        raise ValueError("Direct production YAML requires a model_plugin configuration")
    runtime = copy.deepcopy(source)
    if runtime.get("schema") != "fastsim/2":
        raise ValueError("Production input must use fastsim/2")
    if not runtime.get("scenario", {}).get("behavior", {}).get("task"):
        from .flip_box import source_identity as flip_identity
        from .fruit import source_identity as fruit_identity

        # These named tasks compile their physical targets directly from the
        # authored scene. An already model-ready source need not retain an
        # expert controller graph that is neither executed nor used to score.
        # Generic semantic tasks still need that graph to define their goals.
        if fruit_identity(source) is None and flip_identity(source) is None:
            raise ValueError("Production input has no authored task graph")
        if not runtime.get("scenario", {}).get("scene", {}).get("objects"):
            raise ValueError("Named physical evaluation source requires authored scene objects")
    # The immutable source is compiled separately into evaluation targets. A
    # learned policy must not execute or require the expert's task/solver graph.
    runtime["scenario"]["behavior"] = {}
    runtime["scenario"].pop("evaluation", None)
    runtime.pop("evaluation", None)
    plugins = runtime.setdefault("plugins", {})
    exclusions = source_plugin_exclusions(source, configuration)
    for name in exclusions["requested_instances"] if exclusions is not None else ():
        plugins.pop(name, None)
    for name in ("mission", "replay", "teleop", "model", "mission_evaluation", "recorded_mission_evaluation"):
        plugins.pop(name, None)
    plugins["model"] = copy.deepcopy(model)
    # Environment mechanisms (for example a real button activating a manual
    # coffee emitter) have their own native plugin and service grants. The
    # read-only scoring observer never operates the scene or the robot.
    effects = configuration.get("environment_plugins", {})
    if not isinstance(effects, dict):
        raise ValueError("environment_plugins must map names to native plugin configurations")
    reserved = {"model", "mission", "mission_evaluation", "recorded_mission_evaluation", "record", "replay", "teleop"}
    for name, effect in effects.items():
        if name in reserved or name in plugins:
            raise ValueError("Environment plugin conflicts with an existing controller/observer: " + str(name))
        if not isinstance(effect, dict) or not str(effect.get("use", "")).startswith("plugin://"):
            raise ValueError("Environment effects must select a native plugin component")
        plugins[name] = copy.deepcopy(effect)
    plugins.setdefault("record", {"use": "plugin://fastsim/record"})
    if configuration.get("record_plugin") is not None:
        record = configuration["record_plugin"]
        if not isinstance(record, dict) or not str(record.get("use", "")).startswith("plugin://fastsim/record"):
            raise ValueError("record_plugin must select the existing Record component")
        plugins["record"] = copy.deepcopy(record)
    runtime.setdefault("control", {})["precedence"] = ["model"]
    overrides = configuration.get("runtime_overrides", {})
    if not isinstance(overrides, dict):
        raise ValueError("runtime_overrides must be a mapping")
    runtime.setdefault("runtime", {}).update(copy.deepcopy(overrides))
    definitions = configuration.get("sensor_definitions", {})
    if not isinstance(definitions, dict):
        raise ValueError("sensor_definitions must map sensor aliases to authored sensor definitions")
    sensors = runtime["scenario"].setdefault("scene", {}).setdefault("sensors", {}) if definitions else {}
    for name, definition in definitions.items():
        if name in sensors and sensors[name] != definition:
            raise ValueError("Model sensor definition conflicts with the production sensor: " + name)
        sensors[name] = copy.deepcopy(definition)
    # Keep native asset references unchanged. FastSim owns asset binding and
    # resource availability checks for the selected project/library.
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(yaml.safe_dump(runtime, sort_keys=False, allow_unicode=True))
    return output
