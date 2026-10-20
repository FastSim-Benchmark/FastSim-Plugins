"""Derive a model-controlled run from an immutable production task document."""
from __future__ import annotations

import copy
from pathlib import Path

import yaml


def model_run(source, configuration, output):
    model = configuration.get("model_plugin")
    if not isinstance(model, dict) or not str(model.get("use", "")).startswith("plugin://fastsim/model"):
        raise ValueError("Direct production YAML requires a model_plugin configuration")
    runtime = copy.deepcopy(source)
    if runtime.get("schema") != "fastsim/2":
        raise ValueError("Production input must use fastsim/2")
    if not runtime.get("scenario", {}).get("behavior", {}).get("task"):
        raise ValueError("Production input has no authored task graph")
    # The immutable source is compiled separately into evaluation targets. A
    # learned policy must not execute or require the expert's task/solver graph.
    runtime["scenario"]["behavior"] = {}
    runtime["scenario"].pop("evaluation", None)
    plugins = runtime.setdefault("plugins", {})
    for name in ("mission", "replay", "teleop", "model", "mission_evaluation"):
        plugins.pop(name, None)
    plugins["model"] = copy.deepcopy(model)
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
