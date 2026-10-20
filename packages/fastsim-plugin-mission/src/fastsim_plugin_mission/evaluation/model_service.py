"""Configurable inference callable for the unmodified ``fastsim-model serve`` CLI.

This module serves a model backend; it does not create a simulator or score it.
The model owner supplies a backend factory and its input/action configuration.
"""

from __future__ import annotations

import importlib
import os
from pathlib import Path

import yaml

_backend = None


def _load_backend():
    global _backend
    if _backend is not None:
        return _backend
    filename = os.environ.get("FASTSIM_EVALUATION_MODEL_CONFIG")
    if not filename:
        raise ValueError("Set FASTSIM_EVALUATION_MODEL_CONFIG to the model service YAML")
    path = Path(filename).expanduser().resolve()
    config = yaml.safe_load(path.read_text())
    if not isinstance(config, dict) or config.get("schema") != "fastsim-evaluation-model-service/1":
        raise ValueError("Expected fastsim-evaluation-model-service/1")
    selector = config.get("backend")
    if not isinstance(selector, str) or selector.count(":") != 1:
        raise ValueError("backend must select an installed module:factory")
    module, name = selector.split(":")
    factory = getattr(importlib.import_module(module), name)
    _backend = factory(dict(config.get("config", {})), base=path.parent)
    if not callable(getattr(_backend, "infer", None)) or not callable(getattr(_backend, "reset", None)):
        _backend = None
        raise TypeError("Model backend must provide infer(observation) and reset()")
    return _backend


def infer(observation):
    """Return SDK Actions/ActionBatch from the configured real model backend."""
    return _load_backend().infer(observation)


def reset():
    """Clear model history without constructing a backend before its first input."""
    if _backend is not None:
        _backend.reset()
