"""Private launch credentials; only opaque environment names enter a Run plan."""
from __future__ import annotations

import os
import uuid
from dataclasses import replace
from .contract import LaunchMaterial


class ModelCredentials:
    def __init__(self, values):
        self._values = {}
        self.bindings = {}
        try:
            for plugin, secret in values.items():
                name = "FASTSIM_MODEL_LAUNCH_" + uuid.uuid4().hex.upper()
                value = secret.get_secret_value()
                self._values[name] = value
                os.environ[name] = value
                self.bindings[plugin] = name
        except BaseException:
            self.close()
            raise

    def close(self):
        for name, value in self._values.items():
            if os.environ.get(name) == value:
                os.environ.pop(name, None)
        self._values.clear()

    def redact(self, text):
        for value in self._values.values():
            text = text.replace(value, "<redacted>")
        return text


def bind_model_credentials(material: LaunchMaterial, values) -> LaunchMaterial:
    if not values:
        return material
    credentials = ModelCredentials(values)
    bindings = {name: dict(binding) for name, binding in material.model_services.items()}
    for name, env_name in credentials.bindings.items():
        bindings[name]["token_env"] = env_name
    return replace(material, model_services=bindings, model_credentials=credentials)
