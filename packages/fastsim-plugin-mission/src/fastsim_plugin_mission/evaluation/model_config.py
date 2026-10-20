"""Resolve portable model selectors through the project's public Registry.

Older Core/Model combinations accept only expanded locks at runtime while their
model manifest does not declare automatic config-component expansion.
"""

from copy import deepcopy

from .artifacts import plain


def resolve_model_selectors(configuration, context):
    cfg = deepcopy(configuration)
    for binding in cfg.get("plugins", {}).values():
        if binding.get("use", "").split("@")[0] not in {"plugin://fastsim/model", "plugin://fastsim/model-paused"}:
            continue
        host = context.registry.resolve(binding["use"], cfg["backend"])
        declaration = plain(host.manifest.semantics).get("plugin", {}).get("configuration", {})
        automatic = set(declaration.get("components", []))
        private = binding.get("config", {})
        for field, prefix, api in (
            ("policy", "model-adapter://", "fastsim-model-adapter/1"),
            ("transport", "model-transport://", "fastsim-model-transport/1"),
        ):
            selector = private.get(field)
            if not isinstance(selector, dict) or "use" not in selector:
                continue
            # New Host manifests delegate these authoring selectors to Core's
            # generic config-component compiler. A pre-expanded lock is not
            # valid authoring input and would be rejected on the next compile.
            if field in automatic:
                continue
            if set(selector) - {"use", "config"} or not selector["use"].startswith(prefix):
                raise ValueError("Invalid portable model selector: " + field)
            selection = context.registry.resolve(selector["use"], cfg["backend"])
            manifest = selection.manifest
            semantics = plain(manifest.semantics).get("config_component", {})
            runtime = semantics.get("runtime", {})
            if manifest.kind != "config_component" or semantics.get("api_version") != api:
                raise ValueError("Selected model component has an incompatible API")
            private[field] = dict(
                schema="fastsim-config-component-lock/1",
                identity=manifest.identity,
                version=str(manifest.version),
                variant=selection.variant_name,
                manifest_sha256=manifest.digest,
                api_version=semantics["api_version"],
                capability_digest=semantics["capability_digest"],
                **runtime,
                config=deepcopy(selector.get("config", {})),
            )
    return cfg
