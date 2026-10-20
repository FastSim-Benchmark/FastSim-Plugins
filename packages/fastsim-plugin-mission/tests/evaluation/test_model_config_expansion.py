"""The selected Host owns whether Core or the legacy adapter expands selectors."""
from copy import deepcopy
from types import SimpleNamespace

from fastsim_plugin_mission.evaluation.model_config import resolve_model_selectors


def context(*, automatic):
    calls = []

    def resolve(selector, backend):
        calls.append(selector)
        assert backend == "isaaclab"
        if selector.startswith("plugin://"):
            plugin = {"configuration": {"components": automatic}} if automatic else {}
            return SimpleNamespace(manifest=SimpleNamespace(semantics={"plugin": plugin}))
        identity, version = selector.split("@")
        api = "fastsim-model-adapter/1" if identity.startswith("model-adapter:") else "fastsim-model-transport/1"
        manifest = SimpleNamespace(kind="config_component", identity=identity, version=version, digest="a" * 64,
                                   semantics={"config_component": {
                                       "api_version": api, "capability_digest": "sha256:" + "b" * 64,
                                       "runtime": {"distribution": "test-component", "distribution_version": "1.0.0"},
                                   }})
        return SimpleNamespace(manifest=manifest, variant_name="*")

    return SimpleNamespace(registry=SimpleNamespace(resolve=resolve)), calls


def configuration():
    return {"backend": "isaaclab", "plugins": {"model": {
        "use": "plugin://fastsim/model-paused@0.1.0", "config": {
            "policy": {"use": "model-adapter://example/policy@1.0.0", "config": {"instruction": "test"}},
            "transport": {"use": "model-transport://example/service@1.0.0", "config": {"endpoint": "http://localhost"}},
        }}}}


def test_core_declared_components_remain_authoring_selectors_and_input_is_immutable():
    source = configuration()
    original = deepcopy(source)
    project, calls = context(automatic=["policy", "transport"])
    output = resolve_model_selectors(source, project)
    assert output == original == source
    assert output is not source
    assert calls == ["plugin://fastsim/model-paused@0.1.0"]
    assert "schema" not in output["plugins"]["model"]["config"]["policy"]


def test_legacy_host_without_core_composition_keeps_expanded_lock_compatibility():
    source = configuration()
    source["plugins"]["model"]["use"] = "plugin://fastsim/model@0.2.11"
    project, calls = context(automatic=[])
    output = resolve_model_selectors(source, project)
    for name in ("policy", "transport"):
        assert output["plugins"]["model"]["config"][name]["schema"] == "fastsim-config-component-lock/1"
        assert "use" not in output["plugins"]["model"]["config"][name]
        assert "use" in source["plugins"]["model"]["config"][name]
    assert len(calls) == 3


def test_partial_declaration_only_expands_undeclared_fields():
    project, calls = context(automatic=["policy"])
    output = resolve_model_selectors(configuration(), project)
    private = output["plugins"]["model"]["config"]
    assert "use" in private["policy"] and "use" not in private["transport"]
    assert calls == ["plugin://fastsim/model-paused@0.1.0", "model-transport://example/service@1.0.0"]
