from __future__ import annotations

from collections.abc import Mapping

import pytest
from fastsim.plan import FrozenDict, thaw
from fastsim.plugins import PLUGIN_API_VERSION, PluginBinding

from conftest import MANIFEST_SHA256
from fastsim_control_source_conformance import (
    InstalledControlSourceSpec,
    __version__,
    make_control_source_binding,
)


def _spec(**overrides: str) -> InstalledControlSourceSpec:
    values = {
        "plugin_id": "plugin://fixture/control-source",
        "plugin_version": "1.0.0",
        "distribution": "fastsim-conformance-fixture",
        "distribution_version": "1.0.0",
        "entry_point": "fixture.control-source",
        "entry_point_value": "fixture_control_source:plugin_factory",
        "api_version": PLUGIN_API_VERSION,
    }
    values.update(overrides)
    return InstalledControlSourceSpec(**values)


def test_public_version_and_locked_provenance() -> None:
    spec = _spec()

    assert __version__ == "0.1.7"
    assert spec.provenance.distribution == "fastsim-conformance-fixture"
    assert spec.provenance.distribution_version == "1.0.0"
    assert spec.provenance.entry_point == "fixture.control-source"
    assert spec.provenance.entry_point_value == "fixture_control_source:plugin_factory"
    assert spec.provenance.api_version == PLUGIN_API_VERSION


@pytest.mark.parametrize(
    ("field", "value"),
    (
        ("plugin_id", "fixture/control-source"),
        ("plugin_version", ""),
        ("distribution", "not a distribution"),
        ("distribution_version", "bad version!"),
        ("entry_point", "not an entry point"),
        ("entry_point_value", "missing_attribute"),
        ("api_version", "fastsim-plugin-runtime/999"),
    ),
)
def test_spec_rejects_invalid_public_identity(field: str, value: str) -> None:
    with pytest.raises(ValueError, match="invalid installed control-source spec"):
        _spec(**{field: value})


def test_binding_is_canonical_deeply_immutable_and_detached() -> None:
    mutable_config: dict[str, object] = {"enabled": True, "nested": {"rate_hz": 20}}
    binding = make_control_source_binding(
        _spec(),
        manifest_sha256=MANIFEST_SHA256,
        instance="policy",
        variant="isaaclab",
        requirements={"services": ["control", "control.targets"]},
        bindings={"actor": "robot"},
        access={"mode": "all"},
        session={"lease": {"timeout_s": 5.0}},
        config=mutable_config,
    )
    mutable_config["enabled"] = False
    nested = mutable_config["nested"]
    assert isinstance(nested, dict)
    nested["rate_hz"] = 1

    assert type(binding) is PluginBinding
    assert type(binding.component) is FrozenDict
    assert type(binding.config) is FrozenDict
    assert binding.role == "control_producer"
    assert binding.plugin_id == "plugin://fixture/control-source"
    assert binding.plugin_version == "1.0.0"
    assert binding.variant == "isaaclab"
    assert thaw(binding.config) == {"enabled": True, "nested": {"rate_hz": 20}}


@pytest.mark.parametrize("digest", ("", "0" * 63, "A" * 64, "not-a-digest"))
def test_binding_rejects_noncanonical_manifest_digest(digest: str) -> None:
    with pytest.raises(ValueError, match="manifest_sha256"):
        make_control_source_binding(_spec(), manifest_sha256=digest)


def test_binding_rejects_non_spec_objects() -> None:
    value: Mapping[str, str] = {"plugin_id": "plugin://fixture/control-source"}
    with pytest.raises(TypeError, match="InstalledControlSourceSpec"):
        make_control_source_binding(value, manifest_sha256=MANIFEST_SHA256)  # type: ignore[arg-type]
