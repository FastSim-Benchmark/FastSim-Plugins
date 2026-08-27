from __future__ import annotations

import asyncio
import hashlib
from dataclasses import replace
from importlib import metadata
from pathlib import Path

import pytest
from fastsim.assets import ResourceResolver
from fastsim.config import ComponentRegistry
from fastsim.plan import thaw
from fastsim.plugins import (
    PLUGIN_API_VERSION,
    PluginConformanceCheck,
    PluginConformanceError,
    PluginConformanceSource,
    PluginConformanceStatus,
    PluginFactoryDescriptor,
)

from conftest import CATALOG_FIXTURE, MANIFEST_SHA256
from fastsim_control_source_conformance import (
    InstalledControlSourceSpec,
    make_control_source_binding,
    run_installed_control_source_conformance,
)


def _spec(**overrides: str) -> InstalledControlSourceSpec:
    values = {
        "plugin_id": "plugin://fixture/control-source",
        "plugin_version": "1.0.0",
        "distribution": "fastsim-conformance-fixture",
        "distribution_version": "1.0.0",
        "entry_point": "fixture.control-source",
        "entry_point_value": "fixture_control_source:plugin_factory",
    }
    values.update(overrides)
    return InstalledControlSourceSpec(**values)


def _result(report: object, check: PluginConformanceCheck):
    return next(item for item in report.results if item.check is check)  # type: ignore[attr-defined,no-any-return]


def test_registry_index_manifest_entry_point_and_descriptor_are_one_release(
    installed_control_source: Path,
    tmp_path: Path,
) -> None:
    manifest_path = CATALOG_FIXTURE / "control-source.yaml"
    assert hashlib.sha256(manifest_path.read_bytes()).hexdigest() == MANIFEST_SHA256
    assert MANIFEST_SHA256 in (CATALOG_FIXTURE / "index.yaml").read_text(encoding="utf-8")

    registry = ComponentRegistry()
    registry.load_index(
        CATALOG_FIXTURE / "index.yaml",
        resolver=ResourceResolver(trusted_roots=[CATALOG_FIXTURE], cache_dir=tmp_path / "cache"),
        provider="fastsim-conformance-fixture",
    )
    selection = registry.resolve("plugin://fixture/control-source", "isaaclab")
    runtime = thaw(selection.manifest.semantics)["plugin"]["runtime"]

    matches = tuple(
        entry_point
        for entry_point in metadata.entry_points(group="fastsim.plugins")
        if entry_point.name == runtime["entry_point"]
        and entry_point.value == runtime["value"]
        and entry_point.dist.name == runtime["distribution"]
        and entry_point.dist.version == runtime["distribution_version"]
    )
    assert len(matches) == 1
    published = matches[0].load()
    factory = published()
    descriptor = factory.descriptor

    assert type(descriptor) is PluginFactoryDescriptor
    assert descriptor.plugin_id == selection.manifest.identity
    assert descriptor.plugin_version == str(selection.manifest.version)
    assert descriptor.api_version == runtime["api_version"] == PLUGIN_API_VERSION


def test_exact_installed_distribution_passes_core_conformance(installed_control_source: Path) -> None:
    spec = _spec()
    binding = make_control_source_binding(
        spec,
        manifest_sha256=MANIFEST_SHA256,
        bindings={"actor": "robot"},
        config={"enabled": True},
    )

    report = run_installed_control_source_conformance(spec, binding=binding)

    assert report.passed
    assert report.source is PluginConformanceSource.DISTRIBUTION
    assert report.provenance == spec.provenance
    assert all(result.status is PluginConformanceStatus.PASS for result in report.results)
    assert report.to_dict()["passed"] is True
    assert '"passed":true' in report.to_json()


def test_missing_locked_distribution_returns_stable_failure(installed_control_source: Path) -> None:
    spec = _spec(distribution_version="9.9.9")
    binding = make_control_source_binding(spec, manifest_sha256=MANIFEST_SHA256)

    report = run_installed_control_source_conformance(spec, binding=binding)

    assert not report.passed
    failure = _result(report, PluginConformanceCheck.DISTRIBUTION_SELECTION)
    assert failure.status is PluginConformanceStatus.FAIL
    assert failure.code == "selected_entry_point_missing"
    assert failure.error_type is None
    with pytest.raises(PluginConformanceError) as captured:
        run_installed_control_source_conformance(
            spec,
            binding=binding,
            raise_on_failure=True,
        )
    assert captured.value.report.failures[0].check is PluginConformanceCheck.DISTRIBUTION_SELECTION


def test_descriptor_version_mismatch_is_reported_by_core(installed_control_source: Path) -> None:
    spec = _spec(plugin_version="2.0.0")
    binding = make_control_source_binding(spec, manifest_sha256=MANIFEST_SHA256)

    report = run_installed_control_source_conformance(spec, binding=binding)

    assert not report.passed
    selection = _result(report, PluginConformanceCheck.DISTRIBUTION_SELECTION)
    mismatch = _result(report, PluginConformanceCheck.DESCRIPTOR_VERSION)
    assert selection.status is PluginConformanceStatus.PASS
    assert mismatch.status is PluginConformanceStatus.FAIL
    assert mismatch.code == "version_mismatch"


def test_helper_rejects_a_binding_from_another_spec(installed_control_source: Path) -> None:
    selected = _spec()
    another = _spec(plugin_id="plugin://fixture/another-source")
    binding = make_control_source_binding(selected, manifest_sha256=MANIFEST_SHA256)

    with pytest.raises(ValueError, match="identity and version"):
        run_installed_control_source_conformance(another, binding=binding)


def test_helper_rejects_a_non_control_binding(installed_control_source: Path) -> None:
    spec = _spec()
    binding = make_control_source_binding(spec, manifest_sha256=MANIFEST_SHA256)

    with pytest.raises(ValueError, match="control_producer"):
        run_installed_control_source_conformance(spec, binding=replace(binding, role="extension"))


def test_conformance_rejects_a_running_event_loop(installed_control_source: Path) -> None:
    spec = _spec()
    binding = make_control_source_binding(spec, manifest_sha256=MANIFEST_SHA256)

    async def call_from_loop() -> None:
        with pytest.raises(RuntimeError, match="active asyncio loop"):
            run_installed_control_source_conformance(spec, binding=binding)

    asyncio.run(call_from_loop())
