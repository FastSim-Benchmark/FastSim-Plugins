from __future__ import annotations

import hashlib
import tomllib
from collections.abc import Callable, Mapping
from dataclasses import dataclass, replace
from importlib import metadata
from pathlib import Path

import pytest
from fastsim.config import load_config_file
from fastsim_plugin_teleop import discovery
from fastsim_plugin_teleop.config import ComponentLock
from fastsim_teleop_driver_spi import TeleopDeviceDriverFactory
from fastsim_teleop_mapping_spi import TeleopMappingFactory

from fastsim_teleop_capture_glove.catalog import component_index


@dataclass(frozen=True)
class _SourceDistribution:
    metadata: dict[str, str]
    version: str
    entry_points: tuple[metadata.EntryPoint, ...]


def _catalog_lock(identity: str) -> ComponentLock:
    """Use the shipped manifest and index, including their actual locked hashes."""
    index_path = component_index()
    index = load_config_file(index_path).data
    component = index["components"][identity]
    version = component["stable"]
    release = component["releases"][version]
    manifest_path = index_path.parent / release["manifest"]
    actual_sha = hashlib.sha256(manifest_path.read_bytes()).hexdigest()
    assert actual_sha == release["sha256"]
    manifest = load_config_file(manifest_path).data
    semantics = manifest["semantics"]["config_component"]
    runtime = semantics["runtime"]
    return ComponentLock(
        schema="fastsim-config-component-lock/1",
        identity=manifest["id"],
        version=manifest["version"],
        variant="*",
        manifest_sha256=actual_sha,
        api_version=semantics["api_version"],
        capability_digest=semantics["capability_digest"],
        distribution=runtime["distribution"],
        distribution_version=runtime["distribution_version"],
        entry_point_group=runtime["entry_point_group"],
        entry_point_name=runtime["entry_point_name"],
        entry_point_value=runtime["entry_point_value"],
        config=manifest["defaults"],
    )


def _plain(value: object) -> object:
    if isinstance(value, Mapping):
        return {key: _plain(item) for key, item in value.items()}
    if isinstance(value, tuple):
        return [_plain(item) for item in value]
    return value


@pytest.fixture
def source_distribution(monkeypatch: pytest.MonkeyPatch) -> _SourceDistribution:
    project_file = Path(__file__).parents[1] / "pyproject.toml"
    project = tomllib.loads(project_file.read_text(encoding="utf-8"))["project"]
    distribution = _SourceDistribution(
        metadata={"Name": project["name"]},
        version=project["version"],
        entry_points=tuple(
            metadata.EntryPoint(name=name, value=value, group=group)
            for group in ("fastsim.teleop_drivers", "fastsim.teleop_mappings")
            for name, value in project["entry-points"][group].items()
        ),
    )

    def installed_distribution(name: str) -> _SourceDistribution:
        if name != project["name"]:
            raise metadata.PackageNotFoundError(name)
        return distribution

    monkeypatch.setattr(discovery.metadata, "distribution", installed_distribution)
    return distribution


@pytest.mark.parametrize(
    ("identity", "loader", "protocol"),
    [
        ("teleop-driver://fastsim/capture-glove-serial", discovery.load_driver_factory, TeleopDeviceDriverFactory),
        ("teleop-mapping://fastsim/capture-glove-joints", discovery.load_mapping_factory, TeleopMappingFactory),
    ],
)
def test_actual_entry_points_load_through_host_and_match_shipped_catalog(
    source_distribution: _SourceDistribution,
    identity: str,
    loader: Callable[[ComponentLock], object],
    protocol: type,
) -> None:
    selection = _catalog_lock(identity)
    entry = next(item for item in source_distribution.entry_points if item.name == selection.entry_point_name)
    assert callable(entry.load())
    factory = loader(selection)
    assert isinstance(factory, protocol)
    assert factory.descriptor.computed_capability_digest == selection.capability_digest
    assert factory.descriptor.component_id == identity
    index = load_config_file(component_index()).data
    release = index["components"][identity]["releases"][selection.version]
    manifest = load_config_file(component_index().parent / release["manifest"]).data
    assert _plain(factory.descriptor.config_schema) == manifest["config_schema"]
    assert manifest["defaults"] == {}


@pytest.mark.parametrize(
    ("identity", "loader"),
    [
        ("teleop-driver://fastsim/capture-glove-serial", discovery.load_driver_factory),
        ("teleop-mapping://fastsim/capture-glove-joints", discovery.load_mapping_factory),
    ],
)
def test_host_rejects_capability_metadata_that_differs_from_the_catalog(
    source_distribution: _SourceDistribution,
    identity: str,
    loader: Callable[[ComponentLock], object],
) -> None:
    selection = _catalog_lock(identity)
    changed = replace(selection, capability_digest="sha256:" + "0" * 64)
    with pytest.raises(RuntimeError, match="capability digest differs"):
        loader(changed)


def test_host_rejects_installed_entry_point_value_that_differs_from_the_catalog(
    source_distribution: _SourceDistribution,
) -> None:
    selection = _catalog_lock("teleop-mapping://fastsim/capture-glove-joints")
    changed = replace(selection, entry_point_value="fastsim_teleop_capture_glove:driver_factory")
    with pytest.raises(RuntimeError, match="entry point value differs"):
        discovery.load_mapping_factory(changed)
