"""Exact selected-component discovery without importing unselected adapters."""

from __future__ import annotations

import re
from importlib import metadata
from typing import Protocol, runtime_checkable

from fastsim_model_adapter_spi import (
    ModelAdapterDescriptor,
    ModelSemanticAdapterFactory,
    model_adapter_capability_digest,
)
from fastsim_model_transport_spi import (
    ModelTransportDescriptor,
    ModelTransportFactory,
    model_transport_capability_digest,
)

from .config import LockedComponentReference


class ModelComponentDiscoveryError(RuntimeError):
    pass


@runtime_checkable
class ModelComponentLoader(Protocol):
    def load_adapter(self, reference: LockedComponentReference) -> ModelSemanticAdapterFactory: ...

    def load_transport(self, reference: LockedComponentReference) -> ModelTransportFactory: ...


class InstalledModelComponentLoader:
    """Load exactly one locked entry point by its complete component URI."""

    def load_adapter(self, reference: LockedComponentReference) -> ModelSemanticAdapterFactory:
        loaded = _load_exact(reference)
        if not isinstance(loaded, ModelSemanticAdapterFactory):
            raise ModelComponentDiscoveryError("selected model adapter entry point is not a conformant factory")
        verify_adapter_lock(reference, loaded.descriptor)
        return loaded

    def load_transport(self, reference: LockedComponentReference) -> ModelTransportFactory:
        loaded = _load_exact(reference)
        if not isinstance(loaded, ModelTransportFactory):
            raise ModelComponentDiscoveryError("selected model transport entry point is not a conformant factory")
        verify_transport_lock(reference, loaded.descriptor)
        return loaded


def _load_exact(reference: LockedComponentReference) -> object:
    try:
        distribution = metadata.distribution(reference.distribution)
    except metadata.PackageNotFoundError:
        raise ModelComponentDiscoveryError(f"locked distribution {reference.distribution!r} is not installed") from None
    try:
        installed_name = distribution.metadata["Name"]
    except KeyError:
        installed_name = None
    if type(installed_name) is not str or _normalize_distribution(installed_name) != _normalize_distribution(
        reference.distribution
    ):
        raise ModelComponentDiscoveryError("installed model component distribution identity differs from its lock")
    if distribution.version != reference.distribution_version:
        raise ModelComponentDiscoveryError("installed model component distribution version differs from its lock")
    selected = tuple(
        entry_point
        for entry_point in distribution.entry_points
        if entry_point.group == reference.entry_point_group and entry_point.name == reference.entry_point_name
    )
    if len(selected) != 1:
        raise ModelComponentDiscoveryError(
            f"locked component {reference.identity!r} resolved to {len(selected)} distribution entry points"
        )
    entry_point = selected[0]
    if entry_point.value != reference.entry_point_value:
        raise ModelComponentDiscoveryError("selected entry-point provenance differs from its expanded lock")
    try:
        factory_provider = entry_point.load()
        factory = factory_provider()
    except Exception as error:
        raise ModelComponentDiscoveryError(f"failed to load locked component {reference.identity!r}") from error
    return factory


def verify_adapter_lock(reference: LockedComponentReference, descriptor: ModelAdapterDescriptor) -> None:
    if not isinstance(descriptor, ModelAdapterDescriptor):
        raise TypeError("adapter lock verification requires ModelAdapterDescriptor")
    _verify_descriptor(
        reference,
        descriptor.component_id,
        descriptor.component_version,
        descriptor.distribution,
        descriptor.distribution_version,
        descriptor.entry_point_name,
        descriptor.entry_point_value,
        descriptor.api_version,
        descriptor.capability_digest,
        model_adapter_capability_digest(descriptor),
    )


def verify_transport_lock(reference: LockedComponentReference, descriptor: ModelTransportDescriptor) -> None:
    if not isinstance(descriptor, ModelTransportDescriptor):
        raise TypeError("transport lock verification requires ModelTransportDescriptor")
    _verify_descriptor(
        reference,
        descriptor.component_id,
        descriptor.component_version,
        descriptor.distribution,
        descriptor.distribution_version,
        descriptor.entry_point_name,
        descriptor.entry_point_value,
        descriptor.api_version,
        descriptor.capability_digest,
        model_transport_capability_digest(descriptor),
    )


def _verify_descriptor(
    reference: LockedComponentReference,
    component_id: str,
    component_version: str,
    distribution: str | None,
    distribution_version: str | None,
    entry_point_name: str | None,
    entry_point_value: str | None,
    api_version: str,
    declared_capability_digest: str | None,
    computed_capability_digest: str,
) -> None:
    if (component_id, component_version) != (reference.identity, reference.version):
        raise ModelComponentDiscoveryError("selected model component descriptor differs from its locked reference")
    actual = (
        distribution,
        distribution_version,
        entry_point_name,
        entry_point_value,
        api_version,
        declared_capability_digest,
        computed_capability_digest,
    )
    expected = (
        reference.distribution,
        reference.distribution_version,
        reference.entry_point_name,
        reference.entry_point_value,
        reference.api_version,
        reference.capability_digest,
        reference.capability_digest,
    )
    if actual != expected:
        raise ModelComponentDiscoveryError("selected model component provenance/capabilities differ from its lock")


def _normalize_distribution(value: str) -> str:
    return re.sub(r"[-_.]+", "-", value).lower()


__all__ = (
    "InstalledModelComponentLoader",
    "ModelComponentDiscoveryError",
    "ModelComponentLoader",
    "verify_adapter_lock",
    "verify_transport_lock",
)
