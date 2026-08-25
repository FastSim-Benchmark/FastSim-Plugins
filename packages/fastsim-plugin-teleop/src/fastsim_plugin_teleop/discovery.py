"""Load exactly one plan-locked Teleop subcomponent entry point."""

from __future__ import annotations

import re
from importlib import metadata

from fastsim_teleop_driver_spi import TeleopDeviceDriverFactory
from fastsim_teleop_mapping_spi import TeleopMappingFactory

from .config import ComponentLock


def load_driver_factory(selection: ComponentLock) -> TeleopDeviceDriverFactory:
    loaded = _load(selection)
    if not isinstance(loaded, TeleopDeviceDriverFactory):
        raise TypeError("selected Teleop driver entry point did not return a Driver factory")
    descriptor = loaded.descriptor
    _verify_descriptor(selection, descriptor)
    return loaded


def load_mapping_factory(selection: ComponentLock) -> TeleopMappingFactory:
    loaded = _load(selection)
    if not isinstance(loaded, TeleopMappingFactory):
        raise TypeError("selected Teleop mapping entry point did not return a Mapping factory")
    descriptor = loaded.descriptor
    _verify_descriptor(selection, descriptor)
    return loaded


def _load(selection: ComponentLock) -> object:
    try:
        distribution = metadata.distribution(selection.distribution)
    except metadata.PackageNotFoundError:
        raise RuntimeError(f"locked distribution {selection.distribution!r} is not installed") from None
    try:
        installed_name = distribution.metadata["Name"]
    except KeyError:
        installed_name = None
    if type(installed_name) is not str or _normalize_distribution(installed_name) != selection.distribution:
        raise RuntimeError("installed Teleop subcomponent distribution identity differs from the lock")
    if distribution.version != selection.distribution_version:
        raise RuntimeError("installed Teleop subcomponent distribution version differs from the lock")
    matches = tuple(
        entry
        for entry in distribution.entry_points
        if entry.group == selection.entry_point_group and entry.name == selection.entry_point_name
    )
    if len(matches) != 1:
        raise RuntimeError("locked Teleop subcomponent entry point does not resolve uniquely")
    entry = matches[0]
    if entry.value != selection.entry_point_value:
        raise RuntimeError("installed Teleop subcomponent entry point value differs from the lock")
    factory_function = entry.load()
    if not callable(factory_function):
        raise TypeError("selected Teleop subcomponent entry point is not callable")
    return factory_function()


def _verify_descriptor(selection: ComponentLock, descriptor: object) -> None:
    for attribute, expected in (
        ("component_id", selection.component_id),
        ("component_version", selection.component_version),
        ("distribution_version", selection.distribution_version),
        ("entry_point_name", selection.entry_point_name),
        ("entry_point_value", selection.entry_point_value),
        ("api_version", selection.api_version),
    ):
        if getattr(descriptor, attribute, None) != expected:
            raise RuntimeError(f"Teleop subcomponent descriptor {attribute} differs from its lock")
    distribution = getattr(descriptor, "distribution", None)
    if type(distribution) is not str or _normalize_distribution(distribution) != selection.distribution:
        raise RuntimeError("Teleop subcomponent descriptor distribution differs from its lock")
    computed = getattr(descriptor, "computed_capability_digest", None)
    if computed != selection.capability_digest:
        raise RuntimeError("Teleop subcomponent capability digest differs from its lock")
    declared = getattr(descriptor, "capability_digest", None)
    if declared is not None and declared != selection.capability_digest:
        raise RuntimeError("Teleop subcomponent declared capability digest differs from its lock")


def _normalize_distribution(value: str) -> str:
    return re.sub(r"[-_.]+", "-", value).lower()


__all__ = ("load_driver_factory", "load_mapping_factory")
