"""Reusable conformance helpers for independently installed control sources."""

from __future__ import annotations

import re
from collections.abc import Mapping
from dataclasses import dataclass

from fastsim.plan import FrozenDict, freeze
from fastsim.plugins import (
    PLUGIN_API_VERSION,
    PluginBinding,
    PluginConformanceOptions,
    PluginConformanceReport,
    PluginFactoryDescriptor,
    PluginFactoryProvenance,
    PluginService,
    PluginServices,
    run_plugin_conformance,
)

_SHA256 = re.compile(r"^[0-9a-f]{64}$")
__version__ = "0.1.8"


@dataclass(frozen=True, slots=True)
class InstalledControlSourceSpec:
    plugin_id: str
    plugin_version: str
    distribution: str
    distribution_version: str
    entry_point: str
    entry_point_value: str
    api_version: str = PLUGIN_API_VERSION

    def __post_init__(self) -> None:
        try:
            PluginFactoryDescriptor(
                plugin_id=self.plugin_id,
                plugin_version=self.plugin_version,
                api_version=self.api_version,
            )
            _ = self.provenance
        except (TypeError, ValueError) as exc:
            raise ValueError(f"invalid installed control-source spec: {exc}") from None

    @property
    def provenance(self) -> PluginFactoryProvenance:
        return PluginFactoryProvenance(
            distribution=self.distribution,
            distribution_version=self.distribution_version,
            entry_point=self.entry_point,
            entry_point_value=self.entry_point_value,
            api_version=self.api_version,
        )


def make_control_source_binding(
    spec: InstalledControlSourceSpec,
    *,
    manifest_sha256: str,
    instance: str = "source",
    variant: str = "default",
    bindings: Mapping[str, object] | None = None,
    requirements: Mapping[str, object] | None = None,
    access: Mapping[str, object] | None = None,
    session: Mapping[str, object] | None = None,
    config: Mapping[str, object] | None = None,
) -> PluginBinding:
    """Construct the canonical seven-block binding used by public conformance."""

    if not isinstance(spec, InstalledControlSourceSpec):
        raise TypeError("binding helper requires InstalledControlSourceSpec")
    if not isinstance(manifest_sha256, str) or _SHA256.fullmatch(manifest_sha256) is None:
        raise ValueError("manifest_sha256 must be lowercase SHA-256")
    blocks = {
        "component": {
            "identity": spec.plugin_id,
            "version": spec.plugin_version,
            "variant": variant,
            "manifest_sha256": manifest_sha256,
        },
        "requirements": {} if requirements is None else dict(requirements),
        "bindings": {} if bindings is None else dict(bindings),
        "access": {} if access is None else dict(access),
        "session": {} if session is None else dict(session),
        "config": {} if config is None else dict(config),
    }
    frozen = {name: freeze(value) for name, value in blocks.items()}
    if any(not isinstance(value, FrozenDict) for value in frozen.values()):
        raise TypeError("binding blocks must freeze to immutable mappings")
    return PluginBinding(
        instance=instance,
        component=frozen["component"],  # type: ignore[arg-type]
        role="control_producer",
        requirements=frozen["requirements"],  # type: ignore[arg-type]
        bindings=frozen["bindings"],  # type: ignore[arg-type]
        access=frozen["access"],  # type: ignore[arg-type]
        session=frozen["session"],  # type: ignore[arg-type]
        config=frozen["config"],  # type: ignore[arg-type]
    )


def run_installed_control_source_conformance(
    spec: InstalledControlSourceSpec,
    *,
    binding: PluginBinding,
    services: PluginServices | Mapping[str, PluginService] | None = None,
    options: PluginConformanceOptions | None = None,
    raise_on_failure: bool = False,
) -> PluginConformanceReport:
    """Load only the exact installed entry point and run FastSim conformance."""

    if not isinstance(spec, InstalledControlSourceSpec):
        raise TypeError("conformance helper requires InstalledControlSourceSpec")
    if not isinstance(binding, PluginBinding):
        raise TypeError("conformance helper requires a canonical PluginBinding")
    if binding.role != "control_producer":
        raise ValueError("conformance helper requires a control_producer binding")
    if (binding.plugin_id, binding.plugin_version) != (spec.plugin_id, spec.plugin_version):
        raise ValueError("binding identity and version must match the installed control-source spec")
    return run_plugin_conformance(
        binding=binding,
        provenance=spec.provenance,
        services=services,
        options=options,
        raise_on_failure=raise_on_failure,
    )


__all__ = (
    "InstalledControlSourceSpec",
    "__version__",
    "make_control_source_binding",
    "run_installed_control_source_conformance",
)
