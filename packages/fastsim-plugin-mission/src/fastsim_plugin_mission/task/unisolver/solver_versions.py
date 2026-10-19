"""Minimum optional solver distribution versions required by this Mission release."""

from importlib import metadata
from types import MappingProxyType

from packaging.version import InvalidVersion, Version

from fastsim_plugin_mission._contract import PLUGIN_VERSION
from fastsim_plugin_mission.task.unisolver.core.errors import BackendNotAvailableError

SOLVER_MIN_VERSIONS = MappingProxyType({
    "fastsim-navigation": "0.1.7",
    "fastsim-kinematics": "0.1.3",
    "fastsim-wholebody-qp": "0.2.2",
    "nvidia-curobo": "0.8.0.post1.dev58",
    "isaacsim": "6.0.1.0",
})


def require_solver_version(distribution: str) -> None:
    """Reject missing, invalid or too-old distributions before importing native code.

    Do not cache: editable installations can change between solver instances.
    Compare PEP 440 versions, including development and local versions.
    """
    expected = SOLVER_MIN_VERSIONS[distribution]
    requirement = f"Mission {PLUGIN_VERSION} requires {distribution}>={expected}"
    try:
        installed = metadata.version(distribution)
    except metadata.PackageNotFoundError as exc:
        raise BackendNotAvailableError(f"{requirement}; distribution is not installed") from exc
    try:
        installed_version = Version(installed)
    except InvalidVersion as exc:
        raise BackendNotAvailableError(f"{requirement}; invalid installed version {installed!r}") from exc
    if installed_version < Version(expected):
        raise BackendNotAvailableError(f"{requirement}; installed {distribution}=={installed}")
