"""Release minimum versions and fail-closed optional native dependency admission."""
from __future__ import annotations

import hashlib
import tomllib
from importlib import metadata
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from fastsim_plugin_mission._contract import PLUGIN_VERSION
from fastsim_plugin_mission.task.unisolver import solver_versions
from fastsim_plugin_mission.task.unisolver.backends.curobo import bindings as curobo
from fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation import bindings as navigation
from fastsim_plugin_mission.task.unisolver.backends.lula.backend import LulaBackend
from fastsim_plugin_mission.task.unisolver.backends.lula.bindings import load_lula_bindings
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend
from fastsim_plugin_mission.task.unisolver.core.errors import BackendNotAvailableError
from fastsim_plugin_mission.task.unisolver.core.result import Err, Ok
from fastsim_plugin_mission.task.unisolver.navigation.types import NavigationErrorCode


@pytest.mark.parametrize("distribution,expected", solver_versions.SOLVER_MIN_VERSIONS.items())
@pytest.mark.parametrize("variant", ["exact", "older", "newer", "local", "missing", "invalid"])
def test_minimum_distribution_required(monkeypatch, distribution, expected, variant):
    def version(name):
        assert name == distribution
        if variant == "missing":
            raise metadata.PackageNotFoundError(name)
        return {
            "exact": expected, "older": "0.0.1", "newer": "99.0",
            "local": expected + "+dirty", "invalid": "not-a-version",
        }[variant]

    monkeypatch.setattr(solver_versions.metadata, "version", version)
    if variant in {"exact", "newer", "local"}:
        solver_versions.require_solver_version(distribution)
    else:
        with pytest.raises(BackendNotAvailableError, match=f"Mission {PLUGIN_VERSION} requires"):
            solver_versions.require_solver_version(distribution)


@pytest.mark.parametrize("loader", [
    curobo.load_model_bindings, curobo.load_motion_bindings,
    curobo.load_mpc_bindings,
    load_lula_bindings, lambda: WholeBodyQPBackend(None),
    lambda: LulaBackend(SimpleNamespace(
        tool_frames=(), capture_lock_joints=("joint",), joint_weights=None,
    ), bindings_loader=lambda: None),
])
def test_native_entry_points_reject_before_native_construction(monkeypatch, loader):
    monkeypatch.setattr(solver_versions.metadata, "version", lambda name: "0.0.1")
    with pytest.raises(BackendNotAvailableError, match=r"installed .*==0\.0\.1"):
        loader()


def test_navigation_preserves_dependency_error_and_does_not_import(monkeypatch):
    monkeypatch.setattr(solver_versions.metadata, "version", lambda name: "0.0.1")
    monkeypatch.setattr(navigation, "import_module", lambda name: pytest.fail("native import before version check"))
    result = navigation.load_fastsim_navigation()
    assert isinstance(result, Err)
    assert result.error.code == NavigationErrorCode.DEPENDENCY_UNAVAILABLE
    assert "fastsim-navigation>=0.1.7" in result.error.message
    assert "0.0.1" in result.error.message


def test_navigation_matching_version_loads(monkeypatch):
    monkeypatch.setattr(solver_versions.metadata, "version", solver_versions.SOLVER_MIN_VERSIONS.__getitem__)
    native = object()
    monkeypatch.setattr(navigation, "import_module", lambda name: native)
    result = navigation.load_fastsim_navigation()
    assert isinstance(result, Ok)
    assert result.value is native


def test_versions_are_rechecked_and_unknown_names_are_not_accepted(monkeypatch):
    monkeypatch.setattr(solver_versions.metadata, "version", lambda name: "0.1.7")
    solver_versions.require_solver_version("fastsim-navigation")
    monkeypatch.setattr(solver_versions.metadata, "version", lambda name: "0.1.6")
    with pytest.raises(BackendNotAvailableError):
        solver_versions.require_solver_version("fastsim-navigation")
    with pytest.raises(KeyError):
        solver_versions.require_solver_version("unregistered-solver")


@pytest.mark.parametrize("installed,accepted", [("0.1.2", False), ("0.1.3", True)])
def test_kinematics_point_closure_api_requires_compatible_distribution(monkeypatch, installed, accepted):
    # The 0.1.2 release predates the captured point-closure projector.
    monkeypatch.setattr(solver_versions.metadata, "version", lambda name: installed)
    if accepted:
        solver_versions.require_solver_version("fastsim-kinematics")
    else:
        with pytest.raises(BackendNotAvailableError, match=r"fastsim-kinematics>=0\.1\.3"):
            solver_versions.require_solver_version("fastsim-kinematics")


def test_release_metadata_minimums_match_runtime_and_catalog():
    root = Path(__file__).resolve().parents[3]
    project = tomllib.loads((root / "pyproject.toml").read_text())["project"]
    assert project["version"] == "0.1.51"
    assert PLUGIN_VERSION == "0.1.49"
    extras = project["optional-dependencies"]
    for extra, distribution in {
        "navigation": "fastsim-navigation", "kinematics": "fastsim-kinematics",
        "wholebody": "fastsim-wholebody-qp", "curobo": "nvidia-curobo",
    }.items():
        assert f"{distribution}>={solver_versions.SOLVER_MIN_VERSIONS[distribution]}" in extras[extra]
    assert extras["wholebody-gpu"] == [
        f"fastsim-wholebody-qp[gpu]>={solver_versions.SOLVER_MIN_VERSIONS['fastsim-wholebody-qp']}"
    ]
    catalog = root / "src/fastsim_plugin_mission/catalog"
    index = yaml.safe_load((catalog / "index.yaml").read_text())
    for identity, component in index["components"].items():
        expected = PLUGIN_VERSION if identity.startswith("plugin://") else "0.1.20"
        assert component["stable"] == expected
        for version, release in component["releases"].items():
            data = (catalog / release["manifest"]).read_bytes()
            assert hashlib.sha256(data).hexdigest() == release["sha256"]
            assert yaml.safe_load(data)["version"] == version


@pytest.mark.parametrize(("distribution", "installed", "accepted"), [
    ("fastsim-navigation", "0.1.10", True),
    ("fastsim-navigation", "0.1.7rc1", False),
    ("fastsim-navigation", "0.1.7.dev1", False),
    ("fastsim-navigation", "0.1.7.post1", True),
    ("fastsim-navigation", "0.1.7.0", True),
    ("nvidia-curobo", "0.8.0.post1.dev9", False),
    ("nvidia-curobo", "0.8.0.post1.dev57", False),
    ("nvidia-curobo", "0.8.0.post1.dev58", True),
    ("nvidia-curobo", "0.8.0.post1.dev59", True),
    ("nvidia-curobo", "0.8.0.post1", True),
])
def test_pep440_version_ordering(monkeypatch, distribution, installed, accepted):
    monkeypatch.setattr(solver_versions.metadata, "version", lambda name: installed)
    if accepted:
        solver_versions.require_solver_version(distribution)
    else:
        with pytest.raises(BackendNotAvailableError):
            solver_versions.require_solver_version(distribution)
