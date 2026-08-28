from __future__ import annotations

import importlib.util
import os
import sys
from pathlib import Path
from types import ModuleType

import pytest

ROOT = Path(__file__).resolve().parents[1]
RUNNER = ROOT / "tools" / "test_non_mission.py"


def _runner() -> ModuleType:
    spec = importlib.util.spec_from_file_location("fastsim_non_mission_test_runner", RUNNER)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def _package(root: Path, name: str, test_body: str = "def test_ok(): assert True\n") -> None:
    package = root / "packages" / name
    (package / "src" / name.replace("-", "_")).mkdir(parents=True)
    (package / "tests").mkdir()
    (package / "pyproject.toml").write_text(
        f'[project]\nname = "{name}"\nversion = "0.1.0"\n\n[tool.pytest.ini_options]\ntestpaths = ["tests"]\n',
        encoding="utf-8",
    )
    (package / "tests" / "test_shared_name.py").write_text(test_body, encoding="utf-8")


def test_live_repository_discovery_is_complete_and_excludes_only_mission() -> None:
    runner = _runner()
    targets = runner.discover_packages(ROOT)
    discovered = {target.distribution for target in targets}
    declared = {
        target.parent.name
        for target in (ROOT / "packages").glob("*/pyproject.toml")
        if target.parent.name != "fastsim-plugin-mission"
    }
    assert discovered == declared
    assert "fastsim-plugin-mission" not in discovered
    assert all(target.tests.is_dir() for target in targets)


def test_filter_supports_exact_names_and_globs_but_cannot_select_mission(tmp_path: Path) -> None:
    runner = _runner()
    _package(tmp_path, "fastsim-plugin-alpha")
    _package(tmp_path, "fastsim-plugin-beta")
    _package(tmp_path, "fastsim-plugin-mission")
    targets = runner.discover_packages(tmp_path)
    assert [target.distribution for target in runner.select_packages(targets, ["fastsim-plugin-alpha"])] == [
        "fastsim-plugin-alpha"
    ]
    assert {target.distribution for target in runner.select_packages(targets, ["fastsim-plugin-*"])} == {
        "fastsim-plugin-alpha",
        "fastsim-plugin-beta",
    }
    with pytest.raises(runner.RunnerConfigurationError, match="no non-Mission package"):
        runner.select_packages(targets, ["fastsim-plugin-mission"])


def test_child_environment_uses_only_target_source_and_removes_pytest_overrides(tmp_path: Path) -> None:
    runner = _runner()
    _package(tmp_path, "fastsim-plugin-alpha")
    target = runner.discover_packages(tmp_path)[0]
    environment = runner.child_environment(
        target,
        {
            "PATH": os.environ["PATH"],
            "PYTHONPATH": "/unrelated/source",
            "PYTEST_ADDOPTS": "--ignore-everything",
            "PYTEST_PLUGINS": "unrelated_plugin",
        },
    )
    assert environment["PYTHONPATH"] == str(target.root / "src")
    assert environment["PYTHONNOUSERSITE"] == "1"
    assert "PYTEST_ADDOPTS" not in environment
    assert "PYTEST_PLUGINS" not in environment


def test_same_named_test_modules_run_in_separate_subprocesses(tmp_path: Path) -> None:
    runner = _runner()
    _package(tmp_path, "fastsim-plugin-alpha")
    _package(tmp_path, "fastsim-plugin-beta")
    targets = runner.discover_packages(tmp_path)
    results, not_run = runner.run_packages(targets, python=sys.executable)
    assert not not_run
    assert len(results) == 2
    assert all(result.passed for result in results)


def test_missing_dependency_is_a_visible_package_failure_not_a_skip(tmp_path: Path) -> None:
    runner = _runner()
    _package(tmp_path, "fastsim-plugin-broken", "import dependency_that_does_not_exist\n")
    target = runner.discover_packages(tmp_path)[0]
    results, not_run = runner.run_packages((target,), python=sys.executable)
    assert not not_run
    assert len(results) == 1
    assert results[0].passed is False
    assert results[0].returncode != 0


def test_fail_fast_reports_remaining_packages_as_not_run(tmp_path: Path) -> None:
    runner = _runner()
    _package(tmp_path, "fastsim-plugin-alpha", "def test_failure(): assert False\n")
    _package(tmp_path, "fastsim-plugin-beta")
    targets = runner.discover_packages(tmp_path)
    results, not_run = runner.run_packages(targets, python=sys.executable, fail_fast=True)
    assert len(results) == 1 and results[0].passed is False
    assert [target.distribution for target in not_run] == ["fastsim-plugin-beta"]
