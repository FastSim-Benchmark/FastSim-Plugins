#!/usr/bin/env python3
"""Run every FastSim package test suite in its own package-local pytest process."""

from __future__ import annotations

import argparse
import fnmatch
import os
import shlex
import subprocess
import sys
import time
import tomllib
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

_REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
_EXCLUDED_DISTRIBUTIONS = frozenset({"fastsim-plugin-mission"})
_REMOVED_CHILD_ENVIRONMENT = ("PYTEST_ADDOPTS", "PYTEST_PLUGINS")


class RunnerConfigurationError(RuntimeError):
    """The repository or command selection cannot produce an honest test run."""


@dataclass(frozen=True, slots=True)
class PackageTarget:
    directory: str
    distribution: str
    root: Path
    tests: Path


@dataclass(frozen=True, slots=True)
class PackageResult:
    target: PackageTarget
    returncode: int
    elapsed_s: float
    command: tuple[str, ...]
    detail: str | None = None

    @property
    def passed(self) -> bool:
        return self.returncode == 0


def discover_packages(repository_root: Path) -> tuple[PackageTarget, ...]:
    """Discover package distributions without importing or installing them."""

    packages_root = repository_root / "packages"
    if not packages_root.is_dir():
        raise RunnerConfigurationError(f"packages directory does not exist: {packages_root}")
    targets: list[PackageTarget] = []
    seen_distributions: set[str] = set()
    for pyproject in sorted(packages_root.glob("*/pyproject.toml")):
        try:
            configuration = tomllib.loads(pyproject.read_text(encoding="utf-8"))
        except (OSError, tomllib.TOMLDecodeError) as error:
            raise RunnerConfigurationError(f"cannot read {pyproject}: {error}") from error
        project = configuration.get("project")
        distribution = project.get("name") if isinstance(project, Mapping) else None
        if type(distribution) is not str or not distribution:
            raise RunnerConfigurationError(f"{pyproject} does not declare project.name")
        directory = pyproject.parent.name
        if distribution in _EXCLUDED_DISTRIBUTIONS or directory in _EXCLUDED_DISTRIBUTIONS:
            continue
        if distribution in seen_distributions:
            raise RunnerConfigurationError(f"duplicate distribution name: {distribution}")
        seen_distributions.add(distribution)
        targets.append(
            PackageTarget(
                directory=directory,
                distribution=distribution,
                root=pyproject.parent,
                tests=pyproject.parent / "tests",
            )
        )
    if not targets:
        raise RunnerConfigurationError("no non-Mission packages were discovered")
    return tuple(targets)


def select_packages(targets: Sequence[PackageTarget], patterns: Sequence[str]) -> tuple[PackageTarget, ...]:
    if not patterns:
        return tuple(targets)
    clean_patterns = tuple(pattern.strip() for pattern in patterns)
    if any(not pattern for pattern in clean_patterns):
        raise RunnerConfigurationError("--package patterns cannot be empty")
    selected = tuple(
        target
        for target in targets
        if any(
            fnmatch.fnmatchcase(target.directory, pattern) or fnmatch.fnmatchcase(target.distribution, pattern)
            for pattern in clean_patterns
        )
    )
    if not selected:
        choices = ", ".join(target.distribution for target in targets)
        raise RunnerConfigurationError(
            f"no non-Mission package matches {', '.join(clean_patterns)}; available packages: {choices}"
        )
    return selected


def child_environment(target: PackageTarget, source: Mapping[str, str] | None = None) -> dict[str, str]:
    """Create a package-local environment without ambient pytest/source overrides."""

    environment = dict(os.environ if source is None else source)
    for name in _REMOVED_CHILD_ENVIRONMENT:
        environment.pop(name, None)
    environment["PYTHONNOUSERSITE"] = "1"
    environment["PYTHONPATH"] = str(target.root / "src")
    return environment


def run_packages(
    targets: Sequence[PackageTarget],
    *,
    python: str,
    pytest_arguments: Sequence[str] = (),
    fail_fast: bool = False,
) -> tuple[tuple[PackageResult, ...], tuple[PackageTarget, ...]]:
    """Run targets sequentially, preserving each child process's live output."""

    results: list[PackageResult] = []
    pending = list(targets)
    total = len(pending)
    while pending:
        target = pending.pop(0)
        index = len(results) + 1
        command = (python, "-m", "pytest", *pytest_arguments)
        print()
        print(f"[{index}/{total}] {target.distribution}", flush=True)
        print(f"cwd: {target.root}", flush=True)
        print(f"command: {shlex.join(command)}", flush=True)
        started = time.monotonic()
        if not target.tests.is_dir():
            result = PackageResult(
                target=target,
                returncode=4,
                elapsed_s=time.monotonic() - started,
                command=command,
                detail=f"tests directory does not exist: {target.tests}",
            )
            print(f"ERROR: {result.detail}", flush=True)
        else:
            try:
                completed = subprocess.run(
                    command,
                    cwd=target.root,
                    env=child_environment(target),
                    check=False,
                )
            except OSError as error:
                result = PackageResult(
                    target=target,
                    returncode=4,
                    elapsed_s=time.monotonic() - started,
                    command=command,
                    detail=f"could not start pytest: {error}",
                )
                print(f"ERROR: {result.detail}", flush=True)
            else:
                result = PackageResult(
                    target=target,
                    returncode=completed.returncode,
                    elapsed_s=time.monotonic() - started,
                    command=command,
                )
        results.append(result)
        if fail_fast and not result.passed:
            break
    return tuple(results), tuple(pending)


def print_summary(results: Sequence[PackageResult], not_run: Sequence[PackageTarget]) -> None:
    print()
    print("Non-Mission package test summary")
    print(f"{'STATUS':<9} {'SECONDS':>9}  PACKAGE")
    for result in results:
        status = "PASS" if result.passed else "FAIL"
        print(f"{status:<9} {result.elapsed_s:>9.3f}  {result.target.distribution}")
        if result.detail is not None:
            print(f"{'':<20}  {result.detail}")
    for target in not_run:
        print(f"{'NOT RUN':<9} {'-':>9}  {target.distribution}")
    passed = sum(result.passed for result in results)
    failed = len(results) - passed
    print(f"Result: {passed} passed, {failed} failed, {len(not_run)} not run")
    print("Excluded by ownership: fastsim-plugin-mission")


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Run non-Mission FastSim package tests in isolated package-local pytest subprocesses. "
            "The runner never installs dependencies or accesses the network."
        ),
        allow_abbrev=False,
    )
    parser.add_argument(
        "-p",
        "--package",
        action="append",
        default=[],
        metavar="GLOB",
        help="run only matching package names; repeat this option or use a quoted glob",
    )
    parser.add_argument("--list", action="store_true", help="list selected packages without running tests")
    parser.add_argument("--fail-fast", action="store_true", help="stop after the first failing package")
    parser.add_argument(
        "pytest_arguments",
        nargs=argparse.REMAINDER,
        help="pytest arguments placed after --, for example: -- -k camera -x",
    )
    return parser


def main(arguments: Sequence[str] | None = None) -> int:
    parsed = _parser().parse_args(arguments)
    pytest_arguments = tuple(parsed.pytest_arguments)
    if pytest_arguments[:1] == ("--",):
        pytest_arguments = pytest_arguments[1:]
    try:
        discovered = discover_packages(_REPOSITORY_ROOT)
        selected = select_packages(discovered, parsed.package)
    except RunnerConfigurationError as error:
        print(f"Configuration error: {error}", file=sys.stderr)
        return 2
    if parsed.list:
        print("Non-Mission packages:")
        for target in selected:
            state = "tests present" if target.tests.is_dir() else "tests missing"
            print(f"- {target.distribution} ({state})")
        print("Excluded by ownership: fastsim-plugin-mission")
        return 0 if all(target.tests.is_dir() for target in selected) else 1
    print("FastSim non-Mission package tests")
    print(f"Python: {sys.executable}")
    print(f"Packages: {len(selected)}")
    print("Dependencies are read from the active environment; nothing will be installed automatically.")
    try:
        results, not_run = run_packages(
            selected,
            python=sys.executable,
            pytest_arguments=pytest_arguments,
            fail_fast=parsed.fail_fast,
        )
    except KeyboardInterrupt:
        print("\nInterrupted by user.", file=sys.stderr)
        return 130
    print_summary(results, not_run)
    return 0 if results and all(result.passed for result in results) and not not_run else 1


if __name__ == "__main__":
    raise SystemExit(main())
