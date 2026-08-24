#!/usr/bin/env python3
"""Reproducible development gate for the P06-B repository candidate."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path

RUNTIME_PACKAGES = (
    (
        "fastsim-plugin-mission",
        "fastsim_plugin_mission",
        "plugin://fastsim/mission",
        "fastsim.mission",
        "fastsim_plugin_mission.factory:plugin_factory",
        "fastsim_plugin_mission.catalog:component_index",
    ),
    (
        "fastsim-plugin-model",
        "fastsim_plugin_model",
        "plugin://fastsim/model",
        "fastsim.model",
        "fastsim_plugin_model.factory:plugin_factory",
        "fastsim_plugin_model.catalog:component_index",
    ),
    (
        "fastsim-plugin-teleop",
        "fastsim_plugin_teleop",
        "plugin://fastsim/teleop",
        "fastsim.teleop",
        "fastsim_plugin_teleop.factory:plugin_factory",
        "fastsim_plugin_teleop.catalog:component_index",
    ),
)
NON_RUNTIME_PACKAGES = (
    ("fastsim-control-producer-kit", "fastsim_control_producer", "helper"),
    ("fastsim-control-source-conformance", "fastsim_control_source_conformance", "conformance"),
)
FORBIDDEN_TEXT = (
    re.compile(r"\b" + "A" + "I" + r"\b"),
    re.compile(r"\b" + "Cod" + "ex" + r"\b", re.IGNORECASE),
    re.compile(r"\b" + "Open" + "A" + "I" + r"\b", re.IGNORECASE),
    re.compile(r"\b" + "Anth" + "ropic" + r"\b", re.IGNORECASE),
    re.compile(r"\b" + "J" + "DX" + r"\b", re.IGNORECASE),
    re.compile(r"\b" + "j" + "dy" + r"\b", re.IGNORECASE),
    re.compile(r"\b" + "Jing" + "dong" + r"\b", re.IGNORECASE),
    re.compile("J" + r"D\.com", re.IGNORECASE),
    re.compile("Co-authored" + "-by", re.IGNORECASE),
    re.compile("京" + "东"),
)


@dataclass(frozen=True)
class CommandResult:
    command_id: str
    command: tuple[str, ...]
    cwd: str
    returncode: int
    duration_seconds: float
    stdout: str
    stderr: str
    environment: dict[str, object]

    def to_dict(self) -> dict[str, object]:
        return {
            "id": self.command_id,
            "command": list(self.command),
            "cwd": self.cwd,
            "returncode": self.returncode,
            "duration_seconds": self.duration_seconds,
            "stdout": self.stdout,
            "stderr": self.stderr,
            "environment": self.environment,
            "pythonpath": None,
            "python_no_user_site": "1",
        }


class GateFailure(RuntimeError):
    pass


class Runner:
    def __init__(self, output: Path) -> None:
        self.output = output
        self.logs = output / "logs"
        self.logs.mkdir(parents=True)
        self.commands: list[CommandResult] = []

    def run(
        self,
        command_id: str,
        command: list[str],
        *,
        cwd: Path,
        env: dict[str, str] | None = None,
    ) -> CommandResult:
        stdout = self.logs / f"{command_id}.stdout.log"
        stderr = self.logs / f"{command_id}.stderr.log"
        clean_env = os.environ.copy()
        clean_env.pop("PYTHONPATH", None)
        clean_env["PYTHONNOUSERSITE"] = "1"
        if env:
            clean_env.update(env)
        started = time.monotonic()
        completed = subprocess.run(
            command,
            cwd=cwd,
            env=clean_env,
            text=True,
            capture_output=True,
            check=False,
        )
        duration = time.monotonic() - started
        stdout.write_text(completed.stdout, encoding="utf-8")
        stderr.write_text(completed.stderr, encoding="utf-8")
        result = CommandResult(
            command_id,
            tuple(command),
            str(cwd),
            completed.returncode,
            duration,
            str(stdout.relative_to(self.output)),
            str(stderr.relative_to(self.output)),
            {
                "removed": ["PYTHONPATH"],
                "set": {"PYTHONNOUSERSITE": "1", **dict(sorted((env or {}).items()))},
            },
        )
        self.commands.append(result)
        self.write_commands()
        if completed.returncode != 0:
            raise GateFailure(f"command {command_id!r} failed with exit code {completed.returncode}")
        return result

    def write_commands(self) -> None:
        (self.output / "commands.json").write_text(
            json.dumps([item.to_dict() for item in self.commands], indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )


def _arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--core-wheel", type=Path, required=True)
    parser.add_argument("--dependency-wheel", action="append", type=Path, default=[])
    return parser.parse_args()


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _wheel(dist_root: Path, distribution: str) -> Path:
    normalized = distribution.replace("-", "_")
    matches = tuple(dist_root.glob(f"{normalized}-0.1.0-py3-none-any.whl"))
    if len(matches) != 1:
        raise GateFailure(f"expected one wheel for {distribution}, found {len(matches)}")
    return matches[0]


def _source_files(root: Path) -> tuple[Path, ...]:
    ignored = {".git", "__pycache__", "dist", "out", ".pytest_cache", ".ruff_cache"}
    paths: list[Path] = []
    for path in root.rglob("*"):
        if any(part in ignored for part in path.relative_to(root).parts):
            continue
        if path.is_file():
            paths.append(path)
    return tuple(sorted(paths))


def _static_checks(root: Path) -> dict[str, object]:
    forbidden_hits: list[dict[str, str]] = []
    private_import_hits: list[dict[str, str]] = []
    wrong_author: list[str] = []
    for path in _source_files(root):
        try:
            text = path.read_text(encoding="utf-8")
        except UnicodeDecodeError:
            continue
        relative = str(path.relative_to(root))
        for pattern in FORBIDDEN_TEXT:
            if pattern.search(text):
                forbidden_hits.append({"path": relative, "pattern": pattern.pattern})
        if "/src/" in f"/{relative}" and any(
            marker in text
            for marker in (
                "fastsim.application",
                "fastsim.backends",
                "fastsim.providers",
                "unirobosim",
                "native_handle",
            )
        ):
            private_import_hits.append({"path": relative, "reason": "private-or-backend-affine marker"})
        if (
            path.name == "pyproject.toml"
            and "[project]" in text
            and ('name = "Hofee"' not in text or 'email = "lexhofee@gmail.com"' not in text)
        ):
            wrong_author.append(relative)
    git_name_result = subprocess.run(
        ["git", "config", "--get", "user.name"], cwd=root, text=True, capture_output=True, check=False
    )
    git_email_result = subprocess.run(
        ["git", "config", "--get", "user.email"], cwd=root, text=True, capture_output=True, check=False
    )
    git_name = git_name_result.stdout.strip() if git_name_result.returncode == 0 else ""
    git_email = git_email_result.stdout.strip() if git_email_result.returncode == 0 else ""
    cli_distribution = "fastsim-plugin-" + "cli"
    no_cli = not (root / "packages" / cli_distribution).exists()
    for pyproject in (root / "packages").glob("*/pyproject.toml"):
        text = pyproject.read_text(encoding="utf-8")
        if "[project.scripts]" in text or '"fastsim.cli"' in text:
            no_cli = False
    return {
        "passed": not forbidden_hits and not private_import_hits and not wrong_author and no_cli,
        "forbidden_text_hits": forbidden_hits,
        "private_import_hits": private_import_hits,
        "wrong_author_files": wrong_author,
        "git_author_exact": git_name == "Hofee" and git_email == "lexhofee@gmail.com",
        "git_author": {"name": git_name, "email": git_email},
        "no_cli_package_or_text": no_cli,
    }


def _create_venv(runner: Runner, command_id: str, path: Path, *, system_site: bool = False) -> Path:
    command = [sys.executable, "-m", "venv"]
    if system_site:
        command.append("--system-site-packages")
    command.append(str(path))
    runner.run(command_id, command, cwd=runner.output)
    return path / "bin" / "python"


def _freeze_inputs(
    output: Path,
    core_wheel: Path,
    dependency_wheels: list[Path],
) -> tuple[Path, list[Path]]:
    destination = output / "inputs"
    destination.mkdir(parents=True)
    source_wheels = [core_wheel, *dependency_wheels]
    if len({path.name for path in source_wheels}) != len(source_wheels):
        raise GateFailure("frozen input wheel names must be unique")
    frozen: list[Path] = []
    for source in source_wheels:
        target = destination / source.name
        shutil.copy2(source, target)
        if _sha256(source) != _sha256(target):
            raise GateFailure(f"frozen input copy differs from {source.name}")
        frozen.append(target)
    return frozen[0], frozen[1:]


def _freeze_source(
    root: Path,
    output: Path,
    temporary: Path,
    runner: Runner,
) -> tuple[Path, Path, str, dict[str, object]]:
    source_output = output / "source"
    source_output.mkdir(parents=True)
    index = source_output / "git-index"
    git_env = {"GIT_INDEX_FILE": str(index)}
    runner.run("source-git-read-empty-tree", ["git", "read-tree", "--empty"], cwd=root, env=git_env)
    runner.run("source-git-add-worktree", ["git", "add", "-A", "--", "."], cwd=root, env=git_env)
    runner.run("source-git-write-tree", ["git", "write-tree"], cwd=root, env=git_env)
    tree = (runner.logs / "source-git-write-tree.stdout.log").read_text(encoding="utf-8").strip()
    if re.fullmatch(r"[0-9a-f]{40}", tree) is None:
        raise GateFailure("git write-tree did not return a canonical tree ID")
    archive = source_output / "fastsim-plugins-source.tar.gz"
    runner.run(
        "source-git-archive",
        [
            "git",
            "archive",
            "--format=tar.gz",
            "--prefix=fastsim-plugins/",
            f"--output={archive}",
            tree,
        ],
        cwd=root,
        env=git_env,
    )
    extraction = temporary / "archive"
    extraction.mkdir(parents=True)
    runner.run("source-extract-archive", ["tar", "-xzf", str(archive), "-C", str(extraction)], cwd=temporary)
    archived_root = extraction / "fastsim-plugins"
    original = {str(path.relative_to(root)): _sha256(path) for path in _source_files(root)}
    archived = {str(path.relative_to(archived_root)): _sha256(path) for path in _source_files(archived_root)}
    if original != archived:
        raise GateFailure("git archive source differs from the validated worktree")
    record = {
        "tree": tree,
        "archive": str(archive.relative_to(output)),
        "sha256": _sha256(archive),
        "file_count": len(archived),
        "worktree_match": True,
    }
    return archived_root, archive, tree, record


def _freeze_validators(source_root: Path, output: Path) -> tuple[Path, dict[str, str]]:
    source = source_root / "acceptance" / "scripts"
    destination = output / "validators"
    destination.mkdir(parents=True)
    records: dict[str, str] = {}
    for path in sorted(source.glob("*.py")):
        target = destination / path.name
        shutil.copy2(path, target)
        records[path.name] = _sha256(target)
    if not records:
        raise GateFailure("no frozen validators were found")
    return destination, records


def _install(
    runner: Runner,
    command_id: str,
    python: Path,
    wheels: list[Path],
    *,
    cwd: Path,
) -> None:
    runner.run(
        command_id,
        [
            str(python),
            "-m",
            "pip",
            "install",
            "--disable-pip-version-check",
            "--no-index",
            "--no-deps",
            "--force-reinstall",
            *(str(path) for path in wheels),
        ],
        cwd=cwd,
    )


def _build_all(
    root: Path,
    destination_root: Path,
    runner: Runner,
    *,
    command_prefix: str,
) -> tuple[dict[str, Path], dict[str, tuple[Path, ...]]]:
    package_names = [name for name, *_ in NON_RUNTIME_PACKAGES] + [item[0] for item in RUNTIME_PACKAGES]
    package_names.append("fastsim-unselected-broken")
    wheels: dict[str, Path] = {}
    artifacts: dict[str, tuple[Path, ...]] = {}
    for name in package_names:
        if name == "fastsim-unselected-broken":
            package = root / "acceptance" / "fixtures" / name
        else:
            package = root / "packages" / name
        destination = destination_root / name
        destination.mkdir(parents=True)
        runner.run(
            f"{command_prefix}-{name}",
            [sys.executable, "-m", "build", "--no-isolation", "--outdir", str(destination), str(package)],
            cwd=package,
            env={"PYTHONHASHSEED": "0", "SOURCE_DATE_EPOCH": "946684800", "TZ": "UTC"},
        )
        wheels[name] = _wheel(destination, name)
        built = tuple(sorted(path for path in destination.iterdir() if path.is_file()))
        if len(built) != 2 or sum(path.suffix == ".whl" for path in built) != 1:
            raise GateFailure(f"expected one wheel and one sdist for {name}")
        if sum(path.name.endswith(".tar.gz") for path in built) != 1:
            raise GateFailure(f"expected a tar.gz sdist for {name}")
        artifacts[name] = built
    return wheels, artifacts


def _compare_reproducible_builds(
    output: Path,
    primary: dict[str, tuple[Path, ...]],
    repeated: dict[str, tuple[Path, ...]],
) -> dict[str, object]:
    rows: list[dict[str, object]] = []
    passed = primary.keys() == repeated.keys()
    for distribution in sorted(primary.keys() | repeated.keys()):
        first = {path.name: path for path in primary.get(distribution, ())}
        second = {path.name: path for path in repeated.get(distribution, ())}
        if first.keys() != second.keys():
            passed = False
        for filename in sorted(first.keys() | second.keys()):
            first_path = first.get(filename)
            second_path = second.get(filename)
            first_hash = _sha256(first_path) if first_path is not None else None
            second_hash = _sha256(second_path) if second_path is not None else None
            matches = first_hash is not None and first_hash == second_hash
            passed = passed and matches
            rows.append(
                {
                    "distribution": distribution,
                    "filename": filename,
                    "primary_path": str(first_path.relative_to(output)) if first_path is not None else None,
                    "primary_sha256": first_hash,
                    "repeated_path": str(second_path.relative_to(output)) if second_path is not None else None,
                    "repeated_sha256": second_hash,
                    "matches": matches,
                }
            )
    return {
        "schema": "fastsim-phase06b-reproducible-builds/1",
        "passed": passed,
        "source_date_epoch": 946684800,
        "independent_archive_extractions": True,
        "artifacts": rows,
    }


def _source_gate(
    root: Path,
    core_wheel: Path,
    dependency_wheels: list[Path],
    runner: Runner,
) -> None:
    report = runner.output / "source-gates" / "pytest.xml"
    report.parent.mkdir(parents=True)
    with tempfile.TemporaryDirectory(prefix="fastsim-p06b-source-") as directory:
        venv = Path(directory) / "venv"
        python = _create_venv(runner, "source-create-venv", venv, system_site=True)
        _install(runner, "source-install-frozen-core", python, [*dependency_wheels, core_wheel], cwd=root)
        runner.run(
            "source-core-dependencies",
            [
                str(python),
                "-c",
                (
                    "from importlib import metadata; "
                    "from packaging.requirements import Requirement; "
                    "assert metadata.version('fastsim') == '0.1.0a1'; "
                    "requirements = [Requirement(item) for item in (metadata.requires('fastsim') or ())]; "
                    "active = [item for item in requirements if item.marker is None or item.marker.evaluate()]; "
                    "assert all(item.specifier.contains(metadata.version(item.name), prereleases=True) "
                    "for item in active)"
                ),
            ],
            cwd=root,
        )
        runner.run("source-ruff-check", [str(python), "-m", "ruff", "check", "."], cwd=root)
        runner.run("source-ruff-format", [str(python), "-m", "ruff", "format", "--check", "."], cwd=root)
        runner.run(
            "source-pytest",
            [str(python), "-m", "pytest", "-q", "--junitxml", str(report)],
            cwd=root,
        )


def _validate_one(
    *,
    root: Path,
    output: Path,
    runner: Runner,
    core_wheel: Path,
    dependency_wheels: list[Path],
    wheels: dict[str, Path],
    validators: Path,
    distribution: str,
    module: str,
    kind: str,
    runtime: tuple[str, str, str, str] | None = None,
) -> dict[str, object]:
    with tempfile.TemporaryDirectory(prefix=f"fastsim-p06b-{distribution}-") as directory:
        temp = Path(directory)
        python = _create_venv(runner, f"{distribution}-create-venv", temp / "venv")
        installs = [*dependency_wheels, core_wheel]
        if distribution != "fastsim-control-producer-kit" and kind == "runtime":
            installs.append(wheels["fastsim-control-producer-kit"])
        installs.append(wheels[distribution])
        _install(runner, f"{distribution}-install", python, installs, cwd=temp)
        runner.run(f"{distribution}-pip-check", [str(python), "-m", "pip", "check"], cwd=temp)
        runner.run(
            f"{distribution}-pip-list",
            [str(python), "-m", "pip", "list", "--format", "json"],
            cwd=temp,
        )
        validator_output = output / "installed" / f"{distribution}.json"
        command = [
            str(python),
            "-I",
            str(validators / "validate_installed_distribution.py"),
            "--kind",
            kind,
            "--distribution",
            distribution,
            "--module",
            module,
            "--output",
            str(validator_output),
            "--forbidden-root",
            str(root),
        ]
        if runtime is not None:
            plugin_id, entry_point, entry_value, component_value = runtime
            command.extend(
                [
                    "--plugin-id",
                    plugin_id,
                    "--entry-point",
                    entry_point,
                    "--entry-point-value",
                    entry_value,
                    "--component-value",
                    component_value,
                ]
            )
        runner.run(f"{distribution}-validate-installed", command, cwd=temp)
        runner.run(
            f"{distribution}-uninstall",
            [str(python), "-m", "pip", "uninstall", "-y", distribution],
            cwd=temp,
        )
        runner.run(f"{distribution}-post-uninstall-pip-check", [str(python), "-m", "pip", "check"], cwd=temp)
        uninstall_output = output / "uninstall" / f"{distribution}.json"
        runner.run(
            f"{distribution}-validate-uninstalled",
            [
                str(python),
                "-I",
                str(validators / "validate_uninstalled.py"),
                "--distribution",
                distribution,
                "--module",
                module,
                "--installed-report",
                str(validator_output),
                "--output",
                str(uninstall_output),
            ],
            cwd=temp,
        )
    installed = json.loads(validator_output.read_text(encoding="utf-8"))
    uninstalled = json.loads(uninstall_output.read_text(encoding="utf-8"))
    return {
        "distribution": distribution,
        "installed": installed,
        "uninstalled": uninstalled,
        "environment_removed": True,
    }


def _conformance_integration_gate(
    *,
    output: Path,
    runner: Runner,
    core_wheel: Path,
    dependency_wheels: list[Path],
    wheels: dict[str, Path],
    validators: Path,
) -> list[dict[str, object]]:
    results: list[dict[str, object]] = []
    for distribution, _, plugin_id, entry_point, entry_value, _ in RUNTIME_PACKAGES:
        label = distribution.removeprefix("fastsim-")
        with tempfile.TemporaryDirectory(prefix=f"fastsim-p06b-conformance-{label}-") as directory:
            temp = Path(directory)
            python = _create_venv(runner, f"conformance-{label}-create-venv", temp / "venv")
            _install(
                runner,
                f"conformance-{label}-install",
                python,
                [
                    *dependency_wheels,
                    core_wheel,
                    wheels["fastsim-control-producer-kit"],
                    wheels["fastsim-control-source-conformance"],
                    wheels[distribution],
                ],
                cwd=temp,
            )
            runner.run(f"conformance-{label}-pip-check", [str(python), "-m", "pip", "check"], cwd=temp)
            result_path = output / "conformance-integration" / f"{distribution}.json"
            runner.run(
                f"conformance-{label}-validate",
                [
                    str(python),
                    "-I",
                    str(validators / "validate_conformance_integration.py"),
                    "--distribution",
                    distribution,
                    "--plugin-id",
                    plugin_id,
                    "--entry-point",
                    entry_point,
                    "--entry-point-value",
                    entry_value,
                    "--output",
                    str(result_path),
                ],
                cwd=temp,
            )
        results.append(json.loads(result_path.read_text(encoding="utf-8")))
    return results


def _selected_only_gate(
    *,
    root: Path,
    output: Path,
    runner: Runner,
    core_wheel: Path,
    dependency_wheels: list[Path],
    wheels: dict[str, Path],
    validators: Path,
) -> dict[str, object]:
    del root
    runtime_wheels = [wheels[item[0]] for item in RUNTIME_PACKAGES]
    factory_modules = [item[4].partition(":")[0] for item in RUNTIME_PACKAGES]
    runtime_modules = [f"{item[1]}.plugin" for item in RUNTIME_PACKAGES]
    runtime_results: list[dict[str, object]] = []
    marker_root = output / "selected-only" / "markers"
    marker_root.mkdir(parents=True, exist_ok=True)
    for distribution, module, plugin_id, entry_point, entry_value, _ in RUNTIME_PACKAGES:
        label = distribution.removeprefix("fastsim-")
        with tempfile.TemporaryDirectory(prefix=f"fastsim-p06b-selected-{label}-") as directory:
            temp = Path(directory)
            python = _create_venv(runner, f"selected-{label}-create-venv", temp / "venv")
            _install(
                runner,
                f"selected-{label}-install",
                python,
                [
                    *dependency_wheels,
                    core_wheel,
                    wheels["fastsim-control-producer-kit"],
                    *runtime_wheels,
                    wheels["fastsim-unselected-broken"],
                ],
                cwd=temp,
            )
            runner.run(f"selected-{label}-pip-check", [str(python), "-m", "pip", "check"], cwd=temp)
            marker = marker_root / f"{distribution}-unexpected-import.txt"
            result_path = output / "selected-only" / f"{distribution}.json"
            command = [
                str(python),
                "-I",
                str(validators / "validate_selected_only.py"),
                "--marker",
                str(marker),
                "--output",
                str(result_path),
                "--plugin-id",
                plugin_id,
                "--entry-point",
                entry_point,
            ]
            for unselected in factory_modules:
                if unselected != entry_value.partition(":")[0]:
                    command.extend(["--unselected-entry-point", unselected])
            selected_runtime_module = f"{module}.plugin"
            for unselected in runtime_modules:
                if unselected != selected_runtime_module:
                    command.extend(["--unselected-runtime-module", unselected])
            runner.run(
                f"selected-{label}-validate",
                command,
                cwd=temp,
                env={"FASTSIM_P06B_UNSELECTED_MARKER": str(marker)},
            )
            if marker.exists():
                raise GateFailure(f"broken factory was imported while {distribution} was selected")
        runtime_results.append(json.loads(result_path.read_text(encoding="utf-8")))

    with tempfile.TemporaryDirectory(prefix="fastsim-p06b-selected-broken-") as directory:
        temp = Path(directory)
        python = _create_venv(runner, "selected-broken-create-venv", temp / "venv")
        _install(
            runner,
            "selected-broken-install",
            python,
            [
                *dependency_wheels,
                core_wheel,
                wheels["fastsim-control-producer-kit"],
                *runtime_wheels,
                wheels["fastsim-unselected-broken"],
            ],
            cwd=temp,
        )
        runner.run("selected-broken-pip-check", [str(python), "-m", "pip", "check"], cwd=temp)
        marker = marker_root / "selected-broken-imported.txt"
        broken_result_path = output / "selected-only" / "selected-broken-negative.json"
        runner.run(
            "selected-broken-validate",
            [
                str(python),
                "-I",
                str(validators / "validate_broken_selected.py"),
                "--marker",
                str(marker),
                "--output",
                str(broken_result_path),
            ],
            cwd=temp,
            env={"FASTSIM_P06B_UNSELECTED_MARKER": str(marker)},
        )
        if not marker.is_file():
            raise GateFailure("selected broken negative control did not import its factory")
    broken_result = json.loads(broken_result_path.read_text(encoding="utf-8"))
    return {
        "schema": "fastsim-phase06b-selected-only-matrix/1",
        "passed": all(bool(item["passed"]) for item in runtime_results) and bool(broken_result["passed"]),
        "runtime_results": runtime_results,
        "selected_broken_negative": broken_result,
    }


def _write_sha256s(output: Path) -> None:
    rows = []
    for path in sorted(output.rglob("*")):
        if path.is_file() and path.name != "SHA256SUMS":
            rows.append(f"{_sha256(path)}  {path.relative_to(output)}")
    (output / "SHA256SUMS").write_text("\n".join(rows) + "\n", encoding="utf-8")


def main() -> int:
    args = _arguments()
    root = Path(__file__).resolve().parents[2]
    output = args.output.resolve()
    core_wheel = args.core_wheel.resolve()
    dependency_wheels = [path.resolve() for path in args.dependency_wheel]
    if output.exists():
        raise SystemExit("output directory already exists; keep attempts immutable")
    if sys.version_info[:2] != (3, 11):
        raise SystemExit("P06-B gate requires Python 3.11")
    if not core_wheel.is_file() or any(not path.is_file() for path in dependency_wheels):
        raise SystemExit("a frozen wheel input is missing")
    output.mkdir(parents=True)
    runner = Runner(output)
    started = time.monotonic()
    source_temporary = tempfile.TemporaryDirectory(prefix="fastsim-p06b-archived-source-")
    source_tree: str | None = None
    source_archive_record: dict[str, object] | None = None
    payload: dict[str, object] = {
        "schema": "fastsim-phase06b-development-candidate/1",
        "status": "FAIL",
        "label": "development_candidate_not_independently_accepted",
        "started_at_utc": datetime.now(UTC).isoformat(),
        "core_wheel": {"path": str(core_wheel), "sha256": _sha256(core_wheel)},
        "dependency_wheels": [{"path": str(path), "sha256": _sha256(path)} for path in dependency_wheels],
    }
    try:
        static = _static_checks(root)
        payload["static_checks"] = static
        if not static["passed"] or not static["git_author_exact"]:
            raise GateFailure("repository static checks failed")
        frozen_core, frozen_dependencies = _freeze_inputs(output, core_wheel, dependency_wheels)
        payload["frozen_inputs"] = {
            "core_wheel": {"path": str(frozen_core.relative_to(output)), "sha256": _sha256(frozen_core)},
            "dependency_wheels": [
                {"path": str(path.relative_to(output)), "sha256": _sha256(path)} for path in frozen_dependencies
            ],
        }
        archived_root, _, source_tree, source_archive_record = _freeze_source(
            root,
            output,
            Path(source_temporary.name),
            runner,
        )
        payload["source_archive"] = source_archive_record
        validators, validator_records = _freeze_validators(archived_root, output)
        payload["frozen_validators"] = validator_records
        _source_gate(archived_root, frozen_core, frozen_dependencies, runner)
        wheels, primary_artifacts = _build_all(
            archived_root,
            output / "dist",
            runner,
            command_prefix="build",
        )
        repeated_extraction = Path(source_temporary.name) / "archive-repeated"
        repeated_extraction.mkdir(parents=True)
        source_archive = output / str(source_archive_record["archive"])
        runner.run(
            "source-extract-archive-repeated",
            ["tar", "-xzf", str(source_archive), "-C", str(repeated_extraction)],
            cwd=Path(source_temporary.name),
        )
        repeated_root = repeated_extraction / "fastsim-plugins"
        _, repeated_artifacts = _build_all(
            repeated_root,
            output / "reproducibility" / "dist",
            runner,
            command_prefix="rebuild",
        )
        reproducibility = _compare_reproducible_builds(output, primary_artifacts, repeated_artifacts)
        payload["reproducible_builds"] = reproducibility
        if not reproducibility["passed"]:
            raise GateFailure("independent source-archive builds are not byte reproducible")
        wheel_records = {
            name: {"path": str(path.relative_to(output)), "sha256": _sha256(path)}
            for name, path in sorted(wheels.items())
        }
        payload["wheels"] = wheel_records
        installed_results = []
        for distribution, module, kind in NON_RUNTIME_PACKAGES:
            installed_results.append(
                _validate_one(
                    root=archived_root,
                    output=output,
                    runner=runner,
                    core_wheel=frozen_core,
                    dependency_wheels=frozen_dependencies,
                    wheels=wheels,
                    validators=validators,
                    distribution=distribution,
                    module=module,
                    kind=kind,
                )
            )
        for distribution, module, plugin_id, entry_point, entry_value, component_value in RUNTIME_PACKAGES:
            installed_results.append(
                _validate_one(
                    root=archived_root,
                    output=output,
                    runner=runner,
                    core_wheel=frozen_core,
                    dependency_wheels=frozen_dependencies,
                    wheels=wheels,
                    validators=validators,
                    distribution=distribution,
                    module=module,
                    kind="runtime",
                    runtime=(plugin_id, entry_point, entry_value, component_value),
                )
            )
        payload["installed_distributions"] = installed_results
        payload["conformance_integration"] = _conformance_integration_gate(
            output=output,
            runner=runner,
            core_wheel=frozen_core,
            dependency_wheels=frozen_dependencies,
            wheels=wheels,
            validators=validators,
        )
        payload["selected_only"] = _selected_only_gate(
            root=archived_root,
            output=output,
            runner=runner,
            core_wheel=frozen_core,
            dependency_wheels=frozen_dependencies,
            wheels=wheels,
            validators=validators,
        )
        payload["status"] = "PASS"
    except BaseException as error:
        payload["failure"] = {"type": type(error).__name__, "message": str(error)[:1000]}
    payload["duration_seconds"] = time.monotonic() - started
    payload["completed_at_utc"] = datetime.now(UTC).isoformat()
    payload["commands"] = [item.to_dict() for item in runner.commands]
    (output / "results.json").write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    source = {
        "schema": "fastsim-phase06b-source/1",
        "repository": str(root),
        "branch": subprocess.check_output(["git", "branch", "--show-current"], cwd=root, text=True).strip(),
        "head": subprocess.run(
            ["git", "rev-parse", "--verify", "HEAD"],
            cwd=root,
            text=True,
            capture_output=True,
            check=False,
        ).stdout.strip()
        or None,
        "git_tree": source_tree,
        "archive": source_archive_record,
        "status": subprocess.check_output(["git", "status", "--short"], cwd=root, text=True).splitlines(),
        "source_files": [
            {"path": str(path.relative_to(root)), "sha256": _sha256(path)} for path in _source_files(root)
        ],
    }
    (output / "source.json").write_text(json.dumps(source, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    source_temporary.cleanup()
    _write_sha256s(output)
    if payload["status"] != "PASS":
        print(json.dumps(payload.get("failure"), sort_keys=True), file=sys.stderr)
        return 1
    print(json.dumps({"status": payload["status"], "duration_seconds": payload["duration_seconds"]}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
