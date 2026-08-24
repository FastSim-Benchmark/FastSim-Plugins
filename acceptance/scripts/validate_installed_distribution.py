#!/usr/bin/env python3
"""Black-box checks for one installed P06-B distribution."""

from __future__ import annotations

import argparse
import base64
import csv
import hashlib
import importlib
import importlib.util
import json
import os
import sys
import tempfile
from dataclasses import replace
from importlib import metadata
from pathlib import Path


def _arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--kind", choices=("helper", "conformance", "runtime"), required=True)
    parser.add_argument("--distribution", required=True)
    parser.add_argument("--module", required=True)
    parser.add_argument("--plugin-id")
    parser.add_argument("--entry-point")
    parser.add_argument("--entry-point-value")
    parser.add_argument("--component-value")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--forbidden-root", type=Path, required=True)
    return parser.parse_args()


def _record(checks: list[dict[str, object]], name: str, passed: bool, **details: object) -> None:
    checks.append({"name": name, "passed": passed, "details": details})
    if not passed:
        raise AssertionError(f"installed validation failed: {name}")


def _module_path(module: object) -> Path:
    path = getattr(module, "__file__", None)
    if not isinstance(path, str):
        raise AssertionError("installed module has no file path")
    return Path(path).resolve()


def _entry_points(distribution: metadata.Distribution, group: str) -> tuple[tuple[str, str], ...]:
    return tuple(sorted((item.name, item.value) for item in distribution.entry_points if item.group == group))


def _validate_metadata(
    distribution: metadata.Distribution,
    *,
    distribution_name: str,
    kind: str,
    checks: list[dict[str, object]],
) -> None:
    project_metadata = distribution.metadata
    expected_requirements = ["fastsim==0.1.0a3"]
    if kind == "runtime":
        expected_requirements.append("fastsim-control-producer-kit==0.1.0")
    if distribution_name == "fastsim-plugin-mission":
        expected_requirements.append("PyYAML<7,>=6.0")
    license_value = project_metadata.get("License-Expression") or project_metadata.get("License")
    _record(checks, "metadata.name.exact", project_metadata.get("Name") == distribution_name)
    _record(checks, "metadata.version.exact", project_metadata.get("Version") == "0.1.0")
    _record(checks, "metadata.requires_python.exact", project_metadata.get("Requires-Python") == "<3.13,>=3.11")
    _record(checks, "metadata.license.exact", license_value == "LicenseRef-Pending", actual=license_value)
    _record(
        checks,
        "metadata.author.exact",
        project_metadata.get("Author-email") == "Hofee <lexhofee@gmail.com>",
        actual=project_metadata.get("Author-email"),
    )
    _record(
        checks,
        "metadata.requirements.exact",
        sorted(distribution.requires or ()) == sorted(expected_requirements),
        actual=distribution.requires,
    )


def _validate_record(
    distribution: metadata.Distribution,
    checks: list[dict[str, object]],
    *,
    module_name: str,
) -> tuple[Path, tuple[str, ...]]:
    site_root = Path(distribution.locate_file("")).resolve()
    files = tuple(distribution.files or ())
    record_candidates = tuple(path for path in files if str(path).endswith(".dist-info/RECORD"))
    _record(checks, "record.present_once", len(record_candidates) == 1, count=len(record_candidates))
    record_path = Path(distribution.locate_file(record_candidates[0])).resolve()
    with record_path.open(newline="", encoding="utf-8") as handle:
        rows = tuple(csv.reader(handle))
    row_paths = tuple(row[0] for row in rows if len(row) == 3)
    _record(checks, "record.rows_well_formed", len(rows) == len(row_paths) and len(set(row_paths)) == len(row_paths))
    _record(checks, "record.inventory_exact", set(row_paths) == {str(path) for path in files})
    hash_failures: list[str] = []
    size_failures: list[str] = []
    unsafe_paths: list[str] = []
    missing_paths: list[str] = []
    for relative, encoded_hash, encoded_size in rows:
        installed = (site_root / relative).resolve()
        if not installed.is_relative_to(site_root):
            unsafe_paths.append(relative)
            continue
        if not installed.is_file():
            missing_paths.append(relative)
            continue
        data = installed.read_bytes()
        if encoded_hash:
            algorithm, separator, expected = encoded_hash.partition("=")
            if separator != "=" or algorithm != "sha256":
                hash_failures.append(relative)
            else:
                actual = base64.urlsafe_b64encode(hashlib.sha256(data).digest()).rstrip(b"=").decode("ascii")
                if actual != expected:
                    hash_failures.append(relative)
        if encoded_size and len(data) != int(encoded_size):
            size_failures.append(relative)
    _record(checks, "record.paths.safe", not unsafe_paths, paths=unsafe_paths)
    _record(checks, "record.files.present", not missing_paths, paths=missing_paths)
    _record(checks, "record.hashes.valid", not hash_failures, paths=hash_failures)
    _record(checks, "record.sizes.valid", not size_failures, paths=size_failures)
    distribution_prefix = distribution.metadata["Name"].replace("-", "_")
    allowed_prefixes = (f"{module_name}/", f"{distribution_prefix}-0.1.0.dist-info/")
    foreign_paths = tuple(path for path in row_paths if not path.startswith(allowed_prefixes))
    _record(checks, "record.package_scope.exact", not foreign_paths, paths=foreign_paths)
    return site_root, tuple(sorted(row_paths))


def _runtime_validation(args: argparse.Namespace, module: object, checks: list[dict[str, object]]) -> None:
    import yaml
    from fastsim.assets import ResourceResolver
    from fastsim.config import ComponentRegistry, ConfigCompiler
    from fastsim.plan import freeze, thaw
    from fastsim.plugins import InstalledPluginRegistry, PluginBinding, run_plugin_conformance

    if not all(
        isinstance(getattr(args, name), str) and getattr(args, name)
        for name in (
            "plugin_id",
            "entry_point",
            "entry_point_value",
            "component_value",
        )
    ):
        raise AssertionError("runtime validation arguments are incomplete")
    distribution = metadata.distribution(args.distribution)
    expected_component = ((args.entry_point, args.component_value),)
    expected_plugin = ((args.entry_point, args.entry_point_value),)
    _record(
        checks,
        "entry_points.components.exact",
        _entry_points(distribution, "fastsim.components") == expected_component,
    )
    _record(checks, "entry_points.plugins.exact", _entry_points(distribution, "fastsim.plugins") == expected_plugin)
    _record(checks, "entry_points.scripts.absent", not _entry_points(distribution, "console_scripts"))

    with tempfile.TemporaryDirectory(prefix="fastsim-p06b-validator-") as directory:
        temp = Path(directory)
        resolver = ResourceResolver(trusted_roots=[temp], cache_dir=temp / "cache", offline=True)
        registry = ComponentRegistry()
        registry.load_installed_packages(resolver=resolver)
        manifest = registry.resolve(args.plugin_id, "pybullet").manifest
        runtime = thaw(manifest.semantics)["plugin"]["runtime"]
        expected_runtime = {
            "api_version": "fastsim-plugin-runtime/1",
            "distribution": args.distribution,
            "distribution_version": "0.1.0",
            "entry_point": args.entry_point,
            "value": args.entry_point_value,
        }
        _record(checks, "component.runtime_provenance.exact", runtime == expected_runtime, actual=runtime)
        registry.register(
            {
                "schema": "fastsim-component/1",
                "id": "robot://test-arm",
                "version": "1.0.0",
                "kind": "robot",
                "semantics": {"groups": {"arm": ["joint1", "joint2"]}, "joints": ["joint1", "joint2"]},
                "variants": {"*": {}},
            },
            stable=True,
        )
        scenario: dict[str, object] = {"scene": {"robots": {"arm": {"use": "robot://test-arm"}}}}
        if args.distribution == "fastsim-plugin-mission":
            scenario["behavior"] = {
                "task": [
                    {
                        "name": "close",
                        "type": "grasp",
                        "robot": "arm",
                        "motions": {
                            "close": {
                                "kind": "joints",
                                "arm": "arm",
                                "joints": {"joint1": 0.0, "joint2": 0.0},
                            }
                        },
                    }
                ]
            }
        authoring = {
            "schema": "fastsim/2",
            "name": "installed-package-validation",
            "backend": "pybullet",
            "scenario": scenario,
            "control": {"precedence": ["source"]},
            "plugins": {"source": {"use": args.plugin_id}},
        }
        authoring_path = temp / "run.yaml"
        authoring_path.write_text(yaml.safe_dump(authoring, sort_keys=False), encoding="utf-8")
        compiler = ConfigCompiler(registry, resolver)
        compiled = compiler.compile_file(authoring_path)
        first_lock = compiled.write_lock(temp / "run.lock.yaml")
        repeated = compiler.compile_file(authoring_path)
        second_lock = repeated.write_lock(temp / "run.repeated.lock.yaml")
        _record(
            checks,
            "compile_and_lock.deterministic",
            compiled.execution_plan.to_dict(portable=True) == repeated.execution_plan.to_dict(portable=True)
            and first_lock.read_bytes() == second_lock.read_bytes(),
        )
        plan = repeated.execution_plan
        binding = PluginBinding.from_plan(plan, "source")
        plugin_component = next(component for component in plan.components if component.identity == args.plugin_id)
        negative_values = {
            "distribution": "other-package",
            "distribution_version": "9.9.9",
            "entry_point": "other.entry",
            "value": "other_factory:plugin_factory",
            "api_version": "fastsim-plugin-runtime/2",
        }
        negative_results: dict[str, dict[str, object]] = {}
        factory_module = args.entry_point_value.partition(":")[0]
        if factory_module in sys.modules:
            raise AssertionError("runtime factory loaded before provenance negative matrix")
        for field, value in negative_values.items():
            semantics = thaw(plugin_component.semantics)
            semantics["plugin"]["runtime"][field] = value
            changed_component = replace(plugin_component, semantics=freeze(semantics))
            changed_plan = replace(
                plan,
                components=tuple(
                    changed_component if component is plugin_component else component for component in plan.components
                ),
            )
            try:
                InstalledPluginRegistry().load_selected(changed_plan)
            except Exception as error:
                rejected = True
                failure_type = type(error).__name__
            else:
                rejected = False
                failure_type = None
            negative_results[field] = {
                "rejected": rejected,
                "factory_not_loaded": factory_module not in sys.modules,
                "failure_type": failure_type,
            }
        _record(
            checks,
            "runtime_provenance.negative_matrix",
            all(
                bool(result["rejected"]) and bool(result["factory_not_loaded"]) for result in negative_results.values()
            ),
            results=negative_results,
        )
        selected = InstalledPluginRegistry()
        selected.load_selected(plan)
        installed = selected.inspect(args.plugin_id)
        _record(
            checks,
            "selected_factory.provenance.exact",
            (
                installed.distribution,
                installed.distribution_version,
                installed.entry_point,
                installed.entry_point_value,
                installed.api_version,
            )
            == (
                args.distribution,
                "0.1.0",
                args.entry_point,
                args.entry_point_value,
                "fastsim-plugin-runtime/1",
            ),
        )
        if args.distribution == "fastsim-plugin-mission":
            factory = installed.factory
            descriptor = factory.descriptor
            _record(
                checks,
                "mission.factory_descriptor.exact",
                (descriptor.plugin_id, descriptor.plugin_version, descriptor.api_version)
                == (args.plugin_id, "0.1.0", "fastsim-plugin-runtime/1"),
            )
        else:
            report = run_plugin_conformance(binding=binding, provenance=installed.provenance)
            _record(
                checks,
                "public_conformance.passed",
                report.passed and len(report.results) == 17,
                report=report.to_dict(),
            )
    loaded = importlib.import_module(args.entry_point_value.partition(":")[0])
    _record(checks, "factory.module.installed", "site-packages" in _module_path(loaded).parts)
    if args.distribution == "fastsim-plugin-model":
        absent = all(importlib.util.find_spec(name) is None for name in ("onnxruntime", "torch"))
        unloaded = all(name not in sys.modules for name in ("onnxruntime", "torch"))
        _record(checks, "model.optional_dependencies.absent_and_unloaded", absent and unloaded)
    if args.distribution == "fastsim-plugin-teleop":
        names = ("hid", "pyspacemouse", "spnav")
        absent = all(importlib.util.find_spec(name) is None for name in names)
        unloaded = all(name not in sys.modules for name in names)
        _record(checks, "teleop.hardware_dependencies.absent_and_unloaded", absent and unloaded)


def main() -> int:
    args = _arguments()
    checks: list[dict[str, object]] = []
    _record(checks, "environment.isolated_mode", sys.flags.isolated == 1, isolated=sys.flags.isolated)
    _record(checks, "environment.python_311", sys.version_info[:2] == (3, 11), version=sys.version)
    _record(checks, "environment.pythonpath_absent", not os.environ.get("PYTHONPATH"))
    distribution = metadata.distribution(args.distribution)
    _record(checks, "distribution.version", distribution.version == "0.1.0", version=distribution.version)
    _validate_metadata(distribution, distribution_name=args.distribution, kind=args.kind, checks=checks)
    site_root, record_paths = _validate_record(distribution, checks, module_name=args.module)
    module = importlib.import_module(args.module)
    module_path = _module_path(module)
    forbidden_root = args.forbidden_root.resolve()
    _record(checks, "module.installed", "site-packages" in module_path.parts, path=str(module_path))
    _record(checks, "module.outside_source", not module_path.is_relative_to(forbidden_root), path=str(module_path))
    if args.kind == "runtime":
        _runtime_validation(args, module, checks)
    else:
        _record(checks, "entry_points.components.absent", not _entry_points(distribution, "fastsim.components"))
        _record(checks, "entry_points.plugins.absent", not _entry_points(distribution, "fastsim.plugins"))
        _record(checks, "entry_points.scripts.absent", not _entry_points(distribution, "console_scripts"))
        if args.kind == "helper":
            lifecycle = module.ProducerLifecycle()
            lifecycle.prepared()
            lifecycle.started()
            lifecycle.stopped()
            lifecycle.closed()
            _record(checks, "helper.lifecycle.usable", lifecycle.snapshot.state.value == "closed")
        else:
            spec = module.InstalledControlSourceSpec(
                plugin_id="plugin://reference/conformance-target",
                plugin_version="0.1.0",
                distribution="reference-conformance-target",
                distribution_version="0.1.0",
                entry_point="reference.conformance_target",
                entry_point_value="reference_conformance_target:plugin_factory",
            )
            binding = module.make_control_source_binding(spec, manifest_sha256="a" * 64)
            _record(checks, "conformance.binding.usable", binding.plugin_id == spec.plugin_id)
    payload = {
        "schema": "fastsim-phase06b-installed-distribution/1",
        "distribution": args.distribution,
        "kind": args.kind,
        "passed": all(bool(item["passed"]) for item in checks),
        "checks": checks,
        "site_root": str(site_root),
        "record_paths": list(record_paths),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
