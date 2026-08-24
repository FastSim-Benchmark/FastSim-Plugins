#!/usr/bin/env python3
"""Exercise the optional installed conformance helper in a separate environment."""

from __future__ import annotations

import argparse
import json
import os
import sys
import tempfile
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--distribution", required=True)
    parser.add_argument("--plugin-id", required=True)
    parser.add_argument("--entry-point", required=True)
    parser.add_argument("--entry-point-value", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if sys.flags.isolated != 1:
        raise AssertionError("conformance integration validator requires Python isolated mode")
    if os.environ.get("PYTHONPATH"):
        raise AssertionError("conformance integration validator forbids PYTHONPATH")

    from fastsim.assets import ResourceResolver
    from fastsim.config import ComponentRegistry, ConfigCompiler
    from fastsim.plugins import InstalledPluginRegistry, PluginBinding
    from fastsim_control_source_conformance import (
        InstalledControlSourceSpec,
        run_installed_control_source_conformance,
    )

    with tempfile.TemporaryDirectory(prefix="fastsim-p06b-conformance-integration-") as directory:
        temp = Path(directory)
        resolver = ResourceResolver(trusted_roots=[temp], cache_dir=temp / "cache", offline=True)
        registry = ComponentRegistry()
        registry.load_installed_packages(resolver=resolver)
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
        plan = (
            ConfigCompiler(registry, resolver)
            .compile_mapping(
                {
                    "schema": "fastsim/2",
                    "name": "installed-conformance-integration",
                    "backend": "pybullet",
                    "scenario": scenario,
                    "control": {"precedence": ["source"]},
                    "plugins": {"source": {"use": args.plugin_id}},
                }
            )
            .execution_plan
        )
        binding = PluginBinding.from_plan(plan, "source")
        spec = InstalledControlSourceSpec(
            plugin_id=args.plugin_id,
            plugin_version="0.1.0",
            distribution=args.distribution,
            distribution_version="0.1.0",
            entry_point=args.entry_point,
            entry_point_value=args.entry_point_value,
        )
        if args.distribution == "fastsim-plugin-mission":
            selected = InstalledPluginRegistry()
            selected.load_selected(plan)
            installed = selected.inspect(args.plugin_id)
            descriptor = installed.factory.descriptor
            descriptor_exact = (
                descriptor.plugin_id,
                descriptor.plugin_version,
                descriptor.api_version,
            ) == (args.plugin_id, "0.1.0", "fastsim-plugin-runtime/1")
            checks = {
                "python_311": sys.version_info[:2] == (3, 11),
                "isolated_mode": sys.flags.isolated == 1,
                "selected_exactly_one": selected.identities == (args.plugin_id,),
                "installed_factory_descriptor_exact": descriptor_exact,
            }
            conformance: dict[str, object] = {
                "kind": "service-required-factory",
                "descriptor_exact": descriptor_exact,
            }
        else:
            report = run_installed_control_source_conformance(spec, binding=binding)
            checks = {
                "python_311": sys.version_info[:2] == (3, 11),
                "isolated_mode": sys.flags.isolated == 1,
                "wrapper_conformance_passed": report.passed,
                "wrapper_conformance_exact_17": len(report.results) == 17,
                "selected_only_check_present": report.results[0].code == "selected_only",
            }
            conformance = report.to_dict()
    payload = {
        "schema": "fastsim-phase06b-conformance-integration/1",
        "distribution": args.distribution,
        "plugin_id": args.plugin_id,
        "passed": all(checks.values()),
        "checks": checks,
        "conformance": conformance,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    if not payload["passed"]:
        raise AssertionError("installed conformance integration failed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
