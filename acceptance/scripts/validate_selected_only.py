#!/usr/bin/env python3
"""Prove that an unselected broken entry point is never imported."""

from __future__ import annotations

import argparse
import json
import os
import sys
import tempfile
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--marker", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--plugin-id", required=True)
    parser.add_argument("--entry-point", required=True)
    parser.add_argument("--unselected-entry-point", action="append", default=[])
    parser.add_argument("--unselected-runtime-module", action="append", default=[])
    args = parser.parse_args()
    if sys.flags.isolated != 1:
        raise AssertionError("selected-only validator requires Python isolated mode")
    if os.environ.get("PYTHONPATH"):
        raise AssertionError("selected-only validator forbids PYTHONPATH")
    if args.marker.exists():
        raise AssertionError("selected-only marker already exists")

    from fastsim.assets import ResourceResolver
    from fastsim.config import ComponentRegistry, ConfigCompiler
    from fastsim.plugins import InstalledPluginRegistry, PluginBinding, run_plugin_conformance

    with tempfile.TemporaryDirectory(prefix="fastsim-p06b-selected-") as directory:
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
                "semantics": {"groups": {"arm": ["joint1"]}, "joints": ["joint1"]},
                "variants": {"*": {}},
            },
            stable=True,
        )
        scenario: dict[str, object] = {"scene": {"robots": {"arm": {"use": "robot://test-arm"}}}}
        if args.plugin_id == "plugin://fastsim/mission":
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
                                "joints": {"joint1": 0.0},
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
                    "name": f"selected-only-{args.plugin_id.rsplit('/', 1)[-1]}",
                    "backend": "pybullet",
                    "scenario": scenario,
                    "control": {"precedence": ["policy"]},
                    "plugins": {"policy": {"use": args.plugin_id}},
                }
            )
            .execution_plan
        )
        binding = PluginBinding.from_plan(plan, "policy")
        selected = InstalledPluginRegistry()
        selected.load_selected(plan)
        installed = selected.inspect(args.plugin_id)
        if args.plugin_id == "plugin://fastsim/mission":
            descriptor = installed.factory.descriptor
            conformance_passed = (
                descriptor.plugin_id,
                descriptor.plugin_version,
                descriptor.api_version,
            ) == (args.plugin_id, "0.1.0", "fastsim-plugin-runtime/1")
            selected_only_check = selected.identities == (args.plugin_id,)
            conformance: dict[str, object] = {
                "kind": "service-required-factory",
                "descriptor_exact": conformance_passed,
            }
        else:
            report = run_plugin_conformance(binding=binding, provenance=installed.provenance)
            conformance_passed = report.passed
            selected_only_check = report.results[0].code == "selected_only"
            conformance = report.to_dict()

    checks = {
        "python_311": sys.version_info[:2] == (3, 11),
        "isolated_mode": sys.flags.isolated == 1,
        "registry_selected_exactly_one": selected.identities == (args.plugin_id,),
        "entry_point_exact": installed.entry_point == args.entry_point,
        "conformance_passed": conformance_passed,
        "distribution_selection_selected_only": selected_only_check,
        "selected_factory_loaded": installed.entry_point_value.partition(":")[0] in sys.modules,
        "unselected_factories_not_loaded": all(name not in sys.modules for name in args.unselected_entry_point),
        "unselected_runtime_modules_not_loaded": all(
            name not in sys.modules for name in args.unselected_runtime_module
        ),
        "broken_factory_not_loaded": "fastsim_unselected_broken.factory" not in sys.modules,
        "marker_absent": not args.marker.exists(),
    }
    payload = {
        "schema": "fastsim-phase06b-selected-only/1",
        "plugin_id": args.plugin_id,
        "passed": all(checks.values()),
        "checks": checks,
        "conformance": conformance,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    if not payload["passed"]:
        raise AssertionError("selected-only validation failed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
