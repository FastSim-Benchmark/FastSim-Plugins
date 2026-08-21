#!/usr/bin/env python3
"""Prove that the selected-only sentinel fails when it is actually selected."""

from __future__ import annotations

import argparse
import importlib.util
import json
import os
import sys
import tempfile
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--marker", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if sys.flags.isolated != 1:
        raise AssertionError("broken-selected validator requires Python isolated mode")
    if os.environ.get("PYTHONPATH"):
        raise AssertionError("broken-selected validator forbids PYTHONPATH")
    if args.marker.exists():
        raise AssertionError("broken-selected marker already exists")

    from fastsim.assets import ResourceResolver
    from fastsim.config import ComponentRegistry, ConfigCompiler
    from fastsim.plugins import InstalledPluginRegistry

    with tempfile.TemporaryDirectory(prefix="fastsim-p06b-broken-selected-") as directory:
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
        plan = (
            ConfigCompiler(registry, resolver)
            .compile_mapping(
                {
                    "schema": "fastsim/2",
                    "name": "selected-broken-negative-control",
                    "backend": "pybullet",
                    "scenario": {"scene": {"robots": {"arm": {"use": "robot://test-arm"}}}},
                    "control": {"precedence": ["broken"]},
                    "plugins": {"broken": {"use": "plugin://reference/unselected-broken"}},
                }
            )
            .execution_plan
        )
        selected = InstalledPluginRegistry()
        try:
            selected.load_selected(plan)
        except Exception as error:
            failure_type = type(error).__name__
            failure_message = str(error)
        else:
            failure_type = None
            failure_message = None

    checks = {
        "isolated_mode": sys.flags.isolated == 1,
        "missing_dependency_absent": importlib.util.find_spec("fastsim_p06b_deliberately_missing_optional_dependency")
        is None,
        "selection_failed": failure_type is not None,
        "broken_factory_not_retained_after_failed_import": "fastsim_unselected_broken.factory" not in sys.modules,
        "marker_present": args.marker.is_file(),
        "marker_content_exact": args.marker.read_text(encoding="utf-8") == "selected broken factory was imported\n",
        "registry_remained_empty": selected.identities == (),
    }
    payload = {
        "schema": "fastsim-phase06b-selected-broken-negative/1",
        "passed": all(checks.values()),
        "checks": checks,
        "failure": {"type": failure_type, "message": failure_message},
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    if not payload["passed"]:
        raise AssertionError("selected broken negative control failed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
