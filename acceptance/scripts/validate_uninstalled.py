#!/usr/bin/env python3
"""Verify one distribution and import package are absent after uninstall."""

from __future__ import annotations

import argparse
import importlib.util
import json
import os
import sys
from importlib import metadata
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--distribution", required=True)
    parser.add_argument("--module", required=True)
    parser.add_argument("--installed-report", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if sys.flags.isolated != 1:
        raise AssertionError("uninstall validator requires Python isolated mode")
    if os.environ.get("PYTHONPATH"):
        raise AssertionError("uninstall validator forbids PYTHONPATH")
    try:
        metadata.distribution(args.distribution)
    except metadata.PackageNotFoundError:
        metadata_absent = True
    else:
        metadata_absent = False
    importlib.invalidate_caches()
    module_absent = importlib.util.find_spec(args.module) is None
    installed = json.loads(args.installed_report.read_text(encoding="utf-8"))
    site_root = Path(installed["site_root"]).resolve()
    record_residue = tuple(
        relative for relative in installed["record_paths"] if (site_root / relative).resolve().exists()
    )
    module_residue = tuple(sorted(str(path.relative_to(site_root)) for path in site_root.glob(f"{args.module}*")))
    normalized = args.distribution.replace("-", "_")
    metadata_residue = tuple(sorted(str(path.relative_to(site_root)) for path in site_root.glob(f"{normalized}-*")))
    installed_entry_points = tuple(
        item
        for group in ("fastsim.components", "fastsim.plugins", "console_scripts")
        for item in metadata.entry_points(group=group)
    )
    entry_point_residue = tuple(
        sorted(
            (item.group, item.name, item.value)
            for item in installed_entry_points
            if item.value.partition(":")[0] == args.module or item.value.partition(":")[0].startswith(f"{args.module}.")
        )
    )
    payload = {
        "schema": "fastsim-phase06b-uninstall/1",
        "distribution": args.distribution,
        "passed": metadata_absent
        and module_absent
        and not record_residue
        and not module_residue
        and not metadata_residue
        and not entry_point_residue,
        "isolated_mode": sys.flags.isolated == 1,
        "metadata_absent": metadata_absent,
        "module_absent": module_absent,
        "record_residue": record_residue,
        "module_residue": module_residue,
        "metadata_residue": metadata_residue,
        "entry_point_residue": entry_point_residue,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    if not payload["passed"]:
        raise AssertionError("uninstall validation failed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
