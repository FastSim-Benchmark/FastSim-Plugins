from __future__ import annotations

import subprocess
import sys
import tomllib
from pathlib import Path


def test_release_metadata_uses_bounded_optional_server_dependency_trains() -> None:
    project = tomllib.loads((Path(__file__).parents[1] / "pyproject.toml").read_text(encoding="utf-8"))["project"]

    assert project["version"] == "0.2.3"
    assert project["optional-dependencies"]["server"] == [
        "fastsim[kinematics]>=0.1.0a19,<0.2",
        "fastsim-plugin-server[kinematics]>=0.8.3,<0.9",
    ]
    assert project["optional-dependencies"]["test"][1:3] == [
        "fastsim[kinematics]>=0.1.0a19,<0.2",
        "fastsim-plugin-server[kinematics]>=0.8.3,<0.9",
    ]


def test_base_package_import_does_not_require_optional_server_package() -> None:
    source_root = Path(__file__).parents[1] / "src"
    script = f"""
import builtins
import sys

sys.path.insert(0, {str(source_root)!r})
original_import = builtins.__import__

def import_without_optional_server(name, globals=None, locals=None, fromlist=(), level=0):
    if name == 'fastsim_plugin_server' or name.startswith('fastsim_plugin_server.'):
        raise ModuleNotFoundError("optional Server package is intentionally unavailable")
    return original_import(name, globals, locals, fromlist, level)

builtins.__import__ = import_without_optional_server
import fastsim_plugin_mcp.models
import fastsim_plugin_mcp.server
"""
    subprocess.run(
        [sys.executable, "-I", "-c", script],
        check=True,
        cwd=Path(__file__).parents[1],
        capture_output=True,
        text=True,
    )
