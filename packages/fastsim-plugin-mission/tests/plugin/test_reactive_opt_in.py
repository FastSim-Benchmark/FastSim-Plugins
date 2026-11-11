"""Legacy Mission remains usable when importing the reactive module is forbidden."""

from __future__ import annotations

import ast
import json
import os
import subprocess
import sys
from pathlib import Path

import fastsim_plugin_mission


def test_reactive_core_imports_are_confined_to_explicit_io_adapters() -> None:
    reactive = Path(__file__).resolve().parents[2] / "src" / "fastsim_plugin_mission" / "reactive"
    for path in reactive.glob("*.py"):
        for node in ast.walk(ast.parse(path.read_text())):
            modules = (
                [node.module]
                if isinstance(node, ast.ImportFrom)
                else [alias.name for alias in node.names]
                if isinstance(node, ast.Import)
                else []
            )
            if any(name == "fastsim" or (name and name.startswith("fastsim.")) for name in modules):
                assert path.name in {"plugin.py", "fluid_action.py"}, path.name


def test_plain_mission_lifecycle_never_loads_or_starts_reactive_code(tmp_path: Path) -> None:
    package = Path(__file__).resolve().parents[2]
    implementation = Path(fastsim_plugin_mission.__file__).resolve().parents[1]
    environment = dict(os.environ)
    environment["PYTHONPATH"] = os.pathsep.join([str(implementation), str(package), str(package / "test_support")])
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            """
import asyncio
import importlib.abc
import json
import sys

attempted_imports = []
class BlockReactive(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname == 'fastsim_plugin_mission.reactive' or fullname.startswith('fastsim_plugin_mission.reactive.'):
            attempted_imports.append(fullname)
            raise AssertionError('unselected reactive code was imported: ' + fullname)
sys.meta_path.insert(0, BlockReactive())

import fastsim_plugin_mission
from tests.plugin.test_fastsim_contract import (
    _binding,
    _start_executes_behavior_task_as_a_host_owned_worker,
)

created_tasks = []
create_task = asyncio.create_task
def checked_task(coroutine, *args, **kwargs):
    filename = getattr(getattr(coroutine, 'cr_code', None), 'co_filename', '')
    assert '/fastsim_plugin_mission/reactive/' not in filename.replace('\\\\', '/')
    assert 'reactive' not in kwargs.get('name', '')
    created_tasks.append(kwargs.get('name'))
    return create_task(coroutine, *args, **kwargs)
asyncio.create_task = checked_task

factory = fastsim_plugin_mission.plugin_factory()
plain = factory.create(_binding())
assert type(plain) is fastsim_plugin_mission.MissionPlugin
asyncio.run(plain.close())
# The existing lifecycle contract checks the original joint frames, completion
# policy, event order, summary, session cleanup and successful run completion.
asyncio.run(_start_executes_behavior_task_as_a_host_owned_worker())
assert created_tasks
assert not attempted_imports
assert not any(name.startswith('fastsim_plugin_mission.reactive') for name in sys.modules)
print(json.dumps({'legacy_lifecycle_passed': True, 'reactive_import_attempts': attempted_imports}))
""",
        ],
        cwd=tmp_path,
        env=environment,
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    report = json.loads(result.stdout.strip().splitlines()[-1])
    assert report == {"legacy_lifecycle_passed": True, "reactive_import_attempts": []}
