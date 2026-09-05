"""Browser acceptance fixture using the real HTTP bridge and Mission dispatcher.

The graph contains only control nodes; this fixture makes no physical-simulation
claim. The bootstrap URL stays on the parent process's private stdout pipe.
"""

from __future__ import annotations

import asyncio
import json
import sys
from contextlib import suppress
from pathlib import Path

from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.blueprint.control import ControlIdentity, MissionControlServer
from fastsim_plugin_mission.blueprint.editor_server import EditorServer
from fastsim_plugin_mission.blueprint.runtime import BlueprintRuntime


class NoLeaves:
    def resources(self, node, config):
        raise AssertionError("This browser fixture contains no physical leaves")

    async def execute(self, node, config, invocation_id):
        raise AssertionError("This browser fixture contains no physical leaves")


async def main() -> None:
    root = Path(sys.argv[1])
    workspace, runs = root / "workspace", root / "runs"
    workspace.mkdir()
    runs.mkdir()
    graph = compile_blueprint(
        {
            "schema": "mission-blueprint/1",
            "name": "browser-dispatch",
            "entry": "main",
            "nodes": {
                "main": {"kind": "sequence", "children": ["first", "last"]},
                "first": {"kind": "success"},
                "last": {"kind": "success"},
            },
        }
    )
    identity = ControlIdentity("browser-run", "mission", "a" * 64, graph.digest, "browser-execution")
    runtime = BlueprintRuntime(graph, NoLeaves(), identity)
    await runtime.command("fixture-pause", runtime.revision, "pause_dispatch", {})
    control = MissionControlServer(runtime, runs / "browser-execution" / "control.sock")
    bridge = EditorServer(workspace, runs, assets=Path(__file__).resolve().parents[2] / "dist")
    task = None
    try:
        await control.start()
        task = asyncio.create_task(runtime.run())
        url = await bridge.start()
        print(
            json.dumps(
                {"url": url, "control": {
                    "identity": identity.to_dict(), "socket_path": "browser-execution/control.sock",
                }}
            ),
            flush=True,
        )
        await asyncio.Event().wait()
    finally:
        if task is not None:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        await control.close()
        await bridge.close()


if __name__ == "__main__":
    with suppress(KeyboardInterrupt):
        asyncio.run(main())
