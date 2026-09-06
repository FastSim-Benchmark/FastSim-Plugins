"""Construct native flat task fixtures from reusable Action and node recipes."""

from tools.migrate_blueprint import convert_task


def task_graph(nodes, *, name="fixture", entry="node_entry", **metadata):
    return convert_task({"name": name, "entry": entry, "nodes": nodes, **metadata})


def serial_task(actions):
    return convert_task(actions)


async def execute_action_recipes(plugin, admitted):
    """Exercise recipe internals with compiler-proven sequential Action leaves."""
    assert admitted.blueprint.linear_action_nodes() == tuple(entry.node_id for entry in admitted.entries)
    motion_count = 0
    try:
        for entry in admitted.entries:
            motion_count += await plugin._execute_action(entry, entry.unit, entry.ordinal)
    finally:
        await plugin._close_plugin_client()
    from fastsim_plugin_mission.plugin import MissionExecutionSummary

    return MissionExecutionSummary(action_count=len(admitted.entries), motion_count=motion_count)
