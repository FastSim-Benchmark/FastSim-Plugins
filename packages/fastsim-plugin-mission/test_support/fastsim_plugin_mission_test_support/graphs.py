"""Construct native flat task fixtures from reusable Action and node recipes."""

from tools.migrate_actions import convert_actions
from tools.migrate_blueprint import convert_task


def task_graph(nodes, *, name="fixture", entry="node_entry", **metadata):
    return convert_task({"name": name, "entry": entry, "nodes": nodes, **metadata})


def serial_task(actions):
    return convert_actions(convert_task(actions))


def compile_recipe_graph(document, **kwargs):
    """Migrate historical recipe fixtures explicitly before testing the current compiler."""
    from fastsim_plugin_mission.blueprint.compiler import compile_blueprint

    return compile_blueprint(convert_actions(document), **kwargs)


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


def action_node(motion, *, robot="robot_a", action_type="move_to_joint_state", **fields):
    """Author a real single-step Action for control-flow fixtures."""
    slot = "restore" if action_type == "restore_joint_state" else "move"
    return {
        "kind": "action",
        "action": {"name": "move", "type": action_type, "robot": robot, "motions": {slot: motion}},
        **fields,
    }
