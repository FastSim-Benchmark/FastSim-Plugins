"""Validated static task coverage over an authored control DAG.

This is semantic enumeration, never a replacement for the runtime scheduler.
Alternative paths may differ only by non-gripper joint adjustments. Parallel
arms require explicit disjoint joint/effect resources; unknown ownership is not
linearized into an invented order.
"""
from collections.abc import Mapping
import heapq


def declared_gripper_joints(source):
    """The non-recursive part of declared_grippers' explicit opening contract."""
    from .source_actions import semantic_settings

    result = set()
    for binding in semantic_settings(source).get("gripper_bindings", ()):
        if isinstance(binding, Mapping) and isinstance(binding.get("joint"), str):
            result.add(binding["joint"])
    return result


def ordered_action_nodes(task, *, robot_bindings=None, gripper_joints=()):
    return analyze_control_dag(task, robot_bindings=robot_bindings, gripper_joints=gripper_joints)["action_order"]


def analyze_control_dag(task, *, robot_bindings=None, gripper_joints=()):
    if not isinstance(task, Mapping):
        raise ValueError("Source task must be a mapping")
    nodes = {k: v for k, v in task.items() if isinstance(v, Mapping) and "kind" in v}
    if not nodes or task.get("entry") not in nodes:
        raise ValueError("Source control graph needs an existing entry")
    allowed = {"action", "evaluation", "success", "fail", "join", "fork", "simulation_wait"}
    if any(v["kind"] not in allowed for v in nodes.values()):
        raise ValueError("Unsupported source control node kind")
    if any(v["kind"] == "simulation_wait" for v in nodes.values()):
        # A native wait has no robot/object effect. Preserve its control edges
        # while enumerating authored actions, and use the runtime compiler's
        # strict field/time validation rather than silently dropping a node.
        from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
        compile_blueprint(task)
    rank = {key: i for i, key in enumerate(nodes)}
    edges, outgoing, incoming = [], {k: [] for k in nodes}, {k: [] for k in nodes}
    for key, node in nodes.items():
        if node["kind"] == "evaluation" and node.get("mode", "check") not in {"check", "await"}:
            raise ValueError("Unsupported source evaluation control mode: " + key)
        ports = node.get("next", {})
        if not isinstance(ports, Mapping):
            raise ValueError("Source control next must be a port mapping")
        for port, targets in ports.items():
            if not isinstance(port, str) or not port or not isinstance(targets, (list, tuple)):
                raise ValueError("Source control port targets must be a list")
            for target in targets:
                if isinstance(target, str):
                    dest, slot = target, None
                elif isinstance(target, Mapping) and set(target) <= {"node", "input"} and "node" in target:
                    dest, slot = target["node"], target.get("input")
                else:
                    raise ValueError("Invalid source control edge")
                if (not isinstance(dest, str) or not dest
                        or slot is not None and (not isinstance(slot, str) or not slot)):
                    raise ValueError("Source control edges require string node/input identities")
                if dest not in nodes:
                    raise ValueError("Dangling source task edge: " + str(dest))
                if slot is not None and (nodes[dest]["kind"] != "join" or slot not in nodes[dest].get("inputs", ())):
                    raise ValueError("Source join edge has an undeclared input: " + str(dest))
                edge = (key, str(port), dest, slot)
                if edge in edges:
                    raise ValueError("Duplicate source control edge")
                edges.append(edge); outgoing[key].append(dest); incoming[dest].append(key)
    reachable, pending = set(), [task["entry"]]
    while pending:
        key = pending.pop()
        if key not in reachable:
            reachable.add(key); pending.extend(outgoing[key])
    if reachable != set(nodes):
        raise ValueError("Unreachable source task nodes: " + ", ".join(sorted(set(nodes)-reachable)))
    degree = {k: len(incoming[k]) for k in nodes}
    ready = [(rank[k], k) for k, value in degree.items() if value == 0]; heapq.heapify(ready)
    order = []
    while ready:
        _, key = heapq.heappop(ready); order.append(key)
        for dest in outgoing[key]:
            degree[dest] -= 1
            if degree[dest] == 0:
                heapq.heappush(ready, (rank[dest], dest))
    if len(order) != len(nodes):
        raise ValueError("Cyclic source task requires an explicit activation binding")
    descendants, postdominators = {}, {}
    for key in reversed(order):
        descendants[key] = {key}.union(*(descendants[v] for v in outgoing[key]))
        postdominators[key] = {key} | (set.intersection(*(postdominators[v] for v in outgoing[key]))
                                      if outgoing[key] else set())
    bindings = robot_bindings or {}
    grippers = set(gripper_joints)
    for node in nodes.values():
        a = node.get("action", {})
        if a.get("type") in {"pick", "place", "pick_and_place"}:
            for values in a.get("gripper", {}).values():
                if isinstance(values, Mapping):
                    grippers.update(values)
        if a.get("type") == "release":
            grippers.update(a.get("joints", {}))
        for motion in a.get("motions", ()):
            # This is the same retained legacy declaration accepted by
            # declared_grippers, not a general open/close label heuristic.
            if (motion.get("kind") == "joints" and motion.get("name") == "open"
                    and not motion.get("solver_profile") and len(motion.get("joints", {})) == 1):
                grippers.update(motion["joints"])

    def owner(alias):
        return bindings.get(alias, alias)

    def resources(action):
        kind = action.get("type")
        robot = owner(action.get("robot"))
        if kind in {"move_to_joint_state", "grasp", "release"} and action.get("joints"):
            return {("joint", robot, joint) for joint in action["joints"]}
        if kind == "custom":
            result = set()
            for motion in action.get("motions", ()):
                if motion.get("kind") == "joints" and motion.get("joints"):
                    result.update(("joint", owner(motion.get("robot", action.get("robot"))), joint)
                                  for joint in motion["joints"])
                elif motion.get("kind") == "fluid" and motion.get("emitter"):
                    result.add(("fluid", str(motion["emitter"])))
                else:
                    return None
            return result or None
        return None

    def adjustment(key):
        if nodes[key]["kind"] != "action":
            return True
        values = resources(nodes[key]["action"])
        return (values is not None and all(v[0] == "joint" and v[-1] not in grippers for v in values)
                and nodes[key]["action"].get("type") in {"move_to_joint_state", "custom"})

    def region(start, stop):
        seen, pending = set(), [start]
        while pending:
            key = pending.pop()
            if key != stop and key not in seen:
                seen.add(key); pending.extend(outgoing[key])
        return seen

    joins = {}
    for key, node in nodes.items():
        if node["kind"] != "join":
            continue
        fork, inputs = node.get("fork", {}), node.get("inputs", ())
        if (node.get("mode") != "and" or not isinstance(fork, Mapping)
                or fork.get("node") not in nodes or fork.get("port") is None
                or not isinstance(inputs, (list, tuple)) or not inputs or len(set(inputs)) != len(inputs)):
            raise ValueError("Source join needs an explicit and/fork/input contract: " + key)
        actual = [e[3] for e in edges if e[2] == key]
        if set(actual) != set(inputs) or any(v is None for v in actual):
            raise ValueError("Source join inputs are incomplete: " + key)
        identity = fork["node"], fork["port"]
        if identity in joins:
            raise ValueError("Multiple joins for one source fork port")
        joins[identity] = key
    decisions = []
    for key, node in nodes.items():
        ports = node.get("next", {})
        starts = list(dict.fromkeys(outgoing[key]))
        if len(starts) <= 1:
            continue
        if node["kind"] in {"success", "fork"}:
            if len(ports) != 1:
                raise ValueError("Parallel source fork must declare one port")
            port = next(iter(ports)); join = joins.get((key, port))
            if join is None or any(join not in postdominators[s] for s in starts):
                raise ValueError("Parallel source control needs a declared reconverging join")
            groups = [region(s, join) for s in starts]
            if any(groups[i] & groups[j] for i in range(len(groups)) for j in range(i)):
                raise ValueError("Parallel source branches merge before their declared join")
            used = set()
            for group in groups:
                values = set()
                for event in group:
                    if nodes[event]["kind"] == "action":
                        current = resources(nodes[event]["action"])
                        if current is None:
                            raise ValueError("Parallel source motion needs explicit disjoint joint/effect resources")
                        values.update(current)
                if used & values:
                    raise ValueError("Parallel source branches control overlapping resources")
                used.update(values)
            decisions.append(dict(node_id=key, mode="parallel_disjoint_resources", join=join))
        else:
            if any(len(v) > 1 for v in ports.values()):
                raise ValueError("Alternative source control must name one target per port")
            common = set.intersection(*(postdominators[s] for s in starts))
            if not common:
                raise ValueError("Alternative source branches need a common continuation")
            # Earliest common node in a topological order is the unique merge;
            # ordering incomparable adjustments never supplies task semantics.
            join = next(v for v in order if v in common)
            if any(not adjustment(v) for s in starts for v in region(s, join)):
                raise ValueError("Alternative source branches contain ambiguous semantic actions")
            conditional = set().union(*(region(s, join) for s in starts))
            decisions.append(dict(node_id=key, mode="equivalent_tasks_with_joint_adjustments", join=join,
                                  conditional_action_nodes=tuple(k for k in order
                                      if k in conditional and nodes[k]["kind"] == "action")))
    return dict(schema="mission-source-control-dag/1", action_order=tuple(k for k in order if nodes[k]["kind"] == "action"),
                node_order=tuple(order), node_count=len(nodes), edge_count=len(edges), decisions=decisions,
                edges=tuple(dict(source=s, port=p, target=t, input=i) for s, p, t, i in edges),
                runtime_llm_required=False)
