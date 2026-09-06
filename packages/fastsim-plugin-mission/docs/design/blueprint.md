# Mission Blueprint authoring contract

[English](blueprint.md) | [简体中文](blueprint.zh-CN.md)

`mission-blueprint/3` is the only executable Task representation. FastSim freezes
`scenario.behavior.task` as opaque data; Mission owns its validation and scheduling.
The compiler, editor and runtime read the same document. Physical state remains
owned by FastSim's public scene, control, capture and checkpoint services.

## Flat nodes and named outlets

Nodes are keyed directly under `task`. Reserved metadata keys are `schema`, `name`,
`entry`, `inputs`, `outputs`, `limits` and `subgraphs`. Node IDs use
`[A-Za-z_][A-Za-z0-9_-]{0,127}` and cannot use metadata names. Subgraph definitions
have the same flat structure, with `entry` and local node IDs.

Each node declares its outgoing routes in `next`. An outlet maps to a nonempty
list of targets. Every target on an activated outlet is dispatched concurrently;
one target expresses ordinary sequential continuation. Missing outlets terminate
that path with its current outcome. `next: {}` is allowed. Empty target lists,
duplicate targets, undeclared outlets and missing nodes are rejected. There is no
`nodes` wrapper, `edges` collection, `on_success` or `on_failure` field.

```yaml
schema: mission-blueprint/3
name: route-and-join
entry: route
inputs:
  available: {type: boolean, default: true}
route:
  kind: switch
  match: first
  cases:
    - port: ready
      when: {input: available}
  default: unavailable
  next:
    ready: [left, right]
    unavailable: [failed]
left:
  kind: success
  next:
    success: [{node: joined, input: left}]
right:
  kind: success
  next:
    success: [{node: joined, input: right}]
joined:
  kind: join
  mode: and
  fork: {node: route, port: ready}
  inputs: [left, right]
  next:
    success: [done]
    failure: [failed]
done:
  kind: success
failed:
  kind: fail
  code: UNAVAILABLE
  message: Required resources are unavailable
```

`done` and `failed` are ordinary node IDs. `kind: success` produces a successful
outcome; `kind: fail` produces an explicit error code and optional message. They
can terminate a branch or forward through their own `next`. Only the root Mission
ends the Run, after all owned work and cleanup have settled.

## Logic and joins

`switch.cases` is an ordered list of `{port, when}`. Conditions use typed boolean
bindings: a literal, `{input: name}`, or `{from: {node: id, output: passed}}`.
`match: first` selects the first matching case; `match: all` activates every
matching outlet. `default` is selected only when none match. Case/default names
are arbitrary identifiers, distinct from each other and the reserved failure
outlet. Resolution errors use `failure`. Complex routing is composed with logic
nodes, rather than embedded in an Action's physical recipe.

Multiple targets on one outlet form a fork. A `join` names that exact fork and
its input slots. Each branch tail connects with `{node: join_id, input: slot}`.
Recovery stays in its branch and can arrive at the same slot through an exclusive
path. Parallel arrivals cannot reuse one slot. Unowned merges and direct control
cycles are rejected. `match: all` outlets need disjoint downstream regions; joins
are owned by individual outlets, not by an ambiguous set of condition matches.

- `and`: all branches must succeed; failure cancels and drains remaining work.
- `or`: the first successful branch wins; remaining work is cancelled and drained
  before continuation. All failed branches produce failure.
- `all_settled`: wait for all branches to settle, then succeed with their outcomes in the result.

A fork without an explicit join owns and drains its branches with AND semantics.
Use an explicit join to continue after the combined result. Retry, loop, foreach
and subgraph nodes bound repeated work and isolate their activation state.
`sequence.children` remains a logic-node operation for ordered child flows.
There is no implicit retry, unbounded loop or recursive subgraph.

## Action, Motion and Evaluation

An `action` node carries the existing Action payload in `action`, preserving its
fixed Motion recipe and parameters. A `motion` node carries `robot` and `motion`;
`coordinated_motion` submits 2–16 disjoint direct JointMotions in one control chunk.
These nodes expose `success` and `failure`. Dispatched branches still respect
resource reservations: shared physical joints, solver profiles and effect objects
serialize conflicting work.

Evaluation nodes refer to the independent `scenario.evaluation` metric catalog:
`measure` returns a valid measurement even when its pass predicate is false;
`check` takes one pass/fail sample; `await` waits for stable passing evidence;
`maintain` monitors coverage until its deadline or explicit stop relation.
A missing/invalid measurement is an error. `ready_after` waits for subscription
readiness, and `stop_when` refers to a peer's logical completion, never an inferred
physical tick. Reports and execution success remain independent.

Inputs, exported outputs and scalar parameter bindings are typed. A branch cannot
read another concurrently running branch's partial outputs. The compiler validates
reachability, ownership, data availability, lifecycle dependencies and budgets.
The runtime enforces deadlines, activation/depth limits, physical resource locks,
step/pause/cancel semantics and draining. Unknown physical settlement prevents any
further dispatch, including failure recovery.

## Migration and checkpoint boundaries

Old Action lists, Blueprint versions 1/2 and old continuation fields are rejected
at every authoring entry. `tools/migrate_blueprint.py SOURCE DESTINATION` is an
explicit offline conversion utility; it is never called by the runtime and will
not overwrite the destination. Review converted routes and rebuild the FastSim
Plan and physical checkpoints. Layout and execution records remain separate files.

`plugins.mission.config.checkpoint.before_node` names an Action node. Checkpoint
resume is supported only when compilation proves a single success-only path of
fixed Action nodes, without inputs, exports, bindings, lifecycle dependencies or
subgraphs. Restore identity must match the public initial checkpoint event; the
prefix rebuilds the admitted cuRobo attachment selection and execution counters.
General parallel/conditional graph snapshots still need workflow state and are
rejected, rather than pretending that skipping nodes restores that state.

Validate without starting a simulator:

```bash
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/single-robot-parts.yaml --json
```

Offline validation does not certify assets, physical reachability, collision safety
or simulator execution. Earlier [native acceptance](blueprint-native-acceptance.md)
records describe the versions and physical cases actually tested, not new-schema
end-to-end validation.
