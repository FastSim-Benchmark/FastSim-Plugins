# Mission Blueprint authoring contract

[English](blueprint.md) | [简体中文](blueprint.zh-CN.md)

`mission-blueprint/3` is the only executable Task representation. FastSim freezes
`scenario.behavior.task` as opaque data; Mission owns its validation and scheduling.
The compiler, editor and runtime read the same document. Physical state remains
owned by FastSim's public scene, control, capture and checkpoint services.

## Flat nodes and named outlets

`simulation_wait` waits for committed simulation time without sending controls:

```yaml
brew:
  kind: simulation_wait
  duration_simulation_seconds: 30
  timeout_s: 600
  next:
    success: [press_stop]
```

Duration must be positive and at most 86400 simulation seconds. An explicit
positive wall-clock `timeout_s` is required, bounded by the task's timeout.
The node captures simulation time when dispatched and completes on the first
fresh publication at or beyond that duration. Paused physics adds no time;
publication gaps can delay completion. Public `scene.query` and `observations`
provide evidence; run/generation changes and regressing evidence fail the node.
Subscriptions close on completion, failure, timeout or cancellation. No metric
configuration is needed. Results record start/end/elapsed simulation time,
generation and publication sequences. Dispatcher pause prevents new nodes;
it does not pause physics or an active wait. Serial Action settling permits
interleaved waits. File checkpoint resume defaults to Action-only chains. Explicit
`checkpoint.allow_simulation_wait: true` admits a compiler-proven static serial
Action/wait chain, with boundaries only before Actions. Prefix waits are skipped;
suffix waits retain original durations and timeouts. Waits never change Action,
Motion or payload-prefix accounting. Dynamic state, branches, cycles, concurrency
and subgraphs remain rejected, and original Plan/backend/world identity checks
still apply. Suffix replay does not qualify as a full run.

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
path. Parallel arrivals cannot reuse one slot. Unowned merges are rejected. `match: all` outlets need disjoint downstream regions; joins
are owned by individual outlets, not by an ambiguous set of condition matches.

- `and`: all branches must succeed; failure cancels and drains remaining work.
- `or`: the first successful branch wins; remaining work is cancelled and drained
  before continuation. All failed branches produce failure.
- `all_settled`: wait for all branches to settle, then succeed with their outcomes in the result.

A fork without an explicit join owns and drains its branches with AND semantics.
Use an explicit join to continue after the combined result. `foreach` and subgraph
calls isolate their activation state. `sequence.children` expresses ordered child
flows. Repetition uses explicit return edges; recursive subgraphs are rejected.

## Completion prerequisites and candidate selection

These are Blueprint capabilities, independent of node business logic. Nodes own
when their work succeeds; the graph only observes lifecycle events. All routing
stays in each node's `next`; no separate edge declarations are needed. Existing
AND/OR configurations retain their semantics.

Add `after: [microwave]` only where a node also needs another node's successful
completion. All listed prerequisites must succeed before dispatch, independently
of the incoming control route. A completion is remembered and reusable by any
number of dependents, including deeper fork branches; it is not consumed. Waiting
uses neither physical resource locks nor a dispatch slot. Failure or cancellation
of a prerequisite fails the dependent with `AFTER_DEPENDENCY_FAILED` without
starting its work. A `success` control node with `after` therefore also exposes a
`failure` outlet. This is a historical completion fact, not a live-state predicate
or permission to read another branch's outputs.

A source must be a preceding control ancestor, or the unconditional entry of a
non-competing peer branch of the current/enclosing fork, in the same container.
Optional descendants and competing sibling candidates are rejected. Control and
prerequisite cycles, cross-container references, cross-iteration dependencies,
and dependencies spanning checkpoint restore are rejected. Subgraph calls,
iterations and fork activations do not share stale selection/completion state.

Ordinary nodes (including Actions and scoring nodes) finish their own work and
then forward through `next`, without an extra selection decision. Their existing
success/failure semantics still apply: a scoring node may finish successfully
with a low score, while a failed Action follows its failure route.

Only nodes that confirm a candidate declare `feedback: true`. They own their
release condition and send positive feedback **after successful completion**.
Blueprint does not interpret their business logic. A feedback node must be an
entry of a fork owned by a `mode: choice` join. Its feedback target is inferred
from that ownership; no extra target or event selector is authored. All entries
of a choice fork must be feedback nodes. Elsewhere, omit `feedback` (or use false)
and nodes simply forward after completion.

The first positive feedback locks its branch. Other candidates are cancelled and
drained before the winner forwards. The selected branch then runs to its join;
its later failure remains a failure, with no implicit fallback. A failed feedback
node closes that candidate without selecting. If all candidates fail, choice
fails. Unlike `or`, this decision happens when the feedback entry completes, not
when its entire continuation reaches the join. A feedback entry cannot route a
failure or switch outlet around the decision, and a fork cannot connect directly
to its choice join without a feedback entry.

Starting a node never selects a branch. Concurrent feedback is serialized by the
scheduler so only one branch forwards; `choice.selected` records that decision,
separately from the eventual `fork.decided` result.

For example, the relevant node-local additions are:

```yaml
# Other fields and nodes are in candidate-flow.yaml.
pick_a:
  # ...
  next:
    success: [direct_a, temporary_a]
direct_a:
  # The entry node implements its own release condition.
  feedback: true
  after: [microwave]
  next:
    success: [{node: selected_a, input: direct}]
temporary_a:
  # This entry confirms the temporary-placement candidate.
  feedback: true
  next:
    success: [temporary_place_a]
repick_a:
  # The preceding temporary-place node forwards here.
  after: [microwave]
  next:
    success: [{node: selected_a, input: temporary}]
selected_a:
  kind: join
  mode: choice
  fork: {node: pick_a, port: success}
  inputs: [direct, temporary]
  next:
    success: [place_a]
```

The [complete two-item example](../../examples/blueprint/candidate-flow.yaml)
starts both door detectors together, forks A/B after the fridge entry succeeds,
selects each item independently, reuses the microwave completion for both direct
and temporary routes, and joins both final placements before execution ends.
Its illustrative metric catalog must be adapted to the scene; it is not a
calibrated physical detector or a motion plan.

## Action, Motion and Evaluation

The `action` field contains the standard Action's `type` and core goal. Robot and
gripper targets are explicit Action joint maps; see [minimal Actions](../reference/actions.md).
Physical execution follows **Mission → Action → Motion**. Only `action` nodes may
request physical execution. Standard Actions compile into Motions; authored Motion
lists belong in `type: custom` Actions. Top-level `motion` and `coordinated_motion` nodes fail compilation
with `ACTION_REQUIRED`, including inside sequences, foreach bodies and subgraphs.
The editor offers only Action nodes for physical execution. Existing documents
using removed nodes must be rewritten explicitly; no automatic Action wrapping
or parallel-to-synchronized conversion is performed. `revolute` uses the existing
`revolute_door` Motion and a whole-body QP profile. Complex settings such as a
second-hand target belong in custom Actions. `pose_path` is removed.
Action nodes expose `success` and `failure`. Dispatched branches still respect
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
The total task `limits.timeout_s` defaults to 3600 wall-clock seconds and may be
explicitly configured up to 86400 seconds. Explicit node deadlines cannot exceed
the configured total budget and are bounded by the remaining mission time.
Motion and settling deadlines remain independent; their sequential costs must fit
inside the configured total task budget.

The runtime enforces deadlines, activation/depth limits, physical resource locks,
step/pause/cancel semantics and draining. Unknown physical settlement prevents any
further dispatch, including failure recovery.

## Return edges and explicit checkpoint recovery

A node may route an outlet back to itself or an earlier node. Each visit is a new
invocation with fresh lifecycle state. `retry` and `loop` kinds are removed.
Cycles must have a single entry that dominates their return edges, stay within
the same container and branch, and return only after any owned forks settle.
Return to the fork entry, never directly to its join. Lifecycle dependencies may
not cross cycle rounds. `limits.max_activations` and `limits.timeout_s` bound the
whole execution and are never reset by a return edge or checkpoint restore.

A `checkpoint` node declares `operation: save` or `operation: restore` and a
matching `checkpoint` name in the same graph. Save must succeed on every incoming
path to restore. Each name has exactly one save declaration; revisiting that save
fails with `CHECKPOINT_EXISTS` instead of overwriting the original checkpoint.

Only the **restore node** declares `max_restores`, an integer from 1 to 100000.
It counts attempted calls to restore, including failed calls, across every visit
to that declared node in this execution. A successful restore follows its own
`next.success`; failure follows `next.failure`. After the quota is consumed,
`exhausted` is selected without another physical restore. An unconnected exhausted
outlet ends in failure. `max_restores: 3` therefore allows the first Action execution
plus up to three restored executions. Separate restore nodes own separate quotas.

```yaml
schema: mission-blueprint/3
name: explicit-recovery
entry: save
save:
  kind: checkpoint
  operation: save
  checkpoint: before_move
  next:
    success:
    - move
move:
  kind: action
  action:
    type: move_to_joint_state
    joints:
      joint1: 0.25
    robot: robot_a
  next:
    success:
    - done
    failure:
    - restore
restore:
  kind: checkpoint
  operation: restore
  checkpoint: before_move
  max_restores: 3
  next:
    success:
    - move
    failure:
    - failed
    exhausted:
    - failed
done:
  kind: success
failed:
  kind: fail
  code: RECOVERY_FAILED
```

Restore rewinds physical state through FastSim's public checkpoint service and
restores the saved graph output bindings, attachment selections and emitter-use
bookkeeping. Values produced after save are discarded; saved measurements retain
their historical evidence stamps. The current continuation, inputs, iteration
locals, invocation journal, restore quotas and execution deadlines do not rewind.
Saving and restoring do not serialize or resume arbitrary running branches.

Checkpoint nodes must be outside parallel branches, including branches inside
containers/subgraph calls and concurrent `match: all` outlets. Join the work
first. Mission closes old control/client/solver sessions, invalidates planning,
geometry and navigation caches, reopens control and binds fresh evaluation evidence
to the restored generation. Unknown settlement or interrupted recovery stops all
further dispatch. External effects outside the public checkpoint contract cannot
be rolled back by these nodes.

The Mission manifest declares checkpoint as an optional public service; graphs
that use it require a compatible service during preparation. The evaluation-only
plugin refuses checkpoint nodes. These in-memory checkpoints last for the current
execution and need no `plugins.mission.config.checkpoint` settings. This is distinct
from the restricted file/startup resume described below.

## Migration and startup checkpoint boundaries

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
