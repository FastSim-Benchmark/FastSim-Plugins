# Independent Evaluation and a uniform execution graph

[English](blueprint-evaluation-control.md) | [简体中文](blueprint-evaluation-control.zh-CN.md)

Status: `mission-blueprint/2` has a versioned compiler, execution scheduler and
graphical editor. Action, Motion and Evaluation share a control interface; graph
structure expresses sequence, branching, concurrency and joins. This document
describes the current v2 contract. `mission-blueprint/1` and the
[evaluation-only v1 example](../../examples/blueprint/evaluation-only.yaml) retain
their semantics. Checkpoint work remains deferred at the user's request; this
feature does not depend on initial dispatch pause configuration.

## 1. One graph model, three peer capabilities

Each work node has an input and two control outputs: `success` and `failure`.
Action/Motion success means its own execution and necessary settlement succeeded,
without adding a business assessment of placement or object state. Evaluation
computes an independent metric and selects an output according to its checking
mode. Any of these types can follow or run alongside any other type.

```mermaid
flowchart LR
    A[Action A] -->|success| B[Evaluation B]
    A -->|success| C[Evaluation C]
    A -->|failure| R[Recovery node]
    B -->|success| J{AND / OR}
    C -->|success| J
    J -->|success| D[Next node D]
    J -->|failure| F[Failure handling]
```

A stage is a portion of the graph between a fork and a join; there is no separate
Stage or `checks` container. AND/OR use generic `join` nodes with success/failure
outputs and independent execution records. A failed join means D has not run, so
it cannot be recorded as an Action error in D. The current editor displays an
editable join node; it does not depend on a special collapsed successor input.

`scenario.evaluation` holds metric definitions, predicates and an optional report;
`scenario.behavior.task` holds nodes and edges. Action keeps its fixed Motion
recipe. Metrics do not live in Action/Motion parameters, and evaluation-only
flows use the same graph engine. Repeated metric references share immutable
definitions; results, checking windows, loop iterations and attempts belong to
their individual invocations.

## 2. Edges express control flow

1. `A.success → B` starts B only after A succeeds; failure outputs activate only after failure.
2. Multiple edges from the selected output to B/C/D activate three parallel branches; edge-array order does not serialize them.
3. Success and failure are mutually exclusive; wiring both does not run both paths.
4. An AND/OR result triggers its successor once, not once per arriving edge.
5. Failure may lead to recovery, another check, another Action or a failure exit, as the graph declares.

`A.failure → R` starts R, which chooses its own output from its own result.
Connecting failure directly to `join.input` submits a failed result for that slot;
a successful recovery node can subsequently submit success to the same slot.
Errors retain typed codes and execution records. Fatal errors such as generation
changes or unknown control settlement terminate execution; ordinary failure edges
and retry policies cannot dispatch further motion around them.

Parallel means simultaneously schedulable. Motions still obey actual entity and
axis resource arbitration without preemption. Evaluation takes no motion write
lock and uses an independently bounded sampling pool, releasing its sampling slot
while awaiting new facts. `max_parallel` bounds execution capacity; ordinary v2
fan-out may exceed that capacity and queue. Motion and Evaluation do not share a
pool in which a long Motion can starve its evaluator.

`success` and `fail` nodes can continue through their respective success/failure
outputs. An unconnected output ends the current path. `success.failure` and
`fail.success` cannot activate and are rejected by the compiler.

## 3. Exact AND and OR semantics

| Join | Success | One branch fails | Before releasing the next node |
| --- | --- | --- | --- |
| AND | Every input slot in this activation domain succeeds | Fail when that branch's recovery path has also ended unsuccessfully; cancel the others | Await actual settlement of operations in the domain |
| OR | Any input slot succeeds | Keep waiting while another branch may succeed; fail when all fail | Select one winner, cancel the others and await settlement |

OR always cancels and drains remaining branches. It leaves no background motion
and does not cancel tasks outside its domain. Late success cannot trigger the
successor again. When multiple completions are ready, recorded scheduler
completion order selects one logical winner, without claiming an earlier physical
completion.

Cancellation is distinct from ordinary business failure: cancelling an OR loser
does not run its failure-recovery path. Node records retain `cancelled` and its
cause. Settlement exceptions or unknown control/effect settlement can prevent
successful release even after a candidate branch has succeeded.

A fan-out without an explicit join uses implicit AND at the current flow boundary
and drains its branches. Use an explicit `join` for a shared successor; parallel
branches cannot directly merge into an ordinary node and implicitly trigger it by
arrival count.

## 4. Join this activation's branches, not static incoming edges

Each selected output fan-out creates a runtime fork domain. Its join consumes
only that domain's branch results and closure records. Subgraph calls, loops,
retries and nested forks create independent instances; old attempt results cannot
enter new instances. The scheduler manages these identities without authored
tokens.

For example, A starts B/C; B failure starts R; B success or R success feeds AND
slot `b`, while C feeds slot `c`. The join waits for two slots, not three static
edges. Unselected alternatives do not become additional pending branches. A B
failure with a recovery path leaves that branch running.

The compiler requires reviewable `fork: {node, port}` and `inputs`. Each actual
fan-out output has at most one explicit owning join, with one input slot per
branch. Every branch must have a path to its own slot. Mutually exclusive
success/recovery paths may share a slot; actually parallel paths may not. Nested
forks must rejoin before entering an outer join. Cross-fork arrivals, one branch
claiming multiple slots, slots without a source, and ambiguous ordinary-node
merges are rejected.

Inside an explicit join domain, ending a path before reaching the join closes the
branch. A successful last node cannot fabricate a successful slot arrival.
Successful dead ends produce `BRANCH_CLOSED`; failure without a recovery successor
retains its failure result. Unhandled failure at the root fails execution, while
failure inside an OR domain follows OR policy.

Existing `sequence`, `branch`, `parallel`, `retry`, `loop`, `foreach` and `subgraph`
control nodes remain available. Container children/body/recover have separate
scopes, and edges cannot cross those boundaries. Subgraph definitions contain
`entry`, `nodes` and `edges`, optionally `inputs` and `outputs`, and inherit the
root's v2 schema. Direct back edges, recursive subgraphs and unbounded feedback
relations are rejected; repetition uses bounded Loop/Retry/Foreach.

## 5. YAML corresponds to the canvas

The current compiler accepts this scenario fragment: A starts B/C together, then
joins before D. Change `join.mode` from `and` to `or` to change the join policy.
It is not a complete Run: execution still needs a plugin declaration and a real
scene with resolved robot aliases, control axes and metric entity identities.

```yaml
scenario:
  evaluation:
    schema: mission-evaluation/2
    metrics:
      target_position:
        kind: joint_error
        entity_id: robots.robot_a
        joint_id: arm_joint
        target: 0.25
        unit: rad
        tolerance: 0.02
      low_speed:
        kind: linear_speed
        entity_id: robots.robot_a
        tolerance: 0.05
  behavior:
    task:
      schema: mission-blueprint/2
      name: uniform-flow
      entry: a
      limits: {timeout_s: 30, max_activations: 30}
      nodes:
        a:
          kind: action
          action:
            name: move-arm
            type: move_to_joint_state
            robot: robot_a
            motions:
              move: {kind: joints, arm: right, joints: {arm_joint: 0.25}}
        b: {kind: evaluation, metric_id: target_position, mode: check}
        c: {kind: evaluation, metric_id: low_speed, mode: check}
        join:
          kind: join
          mode: and
          fork: {node: a, port: success}
          inputs: [b, c]
        d: {kind: success}
        failed: {kind: fail, code: FLOW_FAILED}
      edges:
        - {id: a_b, from: {node: a, port: success}, to: {node: b}}
        - {id: a_c, from: {node: a, port: success}, to: {node: c}}
        - {id: a_failed, from: {node: a, port: failure}, to: {node: failed}}
        - {id: b_join, from: {node: b, port: success}, to: {node: join, input: b}}
        - {id: c_join, from: {node: c, port: success}, to: {node: join, input: c}}
        - {id: join_d, from: {node: join, port: success}, to: {node: d}}
        - {id: join_failed, from: {node: join, port: failure}, to: {node: failed}}
```

Unconnected B/C failure outputs close their branches and notify join. Adding
`B.failure → R` and `R.success → join` still connects the latter to `input: b`.

V2 uses a separate `edges` array and rejects v1 node-local
`on_success`/`on_failure`. Each edge has a unique `id`; its source names `node`
and `port`, an ordinary target names `node`, and a join target also names a valid
`input`. Duplicate edges, missing nodes and invalid ports are rejected.
Parameters, edges, layout and runtime instances remain separate; control edges do
not implicitly overwrite parameters.

Data continues to use explicit typed bindings such as
`{from: {node: b, output: value}}`. The compiler checks availability on every
executable path: running siblings cannot read outputs the other has not yet
guaranteed; AND success exposes guaranteed values from all successful branches;
OR guarantees only data common to every possible winner. `join.result` contains
`winner`, `branches` and domain identity, retaining winner provenance. A direct
reference to a potentially cancelled branch cannot assume its value exists.

## 6. Evaluation-only graphs, continuous checks and optional reports

Replace A with Evaluation to make these same edges an evaluation-only graph.
An `await` A followed by fan-out to B/C expresses continuous checking of A and
parallel B/C checking after A succeeds. For execution followed by checking,
connect `Action.success → Evaluation` without concurrent lifecycle rules.

| Evaluation mode | Unmet | Met | Completion boundary |
| --- | --- | --- | --- |
| `check` | failure | success | One valid check |
| `await` | pending; wait for new facts | success after `stable_ticks` | Attainment, `timeout_s` or `stop_when` |
| `maintain` | failure immediately on valid invariant violation | Keep monitoring without early success | Assess accepted evidence and stability at `stop_when` |

`await` requires `timeout_s` or `stop_when`. `maintain` requires `stop_when` and
may also set `timeout_s` as an additional upper bound. Both default `stable_ticks`
to 1 and accept 1–100000; `check` rejects that field. Repeated or out-of-order
evidence fails instead of accumulating stability. `await` restarts stability on
skipped ticks; `maintain` fails with `EVALUATION_COVERAGE_GAP`. Every accepted
sample in a maintain window must pass, and the boundary must also satisfy
`stable_ticks`, otherwise `EVALUATION_STABILITY` fails it. Use `await` to keep
waiting while a goal is unmet; `maintain` is not an initially-unmet waiting mode.

Mission preparation requires the public `observations` grant for every `maintain`
node, including the default one-sample window, and for `await` with `stable_ticks`
greater than one. Tick notifications wake reads; metric facts still come from
SceneQuery. Missing coverage is never replaced by an assumed passing sample.

Metric results retain validity, value, unit, passed, score, evidence and error.
Unavailable evidence is a typed error, not a valid unmet result, and cannot be
silently skipped. A value/score-only metric without a predicate can feed reports
or `evaluate` data reads, but cannot drive any `evaluation` decision mode. V1
`evaluate` still succeeds on a valid false result; `kind: evaluate` in v2 retains
that same data-reading behavior.

The `mission-evaluation/2` `report` field is optional. Defining only `metrics`
does not produce a final assessment report, while node checks continue to work.
To request a report, explicitly add this to the evaluation mapping:

```yaml
report:
  boundary: execution_end
  metrics: [target_position, low_speed]
  aggregate:
    weights: {}
    require_pass: [target_position, low_speed]
    missing: error
```

The report evaluates only selected metrics from one fresh atomic snapshot; it
does not reuse historical node scores. Nonempty `weights` may reference only
selected metrics with a score mapping, using positive weights. Empty weights
permit a pass-only report without an aggregate score. `require_pass` references
selected metrics with predicates, and `missing` is fixed to `error`. The only
supported report boundary is `execution_end`.

When report is absent, or cancellation, total timeout or a fatal error prevents
final sampling, `evaluation: null` means no final assessment was produced; it does
not mean zero score or failure of the assessment. Report reads also use the
remaining execution timeout. `mission-evaluation/1` retains its required
whole-catalog aggregate.

The read-only entry point is `plugin://fastsim/mission-evaluation` in the same
Mission distribution:

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission-evaluation
    config:
      blueprint:
        inputs: {}
```

Its role is `data_consumer`. It declares `event.publish`, `run.lifecycle`,
`scenario.read` and `scene.query`, and uses `observations` according to the
checking mode. It requests neither `control` nor `control.targets` and opens no
control session. It accepts only a Blueprint without physical execution leaves;
Action, Motion or coordinated_motion causes preparation rejection. Mixed graphs
with physical execution use `plugin://fastsim/mission`. An evaluation-only graph
does not advance physics: simulation or another authorized system changes the
world. The local Blueprint debugging interface does not grant robot control.

## 7. Stop checking at motion completion

Ordinary AND waits for both sides to succeed. After Motion succeeds, unfinished
Evaluation may continue waiting until its own cutoff; this is ordinary AND
semantics.

For “Motion ends while Evaluation is pending, therefore fail,” make M/E direct
branch entries of the same output, join them with AND, and declare on E:

```yaml
stop_when:
  node: m
  event: settled
  boundary: logical_completion
```

Here E uses `await`. Early attainment may succeed first, while M failure still
fails AND. If M ends first and E remains pending, E fails with `NODE_DEADLINE`;
post-cutoff samples cannot retroactively pass it. `maintain` expresses a condition
that remains true from its first valid sample until M ends. Any valid violating
sample fails immediately; this is not a check of only the final goal value.

To complete initial assessment and acknowledge the active subscription before M
dispatches, add to M:

```yaml
ready_after: [e]
```

Readiness acknowledges that the evaluation source opened its subscription. It is
not merely a created async task, nor does it claim the next metric fact has
arrived. An await that already succeeded also satisfies this dependency. Failure
before readiness produces `READY_DEPENDENCY_FAILED` in M without physical
dispatch. A missing subscription acknowledgement produces
`EVIDENCE_READY_MISSING`. Fresh SceneQuery atomic facts remain authoritative;
notifications only wake sampling.

`stop_when` and `ready_after` are explicit node properties, separate from ordinary
control edges. References currently require distinct direct entries of the same
fork. Conditional descendants that may not start, other attempts, subgraphs and
later stages are not valid targets. `ready_after` targets await/maintain
Evaluation, and readiness cycles are rejected. General nodes may also use
`stop_when`: an unfinished node is cancelled, drained and fails with
`NODE_DEADLINE` at the boundary.

`settled` is the logical Mission scheduler event after the referenced node's own
execution and necessary settlement. It is not the final physical tick. Only
`boundary: logical_completion` is supported. Strict physical policies are
rejected with `CAPABILITY_UNAVAILABLE`; a post-completion latest read never
stands in for evidence at the physical endpoint. SceneQuery cannot generally
reconstruct all metric facts at Motion's last physical tick. Future strict
physical boundaries require actual terminal stamps, complete evidence from the
same Run/generation and bounded draining. Changes to Core public interfaces still
require a separate necessity report and authorization.

## 8. Budgets, compatibility and acceptance evidence

A graph has 1–1024 nodes, at most 8192 control edges and at most 1024 edges from one
output; there are at most 128 subgraph definitions. Existing finite execution
budgets remain: defaults are `max_activations: 100000`, `max_depth: 32`,
`max_parallel: 32` and `timeout_s: 3600`, and configuration may only tighten them.
Nested containers and runtime forks are depth-bounded. The compiler also bounds
document depth/value count and data-flow analysis work; exceeding a budget fails
explicitly. Existing v1 `parallel`/`coordinated_motion` member budgets retain their
semantics.

V1 does not silently acquire multi-edge semantics. Migration explicitly changes
the schema and converts control edges, while reviewing the distinction between
`evaluate` data reads and `evaluation` decisions. The editor supports both
versions, with server compilation remaining the logic authority. Layout files
and runtime snapshots do not modify the frozen execution graph.

Implementation evidence is separated into [v2 compiler tests](../../tests/blueprint/test_compiler_v2.py),
[v2 scheduler tests](../../tests/blueprint/test_runtime_v2.py),
[evaluation tests](../../tests/evaluation/) and [editor tests](../../editor/tests/).
These cover branch ownership, recovery, AND/OR, cancellation draining,
attempt isolation, typed data, continuous evaluation, logical cutoffs and
YAML/canvas round trips. Plugin contract and actual-service-access tests separately
verify the read-only entry. This evidence is distinct from physical acceptance:
existing native JointMotion concurrency acceptance does not prove every v2 rule
on every Action, Motion or physical backend.
