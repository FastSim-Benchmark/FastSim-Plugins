# Mission Blueprint design and acceptance specification

[English](blueprint.md) | [简体中文](blueprint.zh-CN.md)

- Status: v1 and v2 are implemented with the explicit limits below. This document
  retains the v1 syntax; the [v2 contract](blueprint-evaluation-control.md) defines
  uniform nodes, edges and joins. Physical evidence covers specific runs only.
- Scope: independent parts of one robot and cooperation between multiple robots
  inside one FastSim Run and one physical world.
- Ownership: Mission owns orchestration and assessment. FastSim owns physical
  truth, lifecycle, control admission and authority.

## 1. Objective and implementation boundary

The same Mission must have one meaning when authored as YAML, edited as a graph,
compiled and executed. Authors can use existing fixed Action recipes and direct
Motion nodes, compose control flow, branches, bounded retry and recovery, loops,
parallel branches and joins, then inspect execution instances, evidence and scores.

The established Mission entry accepts an ordered Action list and executes each
Action's fixed Motion recipe. Its generic evaluation mode was reserved, while the
pose target evaluator only composes transform chains. Completing Blueprint
therefore includes a separate assessment implementation; a pose calculation is
not evidence that general execution scoring already exists.

FastSim freezes `scenario.behavior` and `scenario.evaluation` as opaque data.
Mission admits their versioned schemas and checks graph and metric semantics.
Core configuration validation does not replace that check. Conversely, offline
Mission compilation does not validate the surrounding FastSim Run, physical
identities, assets, capabilities, control authority or collision safety.

The compiler, metric domain, publication adapters, scheduler, Mission integration,
control IPC, HTTP bridge and offline CLI have executable tests. The separately
built graphical editor now includes a comment-preserving document layer and has
passed twenty-four browser acceptance cases. These cover
comment-preserving authoring, persisted evaluation, subgraph management, unapplied
node-input protection, complete
paged snapshots, real HTTP/IPC execution controls and local historical reports. Three separate native GPU runs
passed for direct JointMotion: disjoint parts of one robot, two robots in parallel,
and one coordinated multi-track chunk. See the [evidence and its limits](blueprint-native-acceptance.md);
these runs do not certify every Motion, recovery path or sensor metric.
Graph checkpoint restoration remains deferred. Checkpoint resume is a target
contract, not an available authoring field; unit tests and illustrative examples
do not substitute for physical evidence.

## 2. Responsibilities and dependency direction

| Component | Responsibility | State it does not own |
| --- | --- | --- |
| Motion | One movement/effect, submission, convergence and postprocessing | Branches and overall assessment |
| Action | An existing fixed Motion recipe and its parameters | Arbitrary business control flow |
| Blueprint | Control/data flow, scopes, activations, reservations, retry and cancellation | Simulator physical truth |
| Evaluation | Atomic metrics, tolerances, explicit score mappings and execution reports | Control tickets and planning caches |
| FastSim adapter | Convert public services into typed Mission facts and execution outcomes | Private backend handles |
| Control endpoint | Bounded queries and dispatcher commands | A second scheduler state |
| Editor | Authoring, layout, validation and runtime presentation | Inferred success or simulated scores |

Orchestration and evaluation own separate mutable state. They may share immutable
facts with a verified publication identity. Only the root Mission requests Run
termination after all active nodes and cleanup finish; a Motion, Action,
subgraph or retry attempt cannot independently end the Run.

Implementation belongs in the upper-layer `fastsim-plugin-mission` package.
FastSim, UniRoboSim and backend sources remain protected. No private factory
injection, monkey patch, copied backend implementation or hidden fallback is
part of the integration.

## 3. Configuration and graph correspondence

The formal Run location is:

```yaml
scenario:
  behavior:
    task:
      schema: mission-blueprint/1
      name: empty-operation
      entry: done
      nodes:
        done: {kind: success}
```

This is a valid Blueprint fragment, not a complete FastSim Run. Optional
`scenario.evaluation` contains a `mission-evaluation/1` document. The existing
Action-list shape remains the explicit legacy entry. A Blueprint mapping must
declare its schema; failed Blueprint parsing must not fall back to that list.
Parallel execution must not be flattened into a sequential list.

Node IDs are stable ASCII identifiers of at most 128 characters. Their syntax is
`[A-Za-z_][A-Za-z0-9_-]*`. A title is display text, not an identity. The compiler
assigns a lexical scope; repeated execution creates new invocation identities.
Container membership and explicit success/failure continuations are the sole
control relationship representation. The editor derives its edges from those
relationships instead of maintaining a second authoritative edge list.

Data uses typed references to graph inputs, available node outputs or declared
container locals. The compiler rejects cross-branch values that are not
guaranteed at a join, unavailable retry/loop values, unknown fields, raw cycles,
recursive subgraphs, overlapping parameter bindings and authority changes.
There is no Python `eval`, arbitrary function call or implicit variable lookup.

Execution logic, editor layout and run records are separate:

- Blueprint YAML contains logic, parameters, budgets and data references.
- The current layout sidecar stores coordinates by graph and node ID. Groups,
  collapsed state and viewport are broader layout targets; the first frontend
  persists node positions. Layout does not determine physical execution.
- Run records contain activation state, attempts, outcomes, evidence and scores.

The canonical graph model determines the semantic digest. YAML comments and
whitespace do not. The implemented editor document layer applies local source
patches from the YAML syntax tree, preserving unchanged text and unrelated
comments. Conditional saves reject externally changed files and retain the draft
for explicit merging. The Python normalized codec still uses `safe_dump`; author
editing uses the separate frontend document layer, not that normalized output.
To avoid different browser/Python interpretations, the graph editor rejects
ambiguous numeric spellings and YAML 1.1 directives. Authors can correct the
source in the full YAML view without an implicit graph rewrite.

### 3.1 Current Blueprint schema

Required root fields are `schema`, `name`, `entry` and `nodes`. Optional fields are
`inputs`, `outputs`, `subgraphs` and `limits`. Each graph contains 1–1024 nodes;
at most 128 subgraphs are admitted. Default and maximum runtime budgets are:

```yaml
limits:
  max_activations: 100000
  max_depth: 32
  max_parallel: 32
  timeout_s: 3600
```

Authors may lower these budgets. They cannot make an unbounded graph. Subgraph
definitions contain `entry`, `nodes`, optional `inputs` and `outputs`; they share
the root budget. A subgraph call uses `graph` and its explicit `inputs` mapping.

All node kinds support optional `title` and `timeout_s`. Nonterminal nodes may
also have `on_success` and `on_failure`; terminal nodes reject continuations.

| `kind` | Required fields | Additional fields and semantics |
| --- | --- | --- |
| `sequence` | `children` | Execute child scopes in order. |
| `branch` | `condition`, `if_true`, `if_false` | Condition is a boolean or typed boolean reference. |
| `parallel` | `branches`, `join` | `all`, `all_settled` or `any_success`; preserve per-branch outcomes. |
| `retry` | `body`, `max_attempts`, `retry_on` | Optional `recover`; 1–100 total attempts and explicit uppercase retry codes. |
| `loop` | `body`, `condition`, `max_iterations` | `check: before` by default, or `after`; at most 10000 iterations. |
| `foreach` | `body`, `items`, `max_items` | Optional `item_type`, default `object`; bounded sequential iteration. |
| `subgraph` | `graph` | Optional `inputs`; outputs are explicitly declared by the definition. |
| `evaluate` | `metric_id` | Calculate a named metric once. |
| `wait` | `metric_id`, `timeout_s` | Optional `stable_ticks`, default 1; metric must define a pass criterion. |
| `action` | `action` | Existing complete Action configuration; optional scalar `bindings`. |
| `motion` | `robot`, `motion` | Existing Motion configuration; optional scalar `bindings`; FluidMotion also requires `capture_group`. |
| `coordinated_motion` | `motions`, `timeout_s` | Members have `id`, `robot`, `motion`; current compiler admits direct JointMotion only, without a solver. |
| `success` | none | Succeed in the current scope. |
| `fail` | `code` | Optional `message`; fail with an explicit uppercase code. |

An Action keeps its original `name/type/robot/motions` contract. Standalone
Motions do not acquire an invented Action wrapper. The pose target evaluator
retains its existing transform-chain responsibility. A FluidMotion's capture
context is explicit because it cannot inherit an enclosing Action's context.

Current retry syntax has no implicit backoff or delay field. Physical recovery
is an explicit subtree; repeated execution does not undo existing effects.

### 3.2 Typed data references

```yaml
inputs:
  target_angle: {type: number, default: 0.25}
nodes:
  move:
    kind: motion
    robot: robot_a
    motion: {kind: joints, arm: left, joints: {joint1: 0.0}}
    bindings:
      - path: [joints, joint1]
        type: number
        value: {input: target_angle}
```

Other references are `{from: {node: measured, output: passed}}` and container
locals such as `{local: item}`, `{local: index}` or recovery `{local: error}`.
Use `{literal: ...}` when a literal object resembles reference syntax. Supported
types are `boolean`, `integer`, `number`, `string`, `object`, `array` and `null`;
an integer can flow to a number input. Binding paths address existing scalar
leaves. They cannot change `robot`, `arm`, `solver_profile`, Motion kind, Action
recipe, object/resource selectors or external pose-source identity.

The current port reference selects one declared output, not an arbitrary object
property expression. For example `value`, `score`, `passed` and `evidence` are
Evaluate ports; scoring/pass ports only exist when the metric declares them.
Graph `outputs` use the same references to values available at successful exit.
The standard output names `status/error/result` are reserved in root and subgraph definitions.

## 4. Evaluator: atomic metrics and execution scoring

This section describes current v1 behavior. Peer Action/Motion/Evaluation nodes,
multiple-edge concurrency, AND/OR joins and optional reports are specified in the
implemented [v2 Evaluation and uniform execution graph contract](blueprint-evaluation-control.md).
Version 1 retains the behavior documented here; version 2 is selected explicitly.

The evaluator's atomic unit is an assessment metric. It reads required facts,
computes an error or condition, and optionally derives a score and pass result.
Several metrics define the assessment of one execution. Fact acquisition is an
internal dependency, not a general query or control service added to the graph.

### 4.1 Metric configuration and results

```yaml
schema: mission-evaluation/1
metrics:
  placement:
    kind: position_error
    entity_id: objects.payload
    target: [0.5, 0.0, 0.2]
    tolerance: 0.02
    score: {kind: linear, full_at: 0.0, zero_at: 0.10}
aggregate:
  weights: {placement: 1.0}
  require_pass: [placement]
  missing: error
```

The root fields `schema/metrics/aggregate` are required. `metrics` contains
1–1024 named metric definitions. Entity, link and joint IDs refer to authoritative
scene identities. The current adapter expects complete IDs such as
`objects.payload` and does not expand a robot binding alias in `entity_id`.
The offline validator cannot confirm that these identities exist.

| `kind` | Required metric fields after `kind` | Raw value and units |
| --- | --- | --- |
| `position_error` | `entity_id`, `target: [x,y,z]` | Euclidean world-position error, m; optional `link_id`. |
| `orientation_error` | `entity_id`, `target: [x,y,z,w]` | Shortest quaternion angular error, rad; optional `link_id`. |
| `joint_error` | `entity_id`, `joint_id`, numeric `target`, `unit` | Absolute physical coordinate error in `m` or `rad`; preserves winding. |
| `attachment` | child `entity_id`, `parent_entity_id`, boolean `target` | Whether the relationship exists; optional child `link_id` and `parent_link_id`. |
| `linear_speed` | `entity_id` | World linear-velocity magnitude, m/s; optional `link_id`. |

Numeric metrics optionally declare nonnegative `tolerance`. A value at the
tolerance passes; without a tolerance, `passed` is null. Pose and speed facts
use the fixed `world` frame; metric configuration has no `frame` field. Arbitrary frame conversion is not part of
the first metric implementation. Quaternions use **xyzw**, must be unit length
within `1e-4`, and treat `q` and `-q` as the same orientation. This does not change
the existing Motion pose configuration's quaternion convention.

Each `MetricResult` keeps separate fields:

- `value`: the original finite error, speed or boolean relationship value;
- `unit` and `direction`: `lower` for current numeric metrics, `boolean` for
  attachment conditions;
- `passed`: explicit tolerance or attachment-target result, or null;
- `score`: explicitly mapped normalized score, or null;
- `validity`: `valid`, `unavailable` or `invalid`, plus a typed `error`;
- `evidence`: run, generation, tick, simulation time, sequence, monotonic capture
  time, world/catalog/attachment revisions and catalog digest.

A measured error of `0.012 m` with tolerance `0.010 m` retains both the error and
`passed: false`. It does not imply a particular score. Numeric scoring is:

```text
score = clamp((zero_at - value) / (zero_at - full_at), 0, 1)
0 <= full_at < zero_at
```

Attachment scoring is explicit: `{kind: pass_fail, pass_score: 1, fail_score: 0}`.
It scores whether the observed relationship matches `target`, including an
explicit target of false. Missing entities/links, stale facts, invalid frames or
invalid quaternions do not become false, zero error, zero score or success;
`value/score/passed` are null and the error is retained. An absent attachment is
a valid false only when its endpoint identities are known in the complete scene.
Unimplemented sensor/contact metric kinds are rejected during admission.

### 4.2 Atomic facts and waiting

`SceneQueryEvaluationSource` reads public `scene.query` catalog and committed
state, then uses FastSim's public validator to reject mismatched publications.
The resulting immutable facts contain poses, physical joints and attachments.
Entity asset roots and articulation root links are distinct. No control session
or planning capture is opened for metric evaluation.

`EvaluationService.report()` reads one complete snapshot for all metrics.
Repeated `evaluate()` calls read fresh snapshots; the service does not cache
successful attempts. A source is fenced to a run/generation and rejects backwards
evidence, same-sequence conflicts and stale data. Its default maximum monotonic
age is `0.25 s`, configurable by its caller. A reset or restore requires an
explicit new source rather than silently retaining the previous generation.

`SceneQueryEvaluationPort` adds bounded `next_evidence(after, timeout_s)`. It
subscribes **before** checking current state, preventing lost changes between the
last metric read and registration. All exit paths close the subscription.
Without the optional public `observations` service, it waits for SceneDelta
changes. Scene deltas are not tick heartbeats: a stationary scene may emit none.

For `stable_ticks > 1`, preparation must require the `observations` grant.
Observation snapshots, including empty channel payloads, provide committed tick
notifications. Their payloads are never substituted for metric facts. A new
notification triggers a complete SceneQuery read. Since that read can already
be newer than the notification, the runtime must reset the stability count on
skipped ticks; only adjacent successful ticks extend the count. Missing/invalid
facts, generation changes, closed/gapped streams and resync are explicit errors.
Waiting neither advances physics nor uses arbitrary polling sleeps.

### 4.3 Online branching and the final report

Evaluate outputs are available to Branch, Wait and explicitly authored recovery
flows. Branch only selects control flow from the boolean output; it does not
reimplement spatial checks. Retry owns attempt/error policy. Evaluation owns
metric definitions, tolerances and scores.

The aggregate requires `weights`, `require_pass` and `missing: error`. Weights
are positive and may refer only to explicitly scored metrics; the denominator
is fixed by the configuration. Required pass IDs must declare a criterion. Empty
weights produce `score: null`, and an empty required-pass list produces
`passed: null`. Both may be empty: a complete valid report then retains every
metric's raw result and any configured per-metric score/pass values, while both
aggregate fields remain null. Null means no aggregate rule was configured, not
zero score or an implicit pass. All configured metrics are still evaluated and
must be valid, including metrics absent from both aggregate selections. Missing,
duplicate, malformed or mixed-basis metric results prevent a valid report; they
never silently reduce the denominator. A valid report may have `passed: false`:
validity describes usable evidence, not successful task performance.

The execution outcome and evaluation outcome remain distinct. A normally
completed graph can have a failing assessment. Only an explicit success gate
makes assessment determine a graph's successful exit. Failed-attempt results may
be retained for diagnosis, but final scoring reads a fresh coherent snapshot
at its declared boundary. Invocation, loop and attempt identities keep mutable
execution state isolated from later attempts.

With evaluation configured, that boundary is the flow returning an outcome,
including an explicit failure or exhausted retries. The runtime then requests
a fresh final report within the remaining end-to-end execution budget. An early
total timeout, cancellation, fatal generation change or unknown settlement can
leave `evaluation: null`. Inspect the terminal state and the execution `result`
value's `error.code` and `error.message`; plugin finalization failures also appear
in `mission_outcome` and `terminal_error`. A missing report is neither a zero
score nor `passed: false`, and does not turn an interrupted execution into success.
Final scoring does not extend the total budget, cross an evidence generation or
bypass the settlement boundary to manufacture an assessment.

## 5. Control flow, concurrency and lifecycle

Every activation has its own inputs, outputs, times, evidence, error and lifecycle.
Late results belong to the activation that created them. The runtime distinguishes
waiting for dispatch/resources, readiness, active execution, cancellation and
terminal states. A submitted command or elapsed estimated duration is not success.
Node and Mission time budgets include the bounded work they contain.

### 5.1 Parallel branches and reservations

Ordinary Parallel permits independent physical operations to overlap. Reservation
keys must derive from public target descriptors and actual physical axes, with
additional upper-layer ownership for objects, solver instances and reference
frames that must stay fixed. Each activation obtains its required keys as a whole,
avoiding partial-acquisition deadlocks. Conflicts wait visibly within a budget;
they must not rely on default same-session preemption.

Before direct movement, Mission validates a live SceneQuery state against its
exact catalog. Control-axis names resolve through each entity's unique
`JointDescriptor.authored_name` to the physical `joint_id`; catalog order may
differ from control order. Missing or ambiguous names and inconsistent SI units
are rejected before submission. Evaluation's `joint_id` remains an explicit
physical ID, not an implicit authored-name alias.

- `all` requires every branch to succeed. A failure cancels peers and waits for
  their cleanup before completing.
- `all_settled` waits for all terminal outcomes and preserves failures in the
  result collection; completing the collection does not make each branch pass.
- `any_success` selects the first success, cancels peers and waits for cleanup.
  If every branch fails, the container fails.

Simultaneous results use a deterministic accounting order. Resource release must
follow control/effect/solver cleanup, not merely the cancellation request.

### 5.2 Coordinated movement and planning boundaries

A coordinated group submits one multi-track `ControlChunk` sharing a start tick
and timeline; its cancellation unit is the whole group. The current compiler
accepts direct JointMotion members without `solver_profile`, rejects duplicate
authored actor/group pairs and requires 2–16 members (or a lower configured
parallel limit). Physical preparation still has to resolve actual overlapping
axes, authority and supported controller contracts.

Multiple independent solver successes are not proof of mutual collision safety.
Planned coordinated movement requires joint trajectory validation or a suitable
coordinated solver. It is not enabled by combining unrelated static plans.

FastSim strict planning revalidation compares the planning world. Another moving
robot can invalidate a captured plan and produce `CAPTURE_STALE`. Preserve that
rejection or repeat capture within an explicit budget; do not skip revalidation,
silently serialize Parallel, or label it coordinated movement. Any future need
for unavailable dependency evidence requires a separate protected-layer necessity
report and authorization before changing FastSim or backend contracts.

### 5.3 Retry, cancellation, pause and recovery

`max_attempts` includes the first attempt. Retry only handles explicitly listed
error codes, optionally runs its recovery subtree, and shares the enclosing
deadline. Cleanup must complete before a new attempt reads facts and starts.
Attach, grasp and fluid effects are not automatically rolled back.

Cancellation propagates down scopes and waits for the physical adapter to settle
or report that settlement is unknown. Transport disconnection is not cancellation.
Mission's pause controls dispatch; FastSim's simulation pause is a different
operation. Initial breakpoints and stepping are node-boundary operations, not
arbitrary physical-frame rewind.

Graph checkpoint restoration is deferred to a later stage and is not implemented
in this phase. The [checkpoint necessity and design proposal](blueprint-checkpoint.md)
records the future authorization boundary. Its required boundary
is global quiescence: stop dispatch, finish active operations, then save matching
physical and Mission state. Pair the checkpoint identity with Plan/Blueprint
digests and evidence. Validate both halves before resuming. A parallel branch
cannot independently restore the whole world, and a partial save must not appear
as a valid resumable checkpoint.

## 6. Control protocol, debugging and editor

Mission owns the versioned `mission-control/1` upper-layer IPC protocol. A bounded
Unix socket transport and a local editor HTTP bridge use the standard library.
The browser does not hold simulator services or private handles.

Every request includes run, plugin instance, Plan digest, Blueprint digest and
execution identity. Mutations also carry a command ID and expected state revision.
The runtime owns stale-write rejection and idempotency. Queries include paginated
snapshots, events, revision/digest-pinned value chunks and command status. Commands cover dispatch pause/resume,
stepping, cancellation and breakpoints. A command timeout must distinguish an
unadmitted request from an admitted command with an unresolved result.

Frame size, JSON depth, connections, queues, commands and waits are bounded.
If an event cursor falls behind retention, clients rebuild from a revision-consistent
snapshot instead of inferring state from a log tail. Disconnect does not discard
accepted commands. Plugin shutdown persists the final result and closes owned
listeners; it must not leave background servers outside the Host lifecycle.

The [implemented editor](../../editor/README.md) contains a node library, React
Flow control-edge canvas, node/full-YAML inspectors, same-document evaluation
configuration, validation diagnostics, independent layouts, an existing-execution
runtime panel and local historical reports. Nodes can be created, deleted, moved
and connected; document edits support undo/redo. Subgraphs can be created, selected,
called and deleted; a called definition cannot be deleted. The inspector can
reorder container members; typed data references use YAML. Dedicated graph-copy and collapsed-container interactions
remain outside this first frontend. Runtime events and resource values can be
inspected, but their monotonic event times are not physical control ticks.

Drafts remain separate from the running frozen digest. Runtime requests carry the
actual execution identity; canvas breakpoints require a matching digest and an
unambiguous call path. Commands acknowledge acceptance, with completion observed
through snapshots/events. Single-step selects a real ready invocation; pause
stops future dispatch while active work settles. Offline editing fabricates no
runtime states or scores. The editor connects to an existing Run and cannot
launch a new one, restore a checkpoint or guarantee attaching before its first
node. Browser acceptance coverage is described in section 7.

Historical reports use an explicit local file picker for existing
`mission-execution/1` artifacts, without adding an HTTP endpoint or opening paths
declared by events. Entering history disconnects live polling; returning requires
an explicit reconnect. A worker retains the original JSON bytes and verifies
value digests on demand. Execution state, final Mission outcome, raw metrics and
scores remain separate. An optional publication event checks the whole-file
digest, size and complete identity; agreement does not authenticate the event's
origin. File snippets without independent digests are labeled separately, and
evicted events are not presented as a complete timeline. See the editor guide for
file, value, metadata-page, pending-request and timeout limits.

### 6.1 Local editor bridge

The implemented bridge can be started independently of a frontend:

```bash
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.editor_server --workspace ./missions --runs ./run-artifacts
```

Both roots must already exist. Optional `--assets ./editor-dist` serves trusted
built frontend assets; without assets, the root page only states that the bridge
is running. `--port` defaults to an ephemeral loopback port. The service binds
`127.0.0.1` only and prints one startup URL containing a random session token in
its fragment. The frontend reads that fragment, removes it from browser history,
retains it in tab-session storage for reload, and supplies
`Authorization: Bearer <token>` for every API request. The bridge never writes the
token to a file, cookie, query string or access log. Requests
must use the exact session Host and, when present, matching Origin. The service
does not enable CORS. This bridge is for local trusted assets, not public hosting.
Built frontend files are served with `--assets ./editor/dist` from the package
directory. CSP permits only element-level inline styles through
`style-src-attr 'unsafe-inline'`; scripts and stylesheet files remain same-origin,
with no inline script, `eval` or inline style blocks enabled.

All API bodies are strict UTF-8 JSON objects with unique keys, finite numbers,
bounded nesting and no unknown fields. Success is `{ok: true, result: ...}`;
transport or authoring-file failures use `{ok: false, error: {code, message,
details}}`. Validation failures are a successful validation response with
`result.valid: false` and compiler diagnostics.

| Endpoint | Request and result |
| --- | --- |
| `GET /api/document?path=relative/task.yaml` | Returns exact UTF-8 `text`, relative `path`, raw-byte SHA-256 `etag`, and a quoted HTTP ETag. |
| `PUT /api/document?path=relative/task.yaml` | JSON `{text, expected_digest?}`; requires quoted `If-Match` or matching `expected_digest`. New files require `If-None-Match: *`. Returns saved text and new digest. |
| `GET/PUT /api/layout?path=relative/task.yaml` | Same contract; reads/writes the independent `relative/task.yaml.layout.json` file. Layout text must parse as a strict JSON object. |
| `POST /api/validate` | JSON `{text, evaluation_text?}`; returns the same offline report as the CLI without creating temporary files or resolving external resources. |
| `POST /api/control` | JSON `{socket, identity, method, params, request_id}`; proxies a single public `MissionControlClient.request` call. |

Document saves preserve the submitted text byte for byte; they never reserialize
the YAML document. Invalid drafts can be saved and validated separately. The
frontend remains responsible for comment-preserving syntax-tree edits, undo/redo
and graph round trips. The browser cases exercise canvas/source preservation,
validation and file/layout round trips. A stale digest returns HTTP 409 and leaves the file
unchanged. Missing save preconditions return 428. Saves serialize inside this
bridge, honor advisory file locks, recheck content and file identity immediately
before replacement, and use a fsynced sibling temporary file plus atomic rename.
Create-if-absent is atomic. Other local editors should cooperate with advisory
locks: ordinary filesystem rename has no compare-and-swap primitive against an
uncooperative writer racing the final check and rename. This limitation is not
a guarantee of conflict-free distributed editing.

All document/layout paths are relative to the pinned workspace. Authoring paths
must end in `.yaml` or `.yml`; layout paths append `.layout.json`. Relative paths
are limited to 4096 UTF-8 bytes. Absolute paths, traversal, symlinks, hard-linked
files and special files are rejected; directories are opened relative to
authorized descriptors. Static assets have their own explicit root and permit
only `.html/.js/.css/.svg/.png/.jpg/.jpeg/.ico/.woff/.woff2`. Socket paths are
relative to the authorized run-artifact root, require the current user, mode
0600 and one directory entry, and are pinned before connecting. Safe socket
proxying requires Linux `O_PATH` and `/proc/self/fd`; a running bridge without
those capabilities rejects control requests with `SOCKET_PLATFORM_UNSUPPORTED`.
The bridge never discovers private plugin objects or starts a Run. The caller
supplies all five control-identity fields and may
request only `snapshot`, `events`, `value`, `command`, or `command_status`.

Command IDs, expected revisions and request IDs are passed through unchanged.
The bridge never retries a mutation. A lost IPC response preserves the public
client's `CONNECTION_LOST` error and `outcome: unknown`; clients query the original
command ID instead of inventing another one. The public IPC runtime owns
idempotency, command settlement, stale-revision refusal and value pagination.
`REVISION_CONFLICT` is returned as HTTP 409 with its original typed error code.

| Boundary | Default limit |
| --- | --- |
| Active HTTP connections | 16 |
| Complete HTTP header block | 16 KiB |
| HTTP request body / response body | 12 MiB each, measured as encoded body bytes, including JSON escaping |
| Authoring file / static asset | 8 MiB each |
| Layout sidecar | 1 MiB |
| HTTP JSON nesting / traversed entries | Depth 32 / 100,000 entries, counting object keys and values |
| HTTP header-plus-body read / response drain | 5 seconds for each phase |
| HTTP shutdown grace before cancelling request tasks | 15 seconds; submitted file operations still drain |
| Public IPC frame / JSON structure | 256 KiB / depth 32 / 10,000 nodes |
| Public IPC connections / pending commands | 16 / 32 |
| Public IPC read / command wait | 5 seconds each |

`EditorLimits` permits explicit programmatic configuration: headers at most
64 KiB; request, response and file limits at most 16 MiB; layout no larger than
the file limit; at most 64 connections; positive finite timeouts at most
60 seconds. HTTP JSON structure budgets remain fixed. The CLI exposes roots,
assets and port, not limit overrides. Offline YAML validation independently keeps
its eight-MiB limit. Oversized requests/files are rejected before writes;
oversized save acknowledgements are checked before replacement. Shutdown stops
new connections and drains accepted file work before closing root descriptors.
This does not make a stalled OS filesystem operation cancellable; active physical
commands remain owned by the Mission runtime.

## 7. Offline CLI and acceptance

```bash
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/single-robot-parts.yaml --json
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/multiple-robots.yaml --json
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate task.yaml --evaluation metrics.yaml --json
```

Input may be a standalone Blueprint, a Scenario body, or a Run/fragment containing
`scenario.behavior.task`. Embedded and explicit external evaluation are mutually
exclusive. Missing metric definitions are errors. The CLI reuses the strict
Blueprint YAML loader, rejecting duplicate keys, anchors, aliases, explicit tags,
non-UTF-8 input and documents larger than eight MiB. It never resolves external
pose files or opens solvers and physical services.

Exit codes are `0` for valid offline compilation, `1` for an invalid document and
`2` for CLI usage errors. `--json` emits `mission-blueprint-validation/1` with typed
`code/path/message/source` diagnostics, a Blueprint digest, an optional evaluation
digest, a combined Mission digest and explicit verification scope. The combined
digest includes evaluation policy, so changing a tolerance changes it even when
the graph digest is unchanged. `physical_validation` is always false for this CLI.

The two [authoring examples](../../examples/blueprint/README.md) cover a single
robot's independent parts and multiple robots, including metric-driven branches,
bounded retry/recovery and evaluation. Their IDs and joint targets are illustrative;
they are not calibrated or physically verified task plans.

Nineteen browser acceptance cases have passed. Eleven authoring cases use the
real HTTP bridge for comment/file round trips, external-write conflicts, node
wiring and layout, unsaved drafts, same-file evaluation and subgraph management,
plus scoped unapplied node parameters, source conflicts/deletion, failed-open
retention and the shared draft budget.
Four runtime cases use public Unix IPC and the real Mission dispatcher for step,
cancel, resume, receipts, digest mismatch, complete 131-instance snapshots,
event-eviction recovery, and disconnecting when entering history without sending
a command. Four history cases read actual Runtime exports and EvaluationService
results, covering workers, pagination, original numbers, publication matching,
tamper rejection, oversized metadata, and a cancelled execution retaining its
reason without a fabricated score. They make no API requests. Live fixtures
prepare a paused dispatcher; they do not add a start-paused option to the Run
launcher. These nineteen original cases and five additional v2 cases start no
physical simulator. The v2 cases cover multi-edge/comment round trips, independent
evaluation, logical boundary authoring, real runtime OR cancellation, and frozen
v2 historical graph inspection. All 24 browser and 130 frontend model/transport
tests, type checking and the build have passed.

Current concurrency tests establish orchestration and injected public-interface
contracts: independent branches submit before either finishes, use unique
invocation/chunk/track identities and settle cancellation before releasing
resources. Coordinated-motion tests inspect one chunk with matching multi-track
timelines. These tests use controlled service doubles; their tick values are not
simulator acceptance evidence. Separate [native GPU acceptance](blueprint-native-acceptance.md)
passed for disjoint parts of one robot, two robots in parallel, and one chunk
with two synchronized tracks. The first two use actual apply frames from two
chunks at the same physical ticks to establish overlap; each frame in the third
contains both tracks. This capture did not obtain
`accepted_tick/started_tick/finished_tick`; first and last apply ticks must not
be presented as those fields. Coverage is limited to direct JointMotion and the
specified joint-error scoring. Other Motion kinds, recovery paths and sensor
metrics still require their own physical evidence.

| Requirement | Evidence required for completion |
| --- | --- |
| Complete design | Equivalent English/Chinese specification aligned with actual schema, CLI and API. |
| YAML/graph correspondence | Real editor round trips, comments, external-write conflicts and layout/digest tests. |
| Existing Action recipes and all Motion kinds | [139 compatibility cases](../../tests/blueprint/test_recipe_compatibility.py) cover all 24 Action recipes and 7 Motion kinds through compilation and admission, preserving recipe order, parameters and rejection semantics. This is contract coverage, not physical certification of every recipe. |
| Branches, loops and subgraphs | Success, rejection, boundedness and data-scope tests. |
| Retry and recovery | Attempt/deadline tests, nonretryable errors, cleanup failures and late-result isolation. |
| Both concurrency cases | Same-robot disjoint resources and different robots overlapping in actual control ticks. |
| Resource conflicts | No preemption or deadlocks; observable bounded waits. |
| Atomic metrics | Known-value calculations, tolerance/score separation, invalid facts, frame and unit tests. |
| Execution scoring | Single-basis reports, weights/missing values, attempt isolation and terminal boundaries. |
| Debug and reconnect | Real IPC/editor transport, revision conflicts, idempotency, disconnect and snapshot recovery. |
| Lifecycle | Prepare/start/stop/close, cancellation/timeout cleanup, no leaked operations or tasks. |
| Package quality | Applicable pytest, Ruff, mypy and build/install checks, all in `isaac6`. |
| Physical scenes | Actual available-environment evidence; explicit reasons for any unrun cases. |

Only verified evidence for the full requested scope supports claiming that Mission
Blueprint is complete. Browser evidence establishes the editor behaviors it
exercises; it does not complete deferred checkpoint work or physical acceptance,
nor validate untested editor, adapter or scoring paths.
