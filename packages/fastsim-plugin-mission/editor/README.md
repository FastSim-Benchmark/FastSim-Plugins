# Mission Blueprint Editor

[English](README.md) | [简体中文](README.zh-CN.md)

This frontend edits Mission Blueprint YAML through the package's local HTTP
bridge. It supports offline authoring and connects to an existing Mission
execution through the public `mission-control/1` protocol. It does not create or
launch a FastSim Run, restore a checkpoint, or change a running frozen Blueprint.

The editor includes a node palette, control-edge canvas, node/YAML
inspectors, validation diagnostics, separate layouts, a runtime panel and a local
historical report viewer.
The canvas uses a graphite and teal theme with cubic Bézier edges. Connected
runtime nodes have state borders; **定位执行节点** frames active nodes at a readable
zoom level. It is disabled without a connected active node. Disconnected observations retain their stale
labels without live borders. The palette offers Action as the only physical node
kind. Configure joints, pose, navigation, attachment or fluid in `action.motions`,
following a registered Action recipe. Direct `motion` and `coordinated_motion`
nodes are rejected with `ACTION_REQUIRED` by validation; the editor cannot create
them. `revolute_door` belongs in a `move` Action and supports an optional second EE target. Starting a simulator still uses the Run's public launcher
in a terminal; this bridge connects to its published control socket.
The authoritative configuration and runtime contracts are in the
[Blueprint design](../docs/design/blueprint.md).

## Build and serve

Run from this `editor` directory. Use the workspace's `isaac6` environment for
Node/npm as well as Python. The Mission package must already be importable in
that environment. The frontend requires Node.js 22.12 or later.

```bash
conda run -n isaac6 npm ci
conda run -n isaac6 npm run build
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.editor_server --workspace /path/to/missions --runs /path/to/run-artifacts --assets ./dist
```

Replace the two example paths with existing directories that you authorize this
session to use. `--workspace` confines authoring documents and their layouts;
`--runs` confines control sockets for existing executions. They are required even
when working offline. `--assets ./dist` serves the built frontend. Optional
`--port` selects a port; by default the bridge selects a free loopback port.

Open the startup URL printed by the bridge. It contains a fresh session token in
its URL fragment. The frontend removes that fragment from browser history and
sends the token as a Bearer authorization header. Keep that URL local; do not
copy it into a document, screenshot, issue or chat. Restarting the bridge creates
a different token.

Use the frontend served by that same `127.0.0.1` origin. A separate development
server or static file opened directly in the browser is not an authenticated
replacement: the bridge does not enable CORS. Its CSP permits element-level
inline styles used by the graph, while scripts and stylesheet files remain
restricted to the same origin. Inline script, `eval`, and inline `<style>` blocks
are not enabled. Use a modern browser supporting CSP `style-src-attr`.

## Authoring and validation

1. Enter a workspace-relative file path and choose **Open**, or save the initial
   draft at a new path. Changing the path selects a create/Save As destination.
2. Add a node from the palette. Select it to edit its display name, apply node
   YAML, set the entry, or delete it after resolving required references.
3. Drag a named output handle to a node's input handle to change a control
   relationship. Select an edge and delete it to remove that relationship.
   List-edge labels show execution order; use the inspector's up/down controls
   to reorder container members. Parallel branch order does not serialize their
   execution. Data references use the existing typed YAML syntax in properties.
4. Drag nodes or choose **Arrange layout**. **+ Subgraph** creates a definition;
   scope tabs switch between it and the main graph. A Subgraph node selects its
   definition through the inspector. **Delete subgraph** rejects definitions
   still called by any node, including disconnected draft nodes. Creation and
   deletion support undo. A subgraph named `root` remains distinct from the main
   graph. Define typed subgraph inputs and outputs in YAML.
5. Use **YAML** for the complete authoring file. Undo/redo applies to document
   changes. **Evaluation configuration** edits metrics and scoring in the same
   file: apply it before validating and saving. Adding evaluation to a standalone
   Blueprint wraps it as a Scenario containing `behavior.task` and `evaluation`;
   undo restores the previous document. Switching views retains unapplied input,
   which must be applied or reloaded before validating or saving. Existing
   Run/Scenario evaluation is updated by field, preserving unchanged comments.
6. Choose **Validate**, inspect diagnostic paths, then **Save YAML**. Validation
   does not save the draft. On an external-write conflict, compare the server
   text and retained draft, choose an explicit merge, then save again.

Unapplied node YAML is retained by scope and node ID when switching nodes. Quick
properties for the same node remain disabled until its input is applied or
explicitly discarded. Save, validation and leaving the page check these drafts.
If full-YAML edits or undo change the source node, the input is retained for an
explicit comparison and reload. Deleted nodes also retain their input in the
**Unapplied node parameters** list; undo can restore them, or their drafts can be
discarded explicitly. Confirmed replacement drafts are cleared only after a new
file opens successfully. All retained node drafts and comparison baselines share
an 8 MiB budget; exceeding it rejects new input while retaining previous content.

An authoring document may contain a standalone `mission-blueprint/3`, a Scenario,
or a full Run whose Blueprint is at `scenario.behavior.task`. Its optional metric
definitions belong at `scenario.evaluation`. An individual Action keeps its
existing `name/type/robot/motions` configuration inside an Action node.

Graph edits change node-local `next` routes and logic-node membership directly.
There is no authored node wrapper or edge table. Layout is never an execution definition.
The frontend document layer must preserve unrelated comments and text during
local edits. Source text, the current draft, saved text and the connected
execution's frozen digest are distinct states.

The graph editor rejects YAML aliases, anchors, custom tags and ambiguous scalar
spellings that could have different meanings in Python and the browser. Use
ordinary decimal numbers and quote text such as dates or numeric-looking IDs.
Unsupported source can still be inspected in the YAML view; no graph rewrite is
performed while parsing fails.

Validation uses the Python compiler through `POST /api/validate`. Read both the
diagnostic code and its document path. A successful validation checks Blueprint
and metric semantics only. It does not validate the surrounding FastSim Run,
resolve robot/joint identities, admit physical capabilities, load external pose
resources, or prove collision safety or successful execution.

Files use workspace-relative `.yaml` or `.yml` paths with existing parent
directories. Loading returns the exact author text and an ETag. Saving uses that
ETag as a precondition. Invalid drafts may be saved. A `DOCUMENT_CHANGED` conflict
leaves the external file untouched; retain the draft and reload/compare before
choosing what to save. Do not silently retry with a newer ETag.

Layout is a separate `<document>.layout.json` file, with its own ETag. YAML and
layout saves are separate operations; one may succeed while the other conflicts.
The bridge currently has no file-tree discovery, directory creation, rename or
delete endpoint.

## Connect to an existing execution

Start the Run using its existing public launcher with
`plugins.mission.config.blueprint.control_enabled: true`. Mission publishes a
`mission.blueprint.control` event containing `identity` and `socket_path`.
The identity must include `run_id`, `plugin_instance`, `plan_digest`,
`blueprint_digest` and `execution_id` from that same execution.

Open **Runtime debugging**, paste the control event, fill in the relative socket
path and confirm that it identifies the same endpoint. After connecting, select
a real node invocation to inspect inputs, arguments, resource waits and outputs.
Large values load on demand in chunks and are displayed only after verifying
their SHA-256 digest. The panel retains bounded event and command lists and labels
disconnected snapshots as previously received state.

Node snapshots are read completely at one revision. The panel shows 100 instances
per page and the canvas uses the complete result. Revision changes permit up to
two restarts within a total budget of 30 seconds, 100,000 instances and 128 MiB
of accumulated pages. An incomplete read retains the previous complete snapshot;
pages from different versions are never combined. If execution keeps changing,
the latest read revision can be used to request pause or cancel before refreshing.
After event eviction, only a successful complete rebuild advances the cursor and
clears the discontinuous timeline. Shared subgraphs with ambiguous runtime scopes
do not receive guessed canvas breakpoint keys.

The HTTP bridge expects the socket path relative to its configured `--runs`
directory. The published absolute `socket_path` cannot be submitted unchanged.
Connection is explicit; the bridge does not discover executions or infer an
identity from an authoring file. Unix socket proxying requires Linux `O_PATH`
and `/proc/self/fd`, and the socket must belong to the current user with mode
`0600`.

Dispatch pause prevents new nodes from starting; active work continues to a
settled boundary. Resume permits further dispatch. Single-step selects a real
ready invocation while the dispatcher is paused and idle. Cancel targets the
whole execution or a selected active scope. Breakpoints replace the execution's
complete set of scoped node keys. None of these actions rewrites authoring YAML
or rewinds a physical frame.

The server publishes its control endpoint immediately before running, so a
browser connection cannot guarantee pausing before the first node. There is no
initial breakpoint or start-paused option in the current Blueprint settings.

Command responses acknowledge acceptance. The current `command_status` returns
the original receipt; observe snapshots and events to determine when pause,
single-step or cancellation takes effect. If a response is lost, retain the
original command ID and query its status. Do not issue a replacement command with
a new ID while the result is unknown. Revision conflicts require refreshing
state before a new user decision.

Runtime displays must use retained evidence: raw metric value, normalized score,
pass result and validity are separate. Unknown evidence is not zero or false.
Mission event times describe scheduling and invocation lifetimes, not
authoritative physical control ticks. A changed draft must not be presented as
the definition currently executing. After the execution's endpoint closes, use
**Historical reports** to read the final `execution.json` from the existing Run lifecycle.

## Inspect historical reports

1. Open **Historical reports** and select the original `execution.json` written
   by Mission with the file picker. Preserve its bytes; do not use a reformatted
   copy. Switching views disconnects live polling; reconnect explicitly
   after returning to the canvas. It sends no pause or cancel command to Mission.
2. Optionally paste the same execution's `mission.blueprint.report` event before
   selecting the file. The reader compares the complete identity, byte count and
   SHA-256. After editing the event, choose **Reload with current publication**
   to check again. Without an event, the view labels the identity as a local file
   claim. Matching a supplied event does not authenticate its origin.
3. Inspect execution state, final Mission outcome and final evaluation separately.
   Missing evaluation is not a zero score. Node instances and retained events use
   pages of 100 records. Evicted early events are identified as a retained interval.
4. Load actual inputs, node outputs, frozen definitions and authored inputs on
   demand. Values carrying an independent digest are displayed only after checking
   it, retaining the original JSON numbers and text. File snippets without such a
   digest are labeled separately. **Close historical report** releases the file
   and parsing worker.

With evaluation configured, the runtime samples a fresh final report when the
flow returns, including explicit failure and exhausted retries, within the
remaining total execution budget. Early total timeout, cancellation, fatal
generation change or unknown settlement may leave `evaluation: null`. Read the
terminal state and the execution result's `error.code` and `error.message` for
the reason; `mission_outcome` and `terminal_error` also record plugin finalization
failures. Missing evaluation means no final report, not zero or a failed pass
criterion. Scoring never extends the execution budget, crosses generations or
bypasses settlement to create a result.

Files are read in a browser worker without uploading to the bridge or opening
paths declared by publication events. The viewer offers no historical execution
controls or checkpoint restore. History cannot settle unknown live command
receipts. Its read-only view hides author properties and runtime controls while
retaining author drafts.

The reader accepts existing `mission-execution/1` artifacts with explicit limits:
128 MiB per file, 64 MiB per value and retained value directory, 100,000 nodes,
10,000 retained events, JSON depth 128 and a 64 KiB publication event. File
snippets such as frozen definitions have a separate 128 MiB total budget, with
the same 64 MiB per-snippet limit. Header
metadata and each node/event page are limited to 1 MiB. Requests have a total
30-second budget, with at most 32 pending requests; value reads are serialized.
Closing the file or timing out terminates the worker. Exceeding a limit rejects
the read explicitly without changing the original Run artifact.

## Transport limits

The default bridge accepts authoring/static files up to 8 MiB, layouts up to
1 MiB and encoded HTTP bodies up to 12 MiB. Runtime queries are bounded and paged:
node/event pages contain at most 200 entries, while value pages contain at most
32 KiB of canonical JSON bytes encoded as base64. Event retention gaps require
a fresh revision-consistent snapshot. These limits apply equally to the editor
and other clients of the same bridge.

## Frontend checks

```bash
conda run -n isaac6 npm run check
conda run -n isaac6 npm test
conda run -n isaac6 npm run build
conda run -n isaac6 npm run test:e2e
```

Browser tests require an available Playwright browser. To use an already
installed Chrome without downloading another browser:

```bash
conda run -n isaac6 env PLAYWRIGHT_CHANNEL=chrome npm run test:e2e
```

Their fixtures use the real HTTP bridge, Unix control transport and Mission
dispatcher with control-only nodes in temporary directories. Historical cases
generate files through actual Runtime export and EvaluationService computation.
These tests check authoring, report reading and interface behavior; they do not
launch a physical simulator or validate real robot motion.

## Named outlets and joins

Open a `mission-blueprint/3` file or choose **New Blueprint** in the palette.
New drafts support undo. Old formats are rejected; convert them offline before
opening. Standalone graphs and embedded Scenario/Run graphs share layout and
file-conflict protections.

Actions and evaluations expose `success` and `failure`; Switch nodes expose
their named conditions, default and failure outlets. Dragging a line appends a
target in the source node’s `next` list: the selected outlet activates
all of its outgoing branches concurrently. The inspector's connection controls
perform the same operation and can remove individual stable edge IDs. Logic-node
container body/member controls remain available, separately from outcome edges.
The Python compiler validates reachable outcomes, ownership and bounded flow.

A Join exposes one input handle for each declared branch slot. Set AND or OR,
select the fork outlet, and add/remove named inputs in the inspector. Alternative
success/recovery paths may enter the same slot; two parallel arrivals may not.
For a simple fan-out with direct, unextended branch nodes, **Add AND join** or
**Add OR join** creates the join, derives its fork/slots and writes all incoming
edges. Extended recovery graphs require explicit completion-tail connections.
The canvas displays the selected join mode. OR cancellation and settlement are
runtime behavior, not canvas-only styling; cancelled instances remain visible.

Evaluation nodes are peers of Action. Motions belong only inside Action recipes. Their mode controls select
`measure`, `check`, `await`, or `maintain`, and their metric ID references the independent
`scenario.evaluation` catalog. Selecting `await` supplies editable initial
`stable_ticks: 1` and `timeout_s: 5` when no boundary is present. `maintain` needs
an explicitly chosen completion boundary. The lifecycle inspector writes
`stop_when: {node, event: settled, boundary: logical_completion}` and `ready_after`;
the canvas shows these relations as dashed lines, distinct from outcome edges.
Edit these relations in properties. They neither redefine ordinary AND nor
promise a final physical-tick observation. Unsupported physical cutoffs remain
explicit validation errors.

Use `mission-evaluation/2` for a metric catalog without mandatory final scoring.
Omitting `report` produces no final score; an explicit report has
`boundary: execution_end`, a nonempty `metrics` selection, and `aggregate` rules.
The complete configuration editor preserves both versions and unchanged comments.
Evaluation mode `measure` preserves read-only measurement semantics even when
the pass predicate is false. Select `check` when that predicate should control
execution success. Old node kinds are rejected.

Live and historical views read actual node instances, evaluation output,
join winner and cancelled branches through the existing control/artifact
contracts. A supplied `domain_id` is shown in instance details, distinguishing
fork/attempt activations. Frozen definitions and edges load from the original
artifact. No report is inferred from a catalog-only execution.

## Checkpoint authoring and return edges

The palette includes `checkpoint`; select save or restore in its inspector.
Only restore exposes `max_restores` (default 3) and the `exhausted` outlet.
Outgoing edges may point back to the same or an earlier node. Dedicated `retry`
and `loop` types are removed; server validation proves branch/container boundaries
and bounded activation. These controls edit the YAML; they do not issue a live
checkpoint restore command. See the [contract](../docs/design/blueprint.md).

Blueprint nodes can declare optional `after` completion prerequisites. Ordinary nodes forward after finishing; only candidate entry nodes declare `feedback: true` to confirm an owning `choice` fork after success. The inspector edits this node role and draws completion prerequisites as dashed relations. Creating or changing a choice join updates its candidate feedback flags. Authored connections stay in node-local `next`; there is no event selector. See the [flow contract](../docs/design/blueprint.md).
