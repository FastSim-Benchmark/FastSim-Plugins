# Mission Blueprint checkpoint: necessity and proposed design

[English](blueprint-checkpoint.md) | [简体中文](blueprint-checkpoint.zh-CN.md)

- Status: deferred to a later stage at the user's request. This phase does not
  implement graph checkpoint save/restore; future FastSim public contract changes
  still require explicit authorization. The capability is not implemented or certified.
- Scope: resume the complete Blueprint graph at a globally settled leaf boundary,
  including parallel branches, retry/recovery, loops and subgraph calls.
- Ownership: Mission owns workflow continuations; FastSim owns the world capture
  transaction and Core-owned effect state; each participant owns its own state.

This report records a bounded, read-only review of the current contracts. It does
not establish that an arbitrary graph can already be restored. Proposed phases,
fields and capability checks below are design requirements, not available APIs.

## 1. Goal and explicit exclusions

A successful restore must continue from the saved control and data-flow position
against the corresponding physical and participant state. A completed operation
at that checkpoint must remain completed. Starting again at `entry`, replaying
successful nodes, or restoring only an ordered Action list does not meet this
goal.

The initial scope permits any supported graph topology at a settled boundary. It
does not promise capture halfway through an accepted Motion, an unfinished fixed
Action recipe, or an effect whose settlement is unknown. It also does not promise
bit-exact native simulation, identical future collision outcomes, or restoration
of external systems that do not participate in the transaction. Those are
separate capabilities requiring separate evidence.

## 2. Current contracts and the actual gap

| Current evidence | What it establishes | What it does not establish |
| --- | --- | --- |
| [FastSim public checkpoint service](../../../../../fastsim/src/fastsim/runtime/checkpoint.py), `CheckpointService` | `fastsim.checkpoint@1` exposes `create`, `restore`, `save` and `load`. | A public transaction spanning plugin continuations and Core-owned effects. |
| [Checkpoint authority commands](../../../../../fastsim/src/fastsim/integrations/unirobosim/_checkpoint.py), `_CaptureCommand`, `_RestoreCommand`, `_idle_control_error` | Capture/restore execute atomically on authority and reject a globally active or queued control executor. | A continuously held global mutation barrier before and after that authority operation. |
| [Checkpoint file codec](../../../../../fastsim/src/fastsim/integrations/unirobosim/_checkpoint.py), `_write_checkpoint` | `.fsc` v1 stores world payload, physical identity metadata and persistent control targets. | Mission continuations or a registry of plugin/Core participants. |
| [Core fluid owner](../../../../../fastsim/src/fastsim/integrations/unirobosim/_fluid_emitter.py), `_Emitter` and `FluidEmitterRoot` | Emission has Core-owned allocation, timing and reservoir state in addition to physical particles. | Inclusion of that owner state in the existing `.fsc` payload. |
| [Isaac Lab checkpoint implementation](../../../../../UniRoboSim-isaaclab/src/unirobosim_isaaclab/world.py), `create_checkpoint` and `restore_checkpoint` | The selected backend advertises `CheckpointFidelity.PHYSICAL`. | Native internal, plugin or external state equivalence, or bit-exact replay. |
| [Mission runtime](../../src/fastsim_plugin_mission/blueprint/runtime.py), `_flow`, `_container`, `_parallel_children` | Execution positions and scopes currently live in recursive coroutine locals. | A serializable continuation representation. |

The omitted Core emitter state includes `started_tick`, `first_particle`, reserved
and emitted particle counts, fractional emission `accumulator`, `flow_time_s`,
enable/flow/terminal state and stop reason, as well as the root's `_next` allocation
cursors and `_reservoirs` balances. Restoring particle positions without these
owners can allocate a particle range again, refill a consumed reservoir, or change
subsequent emission. Mission must not reconstruct or access these private fields;
their FastSim owner must participate through a public contract.

Runtime pause is also insufficient: [application lifecycle](../../../../../fastsim/src/fastsim/application/composition.py)
does not itself suspend plugin execution, and [authority admission](../../../../../fastsim/src/fastsim/runtime/kernel.py)
does not prohibit scene-authority writes merely because the Runtime is paused.
An instantaneous empty control queue is not a
lease that prevents a later submission or another state owner from changing the
world while Mission serializes a sidecar.

The time boundary is asymmetric. Startup restore establishes the world before
plugin preparation in a new Run at tick zero; `_complete_startup` in the checkpoint implementation publishes that initial
commit. An in-Run restore retains the current runtime tick/generation rather than
rewinding their identities. A restore fence therefore cannot rely exclusively on
generation changing. Workflow history, physical publication identity and restore
epoch must be represented separately, and owner timing must be explicitly rebased
where the destination timeline differs.

## 3. Mission must own explicit continuations

`snapshot()` is an inspection view. `export_execution()` requires terminal state,
drained tasks and empty reservations. Neither contains enough state to restart a
live computation. Saving the activation counter does not identify which child
result has already been merged or which successor has already been selected.

The scheduler needs serializable continuation frames instead of treating the
Python coroutine stack as its state. Coroutines may still perform bounded leaf
work, but they must report outcomes to one owner that atomically commits the
outcome, updates its scope, selects the next phase and charges the applicable
budget. No restore may infer these transitions from the presence of a log line.

| Frame or state | Required continuation data |
| --- | --- |
| Flow and Sequence | Current node/child index, accumulated results, selected successor and whether child completion has been committed to the parent. |
| Branch | Resolved boolean, selected branch and the decision's commit state. A committed decision is not evaluated again on restore. |
| Parallel | A frame/context for every branch, stable branch order, pending set, completed outcomes, selected winner where applicable, and cancellation/join settlement phase. |
| Retry | Attempt number, body/recovery phase, failure outcome, recovery locals and whether the next attempt has been charged. |
| Loop | Iteration number, before-condition/body/after-condition phase, condition decision and the current iteration's isolated context. |
| Foreach | The resolved immutable item collection, cursor/current item, isolated iteration context and completed results. Do not resolve the item source again. |
| Subgraph | The specific call instance, graph definition identity, admitted inputs, child context, return destination and output-commit phase. |
| Wait | Predicate definition, remaining time and a suspended-wait phase. Old subscription, previous evidence and consecutive-tick count cannot continue across a restore. |
| Scope | Inputs, locals and visible node-output bindings to specific activation results, with distinct contexts for branches, attempts, iterations and subgraph calls. |
| Scheduling | Ready and resource-wait order, cancellation intent, join decisions, pause state and breakpoints. Live tasks, locks, subscriptions and semaphores are reconstructed, not serialized. |

Completed evaluation outputs remain historical values with their original stamps;
they must not be relabeled as measurements of the restored world. Pending Waits
must acquire new authoritative evidence and restart consecutive-tick counting.
New evaluations and the final report must use the restored publication basis,
even when an in-Run restore keeps the same generation number.

A conceptual minimum document is:

```text
checkpoint manifest
  identity: schema/runtime compatibility, definition/Plan/evaluation digests,
            checkpoint ID, source execution and restore lineage
  cut: transaction receipt, physical checkpoint digest, participant inventory,
       source publication identity and destination time policy
  continuations: frame IDs, invocation/parent IDs, graph/node identities,
                 phases, child return slots and container-specific cursors
  scopes: inputs, locals and activation-output references
  scheduler: ready/wait order, joins, cancellation and debugger state
  budgets: consumed activations, remaining Mission/frame time, iteration/retry
           accounting, retained-value/command limits and restore policy
  effects: logical operation IDs, argument digests, settled results and receipts
  journal: revision/event boundary, command idempotency and historical records
  values: the complete digest-verified directory referenced by the above state
```

The representation should reuse Mission's immutable definitions and bounded value
references. Query-cache entries and evictable event history cannot be its sole
authority. Persist consumed/remaining durations, not process-local absolute
monotonic deadlines. Define whether offline time consumes a budget; never silently
reset a remaining budget to its original allowance. Repeated restore limits and
the treatment of discarded post-checkpoint attempts must also be explicit.

## 4. Proposed save transaction

1. Validate graph, backend fidelity and the complete participant inventory. Reject
   an owner that can affect future execution but cannot prepare a checkpoint.
2. Stop admission of new scheduling mutations and enter a bounded checkpoint
   barrier. All participants must stop relevant writes. Existing physical leaves
   reach proven settlement; no cancellation may masquerade as successful work.
   A Wait can park without advancing its predicate or performing a physical act.
3. Bring all continuations to explicit safe phases. Commit completed outcomes and
   side-effect receipts before selecting the cut. Preserve arbitrary incomplete
   containers and branches; do not restart or collapse the graph to a sequence.
4. Under the proposed FastSim transaction, verify global control quiescence and
   capture the physical world, Core owners and prepared participant snapshots at
   the same protected boundary. Bind their identities and digests to one receipt.
5. Durably write the bounded payloads, then publish a complete manifest only after
   every required write succeeds. Partial files or unmatched physical/workflow
   payloads are not resumable checkpoints.
6. Release the barrier only after commit, or after a proven abort that leaves the
   original execution coherent. Preparation, capture, persistence and release all
   need bounded deadlines and explicit failure outcomes. An unresolved abort must
   leave dispatch stopped rather than advertise a valid checkpoint.

The effect ledger is essential at the physical-success/result-commit boundary.
Completed effects at the cut are consumed as saved results, never resubmitted.
Effects after an older checkpoint may execute again only if their state has been
reverted with that checkpoint. External effects that cannot be reverted require
an explicit idempotency/participant contract or rejection of that restore mode.

## 5. Proposed restore transaction

1. Validate the complete manifest, digests, definition and Plan compatibility,
   participant versions, resource identities, limits and the backend's advertised
   fidelity before mutating the active world. Reject incomplete or physical-only
   artifacts when full Blueprint restoration is requested.
2. Acquire the proposed global barrier and quiesce current participants. Resolve
   every accepted operation; unknown control/effect settlement prohibits restore.
3. Stage and validate all restored participant state. Restore the physical world
   and its Core owners as one transaction, including emitter allocation and
   reservoir accounting. Apply an explicit time-origin conversion for startup
   versus in-Run restore; do not infer it from old tick numbers.
4. Rebuild the saved continuation graph, contexts, queues, budgets and effect
   ledger. Retain completed activation results and create fresh runtime handles.
   Revalidate resource mappings through public descriptors, not cached handles.
5. Establish a new restore epoch and control identity so delayed pre-restore IPC
   mutations cannot affect the restored execution. Keep lineage and historical
   invocation IDs; reset subscriptions, planning/evaluation caches and Wait
   continuity. Read a fresh authoritative publication before new physical work.
6. Commit the restored execution only after every participant acknowledges the
   same boundary. Open dispatch according to the saved pause state and ready
   order. Old single-step permits must not dispatch a Motion automatically.

If restore fails after physical mutation, returning an error alone is not proof
of rollback. The transaction must either prove that all owners reverted or keep
the execution stopped with an explicit unrecoverable restore outcome. A workflow
must never run against a mixture of restored and current participant state.

## 6. Smallest justified ownership change

The necessary lower-layer change is presently confined to **FastSim**:

- A versioned public checkpoint transaction/participant capability that can hold
  the relevant admission and mutation barrier across preparation, capture/restore
  and commit/abort, with bounded lifecycle and explicit receipts.
- Core participation for `FluidEmitterRoot` and an inventory mechanism that makes
  other required state owners explicit. Omission must be a refusal, not a default
  empty snapshot.
- A persistence contract carrying participant identities, versions and bounded
  payloads together with the physical checkpoint, and validating the full set on
  load/restore.

Mission would implement its continuation and effect participant in
`FastSim-Plugins`, consuming only those public capabilities. FastSim must not
depend on Mission internals, and Mission must not copy or monkey-patch Core state.

There is currently no justification to pre-authorize changes to UniRoboSim or its
backends. The reviewed Isaac backend already exposes physical checkpoints; the
identified missing owners and transaction coordination belong to FastSim and
Mission. Any subsequently demonstrated backend limitation requires its own
necessity report and explicit authorization before changes there.

## 7. Compatibility, alternatives and refusal paths

Existing `checkpoint@1` physical operations and legacy Action behavior should
remain unchanged. Full graph restoration needs explicit capability negotiation
and a new versioned workflow/participant format. An existing `.fsc` file cannot be
upgraded into a full graph checkpoint by inventing the omitted owner state.

Refuse unsupported participant versions, missing payloads, digest/Plan/resource
mismatches, exceeded budgets, active or unknown effects, unsupported fidelity,
unavailable barriers and incompatible time policies. Preserve typed diagnostics;
do not fall back to entry replay or an empty context.

| Alternative evaluated | Reason it does not meet the full goal |
| --- | --- |
| Mission JSON sidecar plus current `checkpoint@1` | No public barrier binds the two captures; Core emitter state is still missing. A separately admitted subset with proven participant restrictions may use a sidecar, but this does not satisfy the complete-graph goal. |
| Replay from entry and skip selected log entries | Cannot reconstruct hidden contexts or commit windows reliably, and can repeat effects. Bounded/evicted events are not a durable execution log. |
| Save only the activation counter or static node status | Repeated activations and container phases remain ambiguous; resource queues and joins are lost. |
| Reuse sequential Action checkpoint resume | Does not retain parallel continuations, retry/recovery phases, loops or subgraph return contexts. |
| Restrict graphs to no effects or use only manual pause | May define a separately admitted experimental subset, but cannot establish the requested complete-graph behavior or a global write fence. |
| Read private Core emitter fields or serialize Python tasks | Violates ownership/public-interface boundaries or relies on nonportable process state. |
| Treat PHYSICAL fidelity as exact replay | Overstates the backend contract and does not restore plugin/external owners. |

## 8. Acceptance matrix for future implementation

These are required checks, not tests reported as passing by this document.

| Case | Required result |
| --- | --- |
| Sequence stopped between leaves | Completed leaf has zero new submissions; its successor executes once with the saved inputs. |
| Parallel with one completed and one pending branch | Completed branch remains complete; pending continuations resume; join outputs and resource-wait order are preserved. |
| `all`, `all_settled`, `any_success` | Preserve the actual saved decision and cancellation settlement; a completed winner is not chosen again from new timing. |
| Retry before/after recovery | Preserve attempt and recovery phase, error scope and budget; completed recovery effects are not repeated. |
| Before/after Loop and Foreach | Preserve condition phase, item collection and cursor; no duplicate iteration or leaked previous-attempt sample. |
| Nested and repeated subgraph calls | Restore distinct call contexts and return slots despite reused static node IDs. |
| Wait with partial stable ticks | Resume with a fresh subscription and zero inherited continuity, while retaining its remaining timeout. |
| Completed evaluation versus final report | Historical stamps remain unchanged; final scoring uses one fresh restored basis and never mixes pre/post-restore evidence. |
| Fluid emission and reservoir consumption | Physical state, reserved ranges, allocation cursors, emitted totals, fractional/timing state and balances agree; no reuse or unintended refill. |
| Concurrent producer or scene write during save | It is fenced for the protected interval or capture is explicitly refused; no mixed-boundary success. |
| Active Motion or unknown effect settlement | No checkpoint/restore is advertised as complete. |
| Corrupt/missing participant or incompatible Plan | Reject before world mutation. |
| Failure at each save/restore phase | No partial manifest is accepted; after mutation, either verified rollback or stopped failure, never mixed-state execution. |
| Startup and in-Run restore | Correctly map their different timeline semantics and invalidate evidence even when generation is unchanged. |
| Delayed commands, ID reuse and exhausted limits | Old execution commands cannot dispatch; event/activation lineage remains unambiguous and budgets are not replenished implicitly. |
| Native physical acceptance | Validate the declared physical fidelity and task outcomes; report its limits without claiming bit-exact or complete collision safety. |

## 9. Authorization required before implementation

This report retains the necessity and impact assessment for a deferred proposal;
no checkpoint implementation is part of the current phase. If this work resumes,
explicit user authorization of the lower-layer public
transaction/participant scope is required before creating or applying any Core
source, interface, configuration, test or documentation patch. Approval of this
report's preparation is not approval to implement that API. No protected-layer
patch accompanies this proposal.
