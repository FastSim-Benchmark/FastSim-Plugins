# FastSim Control Producer Kit

Version `0.2.8` provides optional helpers for implementing asynchronous FastSim
Core `>=0.1.0a15,<0.2` control producers. The bounded Core range follows the
public control protocol across compatible alpha releases without preventing a
Core patch upgrade. The package uses only public FastSim APIs,
defines no new plugin SPI, and publishes no FastSim entry point.

The package provides strict lifecycle state, generation fencing, heartbeat
supervision, bounded execution ownership, deterministic `ControlChunk`
construction, and explicit cleanup. Model, device, planner, and task behavior
remain the responsibility of the consuming plugin.

The Kit is the shared boundary between source-specific Host logic and FastSim
control authority. A Model Adapter, Teleop Mapping, or Rule-based planner should
produce authority-free intents. The owning Host validates and lowers those intents
through this package; the resulting canonical `ControlChunk` is still admitted,
arbitrated, preempted, and executed by FastSim Core. The Kit never writes directly
to a simulator backend.

## Receding-horizon replacement

`submit()` keeps its original single-flight semantics: a second chunk cannot
overlap an owned resource. A model-style producer that intentionally replaces
its own active horizon uses the separate additive API:

```python
first = await kernel.submit(first_chunk)
outcome = await kernel.replace(first, next_chunk)

assert outcome.replacement.chunk_id == next_chunk.chunk_id
# Usually PREEMPTED for a live receding-horizon hand-off. SUCCEEDED is also a
# truthful result when the predecessor finishes at the same authority boundary.
previous_status = outcome.replaced_result.status
```

`replace()` does not cancel the predecessor or apply commands itself. It submits
the canonical successor through the same `ScopedControlSession`; FastSim Core
decides and applies self-preemption at an authority boundary.

The replacement contract is deliberately narrow:

- the predecessor must be identified by the exact `ExecutionHandle` owned by
  this owner and scoped session;
- predecessor and successor must have the same run, session, and complete
  actuator-resource set;
- both chunks must permit preemption, so a returned successor remains eligible
  for the next horizon hand-off;
- one predecessor can reserve at most one successor, and a pending successor
  cannot itself be replaced;
- the successor and relationship are reserved before the first await;
- admission and predecessor-terminal collection share one monotonic timeout
  budget;
- a canonical predecessor result is returned exactly, including the natural
  completion race; a receding-horizon Host decides which applied-frame threshold
  is acceptable for its own policy;
- errors, timeouts, and caller cancellation never erase an execution whose
  terminal state is uncertain. It remains visible in `handles` until terminal
  proof or confirmed scoped-session close.

With `max_inflight=1`, normal ownership is one execution and a hand-off owns at
most the predecessor plus one reserved successor. In general, the transient
bound is `2 * max_inflight`; successful collection immediately returns it to the
normal bound. `cancel_all()` uses one cleanup deadline for all retained records.

## Operation and execution deadlines

Short coordination calls and long-running control execution use separate budgets.
`operation_timeout_s` bounds session observation, admission, replacement, cancel,
and heartbeat operations. `execution_timeout_s` exclusively bounds
`wait_terminal()`; its default is `None`, so a valid long chunk is not killed by
the five-second coordination default. Consumers that require a wall-clock execution
limit must set `execution_timeout_s` explicitly. Plugin stop and kernel cleanup keep
their independent bounded cancellation deadlines.

## Heartbeats across Runtime reset

A heartbeat already queued before a reset may fail with Core's public
`ControlGenerationError`. The supervisor retains that rejection as a missed
heartbeat (it does not renew liveness) and sends a fresh heartbeat on its normal
cadence. It does not catch up missed intervals in a burst after a slow reset.
Old observations, generation tokens and chunks remain invalid: observe the new
generation and build new work before submitting it.

This recovery requires both the corrected Kit supervisor and Core's typed
Runtime-generation rejection boundary. With an older Core that wraps the
rejection as `ControlServiceError`, the supervisor still exposes it as a fatal
failure. Session closure/revocation, expired liveness, backend errors, timeouts
and unexpected cancellation remain terminal; no failed chunk is retried.
