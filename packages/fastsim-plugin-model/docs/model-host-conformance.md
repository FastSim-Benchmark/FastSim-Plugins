# Model Host conformance

> Historical evidence: this report records the earlier a8 / Model Host 0.2.3
> acceptance run. It is retained for provenance and is not the current a11 release
> claim.

Date: 2026-08-26

This report covers the SDK-free Model control vertical. It uses the real FastSim
`RuntimeKernel`, `ControlChunkExecutor`, control session, Control Producer Kit, and
canonical control admission path. The backend is a deterministic DROID-shaped test
backend with a 13-joint observation; this report does not claim an Isaac Lab DROID
rendering or physics-backend pass.

The coordinated package line is FastSim Core `0.1.0a8`, Control Producer Kit
`0.2.3`, and Model Host `0.2.3`. The Adapter, Transport, and deterministic remote
reference distribution use release `0.1.3`; shared SPI packages remain at `0.1.0`.

## Contract boundary

The validated path is:

```text
FastSim observation
  -> capability-limited ObservationView
  -> ModelSemanticAdapter
  -> InferenceRequest
  -> TCP ModelTransport
  -> independent fake remote-model process
  -> InferenceResponse
  -> ModelSemanticAdapter
  -> ControlIntentBatch
  -> Model Host
  -> Control Producer Kit
  -> canonical ControlChunkExecutor
```

The fake service has no FastSim Core or Control Producer Kit dependency. It receives
and returns inference envelopes only. It cannot construct, lower, submit, replace,
or cancel a `ControlChunk`. The semantic adapter also has no control-session or
generation-token authority. The Model Host is the first and only layer that lowers
an intent into canonical FastSim control.

## 40 -> 20 exact replacement gate

The conformance case is
`tests/test_model_host_vertical.py::test_out_of_process_model_host_real_core_exact_40_20_preemption`.

The first independent-process inference returns a 40-frame arm intent. The Host does
not use simulation ticks, task counters, fixture callbacks, or a runtime pause call
as a trigger. It reads `ControlProducerKernel.progress(handle)` and starts the second
inference only when canonical `ChunkProgress.applied_frames == 20`.

Observed predecessor evidence:

| Field | Value |
|---|---|
| Chunk ID | `response-model-g2-r1` |
| Planned frames | `40` |
| Applied frames | `20` |
| Terminal status | `PREEMPTED` |

The successor is admitted through the canonical replace operation. The actuation
port records exactly 20 frames for the predecessor, two distinct chunk IDs in total,
and a normally completed 40-frame successor. All 60 applied seven-axis vectors are
compared with the two expected interpolated trajectories at absolute tolerance
`1e-12`. The structured status also proves `max_inflight_requests == 1`, zero
rejected/stale/overrun counts, positive inference latency, and a final
`SUCCEEDED 40/40` result. The Host rejects the replacement if any of the three
predecessor values above differs.

The test runtime is placed in deterministic single-step authority-clock mode once at
setup so every authority boundary is inspectable. The Model Host has no runtime
pause/resume service and does not alter that state.

## Request and response basis

For the replacement request, the accepted identifiers are:

| Field | Request | Response |
|---|---|---|
| Request ID | `model-g2-r2` | `model-g2-r2` |
| Response ID | n/a | `response-model-g2-r2` |
| Run ID | `run-model` | `run-model` |
| Generation | `2` | `2` |
| Observation ID | canonical projected observation ID | exact same ID |

The transport and Host both validate the complete basis tuple `(request_id,
trace_id, run_id, generation, observation_id)`. A mismatch is rejected before
intent lowering.

The fake remote intentionally reports peer monotonic timestamps `1`, `2`, and so
on. The accepted second response reports `2`, while the Host records a separate
local receive timestamp. Only the local timestamp is used for the request deadline
and canonical control provenance.

## Reset fence

The conformance case is
`tests/test_model_host_vertical.py::test_reset_discards_delayed_old_generation_before_any_chunk_admission`.

The fake service delays request `model-g2-r1`. FastSim resets before that response
arrives. The Host detects the new generation through the Producer Kit fence,
cancels/discards the old inference, resets the semantic adapter, and requests a new
observation for `model-g3-r2`.

Evidence:

- stale responses: `1`;
- chunks submitted from the old generation: `0`;
- chunks admitted from the old generation: `0`;
- the sole admitted chunk is `response-model-g3-r2` and applies all 40 frames.

## Verification result

The five owned distributions contain 17 tests. The complete suite passes under
Python 3.11 and Python 3.12. Ruff and strict mypy checks pass, all five wheels build,
and an isolated installed-wheel check resolves both selected adapter and transport
entry points with exact provenance and capability-lock verification. The installed
`fastsim-reference-model-service` console entry point also starts, publishes a bound
TCP endpoint, and terminates cleanly on `SIGTERM`.

Both real-Core vertical tests were also rerun from a copied test harness in an
isolated virtual environment. The Host, Producer Kit, four SPI/reference
distributions, adapter factory, transport factory, and service process all resolved
from that environment's `site-packages`; `PYTHONPATH` was unset and the default
installed-component loader was used. Result: `2 passed` with no source-tree import.

The source metadata is aligned on Control Producer Kit `0.2.3` and Model Host
`0.2.3`. The coordinated a8 package set was resolver-installed from Wheels in clean
Python 3.11 and 3.12 environments. Both environments passed `pip check`, exact-version
assertions, and installed plugin entry-point discovery. The complete source suite
against a8 passed `1063` tests with one inapplicable empty-parameter skip in each
Python version.

## Failure containment and deadline gates

Two additional real-Core regressions cover failure behavior rather than only the
successful replacement path:

- If the independent remote process exits while a Model-owned Chunk is active, the
  Host cancels only that active execution. Cancellation is serialized through the
  next authority boundary, no further actuation occurs afterward, and the shared
  scoped session remains open and accepts a heartbeat.
- If a remote accepts a request but does not respond, the Host enforces the local
  canonical request deadline, cancels the transport task, reports `TimeoutError`,
  admits no Chunk, and leaves the session open. Transport open/close operations are
  also bounded to five seconds.

The worker completion callback preserves a detailed `cancel_failed:*` status rather
than overwriting it with the outer exception type.

## Visible Isaac Lab DROID source gate

The same Host path has passed a visible Isaac Lab 3.0 / Isaac Sim 6.0.1 run against
the real DROID USD. The fake model was a separate TCP process; it received canonical
DROID observations and never imported FastSim Control. The in-scene camera produced
103 H.264/yuv420p frames at 1280x720 and 30 FPS. Native control evidence contains 20
frames from the predecessor and 40 from the successor; the Host reports exact
`PREEMPTED 20/40` then `SUCCEEDED 40/40`, with final maximum arm target error
`0.03302 rad`. Cleanup leaves zero live entities/cameras and no residual asyncio
tasks. The capture, native-control trace, and structured result are retained in the
platform integration evidence bundle under `source-model/`.

This is a source-state backend gate. The final coordinated resolver-installed Wheel
run remains required before release.
