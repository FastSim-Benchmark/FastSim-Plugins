# FastSim Record

[English](README.md) | [简体中文](README.zh-CN.md)

`fastsim-plugin-record` is the official asynchronous recorder for FastSim. It consumes
portable Runtime, Control, plugin-event, and Observation streams and writes one
self-describing `fastsim-recording/1` (`.fsr`) primary artifact.

The package is a `data_consumer`. It does not own simulation authority, import a
simulator SDK, or receive a backend object, host path, or file descriptor. Installing
the package only registers its component catalog and runtime factory. A Run pays the
recording cost only when `plugin://fastsim/record` is selected.

## Status

Version `0.2.0` is the first Record distribution aligned with FastSim Core
`0.1.0a5` and `fastsim-recording-format==0.1.1`. It uses Core's exact
`FinalizerRegistrationRequest`, `FinalizerResult`, and `TerminalSemanticCut` values,
commits only after consuming every selected source through the cut, and reports its
required finalizer result back to the Core terminal coordinator. The remaining release
gate is real-backend DROID recording and cross-backend Replay evidence.

The `0.2.0` identity is intentional: terminal coordination, capture-failure
propagation, and reset-generation handling changed after the earlier `0.1.0`
checkpoint. The catalog retains that old manifest for existing locks; new compilation
selects `0.2.0`.

Camera capture is also intentionally rejected for now. It requires Core to publish
individually stamped camera-channel envelopes so numeric and media lanes can remain
independent without duplicating a global recording sequence.

## Installation

Python 3.11 and 3.12 are supported. Install the matching Core and format packages
before the plugin:

```bash
python -m pip install "fastsim==0.1.0a5" \
  "fastsim-recording-format==0.1.1" \
  "fastsim-plugin-record==0.2.0"
```

For a source checkout:

```bash
python -m pip install /path/to/fastsim-next
python -m pip install /path/to/fastsim-plugins/packages/fastsim-recording-format
python -m pip install /path/to/fastsim-plugins/packages/fastsim-plugin-record
```

The installation publishes two entry points:

- `fastsim.components / fastsim.record` exposes the component catalog.
- `fastsim.plugins / fastsim.record` exposes the managed plugin factory.

## Minimal configuration

Add the plugin to a normal FastSim v2 Run. Component defaults are merged by the
FastSim compiler:

```yaml
schema: fastsim/2
name: recorded-run
backend: isaaclab

scenario:
  scene:
    robots:
      robot:
        use: robot://example/robot

plugins:
  record:
    use: plugin://fastsim/record
```

The default observation mode is `all_numeric`. If the scene declares no numeric
channels, Record does not request an Observation grant or create an Observation pump.
To record only lifecycle, control, and plugin events, make that choice explicit:

```yaml
plugins:
  record:
    use: plugin://fastsim/record
    config:
      streams:
        observations: {mode: none, include: {}}
```

## Advanced configuration

The following is a currently executable configuration. It records one required joint
channel and keeps all lanes lossless:

```yaml
plugins:
  record:
    use: plugin://fastsim/record
    config:
      output:
        name: episode.fsr
      streams:
        lifecycle: true
        events: true
        control: true
        observations:
          mode: explicit
          include:
            joints:
              channel: robot.joint_position
              required: true
              every_n_samples: 1
        cameras: {}
      queues:
        critical:
          max_items: 4096
          max_bytes: 67108864
          overload: fail_run
        numeric:
          max_items: 2048
          max_bytes: 268435456
          overload: fail_run
        media:
          max_items: 64
          max_bytes: 536870912
          overload: fail_run
      batching:
        max_items: 256
        max_bytes: 16777216
        max_sim_duration_s: 1.0
      finalize:
        requested_timeout_s: 60
        preserve_incomplete: true
        postprocessors: {}
```

`lifecycle`, `events`, and `control` currently must remain `true`; the global capture
source mask is compiled before plugin startup. Observation downsampling values other
than `every_n_samples: 1`, camera entries, postprocessors, and
`preserve_incomplete: false` fail during `prepare` instead of being silently ignored.

Lossy policies (`degrade_recording`, `drop_oldest`, and `drop_newest`) are valid only
when every stream in the numeric or media lane is optional. The critical lane and any
lane containing a required stream use `fail_run`.

## Asynchronous and performance semantics

Record uses three bounded lanes:

| Lane | Content | Overload rule |
| --- | --- | --- |
| `critical` | lifecycle, control audit, control results, plugin events | `fail_run` only |
| `numeric` | selected non-media observations | lossless or declared optional loss |
| `media` | camera and other large media envelopes | reserved until stamped camera envelopes land |

Each subscription has a dedicated pump. A pump validates an immutable, already
stamped envelope and calls non-waiting `try_publish`; it performs no encoding,
compression, hashing, file access, or worker join. Lifecycle, plugin events, and
observations request atomic history-plus-live subscriptions from global recording
sequence `1`, so activity published before Record's `prepare` boundary is not lost.
Control subscribes before control producers start.

One worker thread owns the opaque write lease. It merges all lanes by global sequence,
encodes payloads, and writes bounded batches. A batch is flushed when any configured
limit is reached:

- item count;
- conservative admitted byte count; or
- simulation-time span across sorted records in one generation.

Generation changes close the current batch. Finalization always flushes the remaining
partial batch. A slow or stalled output cannot block simulation publication; required
queue overflow is latched as a fatal recording error. An enabled-only monitor turns a
latched pump, lane, or worker error into one normal Core completion request. If another
source already won completion, the required finalizer still reports the failure and
prevents false success.

## Output, validation, and failure behavior

The intended output transaction is:

```text
open write lease -> write/flush/close -> seal
  -> open exact opaque readback lease
  -> full FSRReader validation + full-file SHA-256 on the worker
  -> close readback lease
  -> confirm_validation(exact_lease, immutable_receipt)
  -> commit
```

The validation receipt identifies the validator schema/profile, validated byte count,
full-file SHA-256, FSR footer identity, and completion identity. Commit is never
attempted after corruption, an unexplained global sequence hole, a missing terminal
cut, encoder bound violation, worker timeout, or wrong readback-lease identity.

Declared optional loss is written as an exact ordered `GapRecord` and marks the primary
artifact `degraded`. Required-stream loss is fatal. Calling `close` before successful
finalization aborts the output transaction. Preservation and publication of an
`.incomplete` staging artifact are controlled by trusted Core `RunOutputPolicy`, not by
a plugin-selected host path. The authored `preserve_incomplete` field currently must
remain `true` and does not override deployment policy.

When the Host cancels a finalizer at its absolute deadline, Record cancels its pumps
and writer but does not call the public unbounded transaction-abort path. Core owns the
deadline-bounded lease revocation and incomplete-file quarantine. This keeps a stalled
filesystem from converting terminal cleanup into an unbounded application wait.

## Verification

From the `fastsim-plugins` repository:

```bash
PYTHONPATH=/path/to/fastsim-next/src:\
packages/fastsim-recording-format/src:\
packages/fastsim-plugin-record/src \
python -m pytest packages/fastsim-plugin-record/tests -q

python -m ruff check \
  packages/fastsim-plugin-record/src \
  packages/fastsim-plugin-record/tests

cd packages/fastsim-plugin-record
PYTHONPATH=/path/to/fastsim-next/src:../fastsim-recording-format/src:src \
python -m mypy --config-file pyproject.toml
python -m build
```

The current package suite covers bounded overload and exact gaps, concurrent loss
accounting, global ordered merge, reset-generation seek, all four batch-flush paths,
slow and stalled writers, worker-only encoding, startup-history replay against real
Core source objects, exact terminal cuts, normal/failed/cancelled/stopped completion,
required-finalizer precedence, finalizer timeout, capture-failure propagation,
fault-injected prepare cleanup, corrupt readback, exact lease identity, idempotent
stop/close, dual-Python source tests, isolated Wheel dependency resolution, `pip
check`, installed entry-point discovery, and source-isolation checks. Real simulator
Record and cross-backend Replay evidence belongs to the integrated backend acceptance
phase and is not implied by these package gates.

## License and authorship

Author: Hofee <lexhofee@gmail.com>

The package currently uses `LicenseRef-Pending` until the repository license is
finalized.
