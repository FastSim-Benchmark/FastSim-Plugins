# FastSim Model Host

`fastsim-plugin-model` `0.2.9` is the simulator-facing Host for model control
sources on the FastSim Core `>=0.1.0a15,<0.2` compatibility train. It separates model semantics and communication
from simulation authority:

```text
FastSim ObservationView
  -> installed Model Adapter
  -> InferenceRequest
  -> installed Model Transport
  -> local or remote model service
  -> InferenceResponse
  -> installed Model Adapter
  -> ControlIntentBatch
  -> Model Host + Control Producer Kit 0.2.x
  -> canonical FastSim ControlChunk
```

The Adapter selects authorized observations, encodes an inference request, validates
the response basis, and decodes it into an authority-free `ControlIntentBatch`. The
Transport performs protocol-specific I/O. Neither component receives a FastSim
control session, generation token, simulator backend, or `ControlChunk` constructor.
Only the Host can lower and submit control through its scoped FastSim session.

The package imports neither Torch nor ONNX Runtime. Framework-specific model code
belongs in an independently installable Adapter distribution. Protocol-specific I/O
belongs in an independently installable Transport distribution.

## Install the reference vertical

Install the Host, shared contracts, and deterministic remote reference into an
environment containing a compatible FastSim Core (`>=0.1.0a15,<0.2`):

```bash
python -m pip install \
  ./packages/fastsim-control-source-spi \
  ./packages/fastsim-model-transport-spi \
  ./packages/fastsim-model-adapter-spi \
  ./packages/fastsim-control-producer-kit \
  ./packages/fastsim-model-reference-remote \
  ./packages/fastsim-plugin-model
```

Start the fake model in an independent process:

```bash
fastsim-reference-model-service --host 127.0.0.1 --port 9000
```

The service depends on inference-envelope SPIs, not FastSim Core. It cannot create,
submit, replace, or cancel a `ControlChunk`. Its deterministic response is a
conformance fixture and must not be described as a trained model.

## Recommended configuration

Ordinary applications should select the installable reference preset and provide
only the remote endpoint:

```yaml
plugins:
  policy:
    use: plugin://fastsim/model
    config:
      preset: model-preset://fastsim/reference-droid
      params:
        endpoint: tcp://127.0.0.1:9000
```

The preset selects the reference joint Adapter, TCP Transport, canonical DROID joint
observation, seven arm axes, a 40-frame horizon, and a replacement trigger at 20
applied frames. It remains a normal installable component: FastSim validates its
parameters, records provenance, and includes the selected subcomponents in the Run
lock.

Advanced users can inspect an editable expanded configuration:

```bash
fastsim config materialize run.yaml --output materialized.yaml --offline --json
```

The materialized authoring contains `use` and `config` for both subcomponents:

```yaml
config:
  policy:
    use: model-adapter://fastsim/reference-joint
    config:
      binding_role: robot
      resource_group: arm
      controller_id: joint.passthrough@1
      command_space_id: joint.position@1
      horizon_frames: 40
      frame_dt_s: 0.016666666666666666
      joint_indices: [0, 1, 2, 3, 4, 5, 6]
  transport:
    use: model-transport://fastsim/reference-tcp
    config:
      endpoint: tcp://127.0.0.1:9000
      connect_timeout_s: 2.0
      max_message_bytes: 1048576
  observations:
    mode: explicit
    channels:
      joints: robot.joint_position
  scheduling:
    mode: receding_horizon
    inference_timeout_s: 2.0
    observation_timeout_s: 30.0
    execution_timeout_s: null
    poll_interval_s: 0.001
    trigger_after_applied_frames: 20
    horizon_frames: 40
    max_requests: null
```

Use this form to replace an Adapter or Transport, not to hand-copy installed
provenance. Compilation produces the exact component lock consumed by the Host:

```yaml
schema: fastsim-config-component-lock/1
identity: model-adapter://fastsim/reference-joint
version: 0.1.6
variant: "*"
manifest_sha256: <64 lowercase hexadecimal characters>
api_version: fastsim-model-adapter/1
capability_digest: sha256:<64 lowercase hexadecimal characters>
distribution: fastsim-model-reference-remote
distribution_version: 0.1.6
entry_point_group: fastsim.model_adapters
entry_point_name: model-adapter://fastsim/reference-joint
entry_point_value: fastsim_model_reference_remote.adapter:adapter_factory
config:
  binding_role: robot
  resource_group: arm
  controller_id: joint.passthrough@1
  command_space_id: joint.position@1
  horizon_frames: 40
  frame_dt_s: 0.016666666666666666
  joint_indices: [0, 1, 2, 3, 4, 5, 6]
```

The Host verifies every field against installed metadata and the selected factory
descriptor. A distribution, version, entry-point value, capability digest, or API
mismatch fails before inference begins.

## Scheduling and failure behavior

Two scheduling modes are implemented:

- `sequential` waits for the active chunk to reach a terminal result before the next
  inference request. `execution_timeout_s: null` permits an intentionally long
  chunk; set a positive value only when the application needs a wall-clock limit;
- `receding_horizon` requests a successor when canonical
  `ChunkProgress.applied_frames` reaches or crosses the configured trigger, then
  uses Core's replacement operation and verifies that the predecessor was preempted
  after the threshold and before its full horizon.

Before every inference, the Host waits for one canonical snapshot containing all
required channels with FRESH, non-None values. Absent, MISSING, STALE, or empty
required channels are retried at `poll_interval_s`; optional channels do not delay
inference. Provider ERROR samples fail immediately. `observation_timeout_s` defaults
to 30 seconds (also for older expanded configs) and bounds readiness separately from
the inference deadline. Stop cancels the wait; reset discards its old generation.
A timeout identifies the unresolved channels. No samples are combined across ticks.
Choose channel cadences that can produce a complete snapshot: a combination that
never overlaps, or complete ticks consistently missed by latest-snapshot polling,
will time out rather than produce a synthetic input.

At most one inference request is in flight. On current FastSim Core, receding-horizon
scheduling waits on the control ticket's applied-frame event and performs no periodic
progress polling. The compatibility path for older Core revisions polls only the
immutable progress ticket and never requests a full observation. The Host takes a
generation fence before Adapter decode and another
after decode, so a reset during synchronous decoding cleanly discards the stale
response before any chunk is built or submitted. Remote monotonic timestamps are
diagnostic only; deadline and control provenance use the Host's local receive time.
Transport open, request, and close operations are bounded. A remote exit or timeout
cancels only Model-owned execution and does not close a shared control session.

The current FastSim Core exposes an awaitable applied-frame threshold. A terminal
chunk also wakes the waiter, so reset, cancellation, failure, and early completion
cannot strand the Host. A reset during an outstanding remote inference request is
still noticed when that request returns or reaches its inference deadline; Adapter
and Transport SPI remain independent of Core scheduling details.

## Verification scope

The deterministic reference vertical verifies an independent fake remote process,
40-to-20 horizon replacement, a deterministic 19-to-21 progress jump, reset fencing
before and during decode, timeout and remote-exit cleanup, installed
Adapter/Transport discovery, and canonical FastSim control admission. It does not
claim that a real learned model or model runtime has been validated.

See [Model Host conformance](docs/model-host-conformance.md) or the
[简体中文版本](docs/model-host-conformance.zh-CN.md) for the evidence boundary.

## Optional native-paused inference Host

`plugin://fastsim/model-paused@0.1.0` is a separate, opt-in Host in this package.
Selecting it does not replace `plugin://fastsim/model`, its factory, or its
`plugin.py` implementation. It requires a Core build exposing the public scoped
`fastsim.physics.pause@1` service and accepts only sequential scheduling.

Keep the same explicitly configured Adapter, Transport, observations and bindings,
then select the new component and scheduling mode:

```yaml
plugins:
  model:
    use: plugin://fastsim/model-paused@0.1.0
    # Retain this run's robot bindings and policy/transport configuration.
    config:
      scheduling:
        mode: sequential
        inference_timeout_s: 180.0
        observation_timeout_s: 30.0
        execution_timeout_s: 300.0
        poll_interval_s: 0.001
        trigger_after_applied_frames: 1
        horizon_frames: 40  # Must match the configured model action horizon.
        max_requests: null
```

This is a configuration fragment, not a standalone Run. The Run must also declare
its policy, transport, explicit observation channels and control targets. The
Host passes every explicitly authorized channel to a configurable Adapter,
including named cameras such as `camera.rgb.head`, `camera.rgb.left_hand` and
`camera.rgb.right_hand`. Names must match the channels declared by the actual Run.

The Host acquires its own native pause lease. At the start of each inference
cycle, an explicit `align` stage uses Core's normal single-step operation to
prepare a complete fresh observation when sensor rates are below the physics
rate. These preparation steps are reported separately, with ticks before and
after alignment. Once aligned, the Host verifies the generation, tick and
simulation time of the model input. Physics
stays paused through request encoding, model inference, response decoding and
control admission. The Host gives the admitted chunk the native
`pause_at_boundary` idle policy, executes it, and waits for the next paused
terminal boundary before obtaining the next model input. A changed generation
invalidates the old response. Stop, model errors, timeouts and admission failures
cancel Host-owned work and release the lease. Core owns pause restoration rules,
so releasing this lease cannot resume a separately requested manual pause.

The inference and execution timeouts in this block are wall-clock deadlines. A
Mission evaluation's maximum simulation time is configured separately. A null
execution timeout uses a 300-second wall-clock safety budget for each chunk in
this optional Host.

The public `pause_status` property contains lease, execution and cleanup counts.
The `model.inference.pause` event topic publishes held ticks and simulation times
at `aligning`, `aligned`, `before_inference`, `after_inference`, `executing`, `boundary` and `released`
stages, using schema `fastsim-model-inference-pause/1`. Record can retain these
public events together with the normal simulation output. No Record interface or
scoring rules are changed by selecting this Host.
