# FastSim Model Host

`fastsim-plugin-model` `0.2.6` is the simulator-facing Host for model control
sources on FastSim Core `0.1.0a12`. It separates model semantics and communication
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
  -> Model Host + Control Producer Kit 0.2.6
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
environment containing `fastsim==0.1.0a12`:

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
  inference request;
- `receding_horizon` requests a successor when canonical
  `ChunkProgress.applied_frames` reaches the configured trigger, then uses Core's
  replacement operation and verifies the predecessor terminal evidence.

At most one inference request is in flight. Generation changes cancel and discard
old work before a new observation is requested. Remote monotonic timestamps are
diagnostic only; deadline and control provenance use the Host's local receive time.
Transport open, request, and close operations are bounded. A remote exit or timeout
cancels only Model-owned execution and does not close a shared control session.

## Verification scope

The deterministic reference vertical verifies an independent fake remote process,
exact 40-to-20 horizon replacement, reset fencing, timeout and remote-exit cleanup,
installed Adapter/Transport discovery, and canonical FastSim control admission. It
does not claim that a real learned model or model runtime has been validated.

See [Model Host conformance](docs/model-host-conformance.md) or the
[简体中文版本](docs/model-host-conformance.zh-CN.md) for the evidence boundary.
