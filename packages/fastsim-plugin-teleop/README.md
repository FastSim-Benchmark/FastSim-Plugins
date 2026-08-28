# FastSim Teleop Host

`fastsim-plugin-teleop` `0.2.8` is the stable Teleop Host for the FastSim Core
`>=0.1.0a15,<0.2` compatibility train. It composes two independently installable interfaces:

- a Device Driver emits immutable `DeviceFrame@1` values;
- a Mapping converts device frames and authorized observations into an
  authority-free `ControlIntentBatch@1`.

Only the Host projects canonical observations, validates declared output
capabilities, lowers intents with Control Producer Kit `0.2.x`, and submits or
cancels canonical FastSim `ControlChunk` execution. A Driver or Mapping cannot
access a FastSim control session or simulator-native handle.

## Install the virtual reference

Install the Host, SPI packages, and virtual reference into an environment containing
a compatible FastSim Core (`>=0.1.0a15,<0.2`):

```bash
python -m pip install \
  ./packages/fastsim-control-source-spi \
  ./packages/fastsim-teleop-driver-spi \
  ./packages/fastsim-teleop-mapping-spi \
  ./packages/fastsim-control-producer-kit \
  ./packages/fastsim-teleop-virtual-reference \
  ./packages/fastsim-plugin-teleop
```

The virtual reference is an installable Driver and Mapping pair. It emits a
deterministic input sequence covering normal arm control, deadman release, watchdog,
disconnect, reconnect, neutral re-arm, a new press edge, and sequence rollback. It
is a conformance input, not a physical teleoperation device.

## Recommended configuration

The normal configuration selects the installable preset:

```yaml
plugins:
  operator:
    use: plugin://fastsim/teleop
    config:
      preset: teleop-preset://fastsim/reference-droid
```

The preset supplies the virtual Driver, DROID joint Mapping, canonical joint
observation, queue bounds, timeouts, and safety sequence. No component digest or
entry-point provenance is handwritten by the user.

Advanced users can run `fastsim config materialize` and edit the resulting
`device.use`, `device.config`, `mapping.use`, and `mapping.config` blocks. The
generated lock for each selected subcomponent has this shape:

```yaml
schema: fastsim-config-component-lock/1
identity: teleop-driver://fastsim/virtual
version: 0.1.7
variant: "*"
manifest_sha256: <64 lowercase hexadecimal characters>
api_version: fastsim-teleop-driver/1
capability_digest: sha256:<64 lowercase hexadecimal characters>
distribution: fastsim-teleop-virtual-reference
distribution_version: 0.1.7
entry_point_group: fastsim.teleop_drivers
entry_point_name: fastsim.virtual
entry_point_value: fastsim_teleop_virtual_reference:driver_factory
config:
  device_id: virtual.droid.reference
  queue_capacity: 19
  frames: <the 19 validated DeviceFrame entries from the selected preset>
```

The Mapping lock uses the same fields with
`identity: teleop-mapping://fastsim/joint-axes-pose`,
`entry_point_group: fastsim.teleop_mappings`, and its own validated `config`.
FastSim generates these fields from installed component metadata and verifies them
before the Host imports either implementation.

The reference Mapping reads the complete 13-axis DROID joint observation and selects
the seven arm axes through `joint_indices`. The fake Driver does not pre-slice robot
state and never submits a `ControlChunk`.

## Safety state machine

The Host is fail-closed:

```text
connect/reconnect/watchdog/disconnect/sequence rollback -> WAIT_NEUTRAL
new finite neutral frame with deadman released            -> DISARMED
later released-to-pressed deadman edge                    -> ARMED
deadman release                                           -> cancel -> DISARMED
```

A sequence rollback is latched for the current connection epoch. Further frames in
that epoch are rejected; only a higher connection epoch can start the neutral and
re-arm sequence. Device frames, status history, and external calls are bounded. The
Host uses a local receive clock for freshness decisions and does not import
unselected device SDKs or Mapping packages.

The Host fences the generation again after every Mapping call. If reset happens
while Mapping code is running, the completed result is discarded, the Mapping is
reset, and safety returns to `WAIT_NEUTRAL`; stale work is never submitted.

Terminal Driver or Mapping failures remain visible through `TeleopStatus` and one
`teleop.terminal_failure` event. The compatible FastSim Core contract does not grant plugins a
public Run-termination service, so the event explicitly reports
`run_termination_supported: false`. The application or Plugin Host must decide when
to stop the Run; the Teleop Host still fails closed and submits no further control.

## Verification scope

The virtual reference verifies Driver/Mapping discovery, DROID-shaped observation
mapping, safety transitions, canonical chunk submission and cancellation, and
failure cleanup under Python 3.11 and 3.12. It does not claim verification of a
physical device, vendor SDK, networked teleoperation bridge, or human-in-the-loop
latency. Those require separate hardware and backend acceptance gates.
