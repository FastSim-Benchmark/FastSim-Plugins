# Capture Glove Teleop

[English](README.md) | [简体中文](README.zh-CN.md)

`fastsim-teleop-capture-glove` 0.1.0 connects the glove's read-only USB CDC/POSIX
serial input to the existing FastSim Teleop Host. The Driver and Mapping use only
the public Teleop and Control Source SPIs. They never receive a simulator handle
or control session, and do not send commands back to the physical glove.

```text
USB CDC → bounded ASCII CSV parser → calibrated device angles
        → DeviceFrame → Teleop Host → absolute joint intents
        → Producer Kit → FastSim control → Isaac Lab viewport
```

The implemented serial/control path is tested with real POSIX pseudo-terminals,
the actual Teleop Host and the public Core executor. A local native smoke test
also connected a display copy of the original 29-joint asset to Isaac Lab/RTX:
an 8° synthetic target reached the 1° tracking-error threshold, followed by replay
of the first 100 recorded MAG angles and RGB capture through the public camera API.
The updated native smoke test used synthetic calibration, approximately 100 Hz
PTY input, 20 Hz latest-pose delivery and a 150 ms watchdog. Public control audits
and joint observations passed. No physical serial device was used; device
correspondence, renderer frame rate and device-to-display latency still require
hardware acceptance.

Core must support the optional `configuration-lock/1` compiled-plan field. This
configuration provenance is strictly validated and grants no control authority;
the existing control contract still determines permissions. This package does
not remove compiled fields or bypass control authorization.

## Requirements and installation

Use the existing `isaac6` environment containing FastSim, its Isaac Lab provider,
`fastsim-plugin-teleop` 0.2.8 and the three SPI packages listed in `pyproject.toml`.
The Driver uses Python's POSIX standard library, without pyserial or a vendor SDK.
Non-POSIX systems and unsupported baud rates fail explicitly. Scene preparation
also needs the OpenUSD SDK already provided by the simulator environment.

From the FastSim-Plugins repository, after authorizing the environment change:

```bash
conda run -n isaac6 python -m pip install --no-build-isolation -e packages/fastsim-teleop-capture-glove
```

The installed package publishes `fastsim.teleop_drivers`,
`fastsim.teleop_mappings` and `fastsim.components` entry points. The existing Host
discovers and verifies the selected component. Native startup also requires the
Core compiler and control-policy contracts to agree.

## Protocol and calibration

Records are ASCII CSV with LF or CRLF. Reads may contain partial or multiple lines.

- `MAG`: timestamp plus 28 finite encoder angles in `[0,360]` degrees. Order:
  Thumb1–5, Index1–5, Middle1–5, Ring1–5, Pinky1–4, Wrist1–4. All five fingers are
  numbered 1–5 from fingertip toward palm; MAG supplies only Pinky1–4. Incomplete
  MAG records are rejected atomically, counted, and never refresh joint-control freshness.
- `IMU`: timestamp and six raw numeric fields. No unit conversion or world-pose
  integration is inferred. The older micro-unit integer protocol differs from
  the supplied decimal-valued captures; use firmware metadata before conversion.
- `FOR`: five triples of Fn, Ft, direction. Empty direction and entirely empty
  finger triples retain their positions. A present direction is an integer in
  `[0,360]`. Force values and directions are not a deadman switch.

Unknown, invalid and oversized lines have visible counters and resynchronize at
the next newline. A partial line is never completed by a serial timeout.
`ByteFramer.finalize()` is only for an explicit offline file EOF.

The Driver emits `axis.thumb1` through `axis.wrist4` as shortest signed angular
differences from **28 explicitly configured sensor zeros**, in `[-180,180)`
degrees. The Mapping computes each absolute joint target as
`model_zero_rad + sign * radians(delta_degrees)`. It emits all 29 joints in the
configured control-group order, with one explicitly configured unobserved joint.
Out-of-range values are rejected; there is no clipping, rescaling or accumulation
from the robot's previous pose. Keep the calibrated motion away from the ±180°
ambiguity; this Mapping is not a multi-turn encoder integrator.

The earlier synthetic demo's 180° zero, uniform +1 sign, same-name correspondence,
fixed `little_j5` and ±30° limits are not hardware calibration. Model CAD zero is
also not necessarily a straight hand. Confirm each channel's mechanical joint,
sign, sensor zero, model zero, display range and missing-joint policy first.

The operator defines the physical reference pose as completely straight and
unbent. Confirm the encoder readings in that pose; this definition alone does not
set every raw encoder reading or CAD assembly offset to zero.

## Prepare a display Run

```bash
conda run -n isaac6 python -m fastsim_teleop_capture_glove.configure template \
  --usd /path/to/capture_glove.usdc --output calibration.json
```

The template uses the operator-confirmed fingertip-to-palm numbering: for Thumb,
Index, Middle and Ring, `axis.<finger>N` maps to `<finger>_j(6-N)`; Pinky1–4 map to
`little_j5` through `little_j2`, leaving `little_j1` unobserved. Wrist channels
retain same-number correspondence. `joint_names` and the control-group order
retain the source USD traversal order; the serial protocol order also stays unchanged.

The template remains `confirmed=false`. Signs, sensor and model zeros, limits and
the unobserved joint's fixed position remain blank; confirmed numbering does not
determine these calibration values. Complete and check them against the device
before setting `confirmed` to true. The setup tool refuses unconfirmed or incomplete
calibration.

Set `GLOVE_PORT` and `GLOVE_BAUD` from the device configuration, then run:

```bash
conda run -n isaac6 python -m fastsim_teleop_capture_glove.configure prepare \
  --usd /path/to/capture_glove.usdc --calibration calibration.json \
  --port "$GLOVE_PORT" --baud-rate "$GLOVE_BAUD" --output glove-live
conda run -n isaac6 fastsim config validate glove-live/run.yaml --json
conda run -n isaac6 fastsim config lock glove-live/run.yaml --output glove-live/run.lock --json
conda run --no-capture-output -n isaac6 fastsim run glove-live/run.yaml
```

Preparation creates a separate display USD, robot catalog, project and visible
Isaac Lab Run, preserving the source asset. The project explicitly loads only the
robot, Teleop Host and device catalogs with their declared trusted directories;
it does not scan other installed component catalogs. The Host still verifies
installed Driver/Mapping metadata and capability digests. Catalog paths refer to
the installation used during preparation: prepare again after moving the project
or reinstalling packages. The display copy uses the explicitly
configured ranges and initial positions, disables collision and gravity, and
adds acceleration position drives with visualization-only gains. It removes the
source asset's provisional joint velocity cap in the display copy. These changes
support visualization; they do not establish device mechanics or physical safety.
Preparation and configuration validation do not establish native tracking accuracy.
Existing output directories and calibration files are not overwritten.

The glove is placed 0.3 m above the ground so its negative-Z geometry is not
occluded by the default ground; this is only a display placement.
The visible Run uses the native Isaac Lab window. Current public configuration
does not expose native viewport auto-framing: select and frame the glove in the
window on first use. Physical-pose correspondence still requires device acceptance.
The default Dome light makes pale materials bright in native RGB smoke captures;
the current Run configuration does not expose its intensity.

## Operator enable and freshness

The protocol has no deadman field. This display adapter uses the local regular
file `glove-live/enable` as an explicit **software display-enable switch**:

```bash
set_glove_enable() {
  printf '%s\n' "$1" > glove-live/enable.next
  mv glove-live/enable.next glove-live/enable
}
set_glove_enable released
# Hold the device at its configured reference pose until the Host is DISARMED.
set_glove_enable pressed
# Stop updating the display targets:
set_glove_enable released
```

Replace the enable file atomically so the reader cannot observe a partially
written switch value.

Initial connection, device-clock rollback and watchdog require an actual neutral
frame with released enable, followed by a later pressed edge. There are no
fabricated neutral frames or automatic enable presses. Missing, invalid or
non-regular enable files release the switch and report a diagnostic. The Host
receives all 28 neutral differences, so the device must satisfy the configured
neutral tolerance on every channel.

The Driver parses the approximately 100 Hz MAG input continuously and delivers
the latest joint target at at most 20 Hz by default. The optional `max_output_hz`
setting accepts finite values in `[1,1000]`; preparation explicitly selects 20.
This delivery rate is separate from serial input and rendered frame rates. Each
100 Hz record is not promised a separate control update or rendered image.
Configuring delivery above the Host's consumption capacity can still trigger its
existing queue-overflow safety stop. A controlled CPU test reproduced that stop
with 100 Hz delivery and two 20 ms observations per update; 20 Hz delivery avoided
the same overload. This establishes a sufficient cause, not the internal reason
for the earlier native 100 Hz smoke failure.

The latest-frame mailbox coalesces superseded targets instead of replaying a
backlog. One additional actual release edge may be latched until delivery so a
rapid re-press cannot erase it. Releases, new connection epochs and disconnects
bypass the ordinary cadence; continuous released frames retain the configured
rate. An epoch change clears an older release latch. Stale releases cause a read
timeout before any newer pressed frame. No neutral/release frame is synthesized.
The total read deadline includes cadence waits, and cancellation removes timers.
Locally stale mailbox entries are rejected without changing their capture times.
Local monotonic receive time controls freshness; IMU/MAG device clocks are not
assumed synchronized. Duplicate MAG timestamps are counted and discarded; a
rollback starts a new connection epoch. IMU/FOR never renew MAG freshness.

Unplugging produces a disconnected frame and a terminal read error; restart the
Run after reconnecting. The Host cancels on release, disconnect or its watchdog.
It cannot terminate the Run through the current public contract. Driver diagnostics
retain separate parsed/coalesced/delivered MAG counts, invalid/stale/dropped
counts, terminal errors and expected unplug cleanup
errors; `telemetry` holds only the latest raw record of each type with its own local
receive timestamp. This is not a promised synchronized telemetry UI.

## Verification

From this package directory, use the workspace environment:

```bash
conda run -n isaac6 python -m pytest -q
conda run -n isaac6 python -m ruff check src tests
conda run -n isaac6 python -m mypy --strict src/fastsim_teleop_capture_glove
conda run -n isaac6 python -m build --no-isolation --outdir /path/to/build-output
```

Unit, PTY, discovery and public-control tests cover split/combined packets,
optional fields, wraparound, rejection, cancellation, cleanup, full-joint ordering,
metadata integrity, neutral/enable transitions, continuous replacement and watchdog.
Validate calibrated poses against the physical videos, then measure native frame
rate, joint tracking error and device-to-display latency before calling the live
display accepted.
