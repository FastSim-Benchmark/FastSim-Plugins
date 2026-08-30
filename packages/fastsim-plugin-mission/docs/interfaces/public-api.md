# Public API

The supported integration API is installed discovery, not direct construction:

- `fastsim.components`: `fastsim.mission` component index;
- `fastsim.plugins`: `fastsim.mission` factory;
- component URI: `plugin://fastsim/mission`;
- Scenario value: `scenario.behavior.task`.

The root `fastsim_plugin_mission` package exports identity constants, the
factory, lifecycle implementation, and strict behavior admission function for
contract tests. Modules below `fastsim_plugin_mission.task` and
`fastsim_plugin_mission.runtime` are internal implementation and are not a
separate compatibility or application API.

`MissionExecutionState` exposes the Plugin execution phase without exposing its
private worker: `IDLE`, `READY`, `RUNNING`, `POSTPROCESSING`, `FINALIZING`, and
the terminal `SUCCEEDED`, `FAILED`, or `CANCELLED` state.

Task terminal execution terminates the enclosing FastSim Run through Core's
public `run.lifecycle` service with `MISSION_COMPLETED`, `MISSION_FAILED`, or
`MISSION_CANCELLED`. `mission.completed`, `mission.failed`, and
`mission.cancelled` remain observable events; they are not themselves the
termination interface.

## Public cuRobo acceptance evidence

Applications configure a cuRobo solver only at
`plugins.mission.config.solvers` and select it from a `JointMotion` with
`solver_profile`. They do not construct or call the internal alignment,
capture, materializer, or backend modules. `PoseMotion` is not part of this
adapter, and a non-same-state arm trajectory cannot be submitted until FastSim
provides a sealed arm-trajectory admission contract.

Immediately after the coherent planning view is acquired—and before any
geometry resource or collision-world materialization—Mission publishes
`mission.curobo.locked_state.verified` after exact closure of the
backend-resolved file-plus-overlay lock state. Schema
`fastsim-mission-curobo-locked-state/1` includes `ordinal`, `solver_profile`,
`capture_id`, `generation`, `sim_tick`, locked-joint IDs/count/state SHA-256,
and frozen-carrier IDs/position units/state SHA-256/exact-zero. Split profiles
publish an empty carrier tuple, null carrier digest, and `false`; whole-body
profiles publish the complete zero x/y/yaw tuple. No base control is submitted.

Before the real v2 `plan_cspace` call, Mission publishes one
`mission.curobo.alignment.sample` event and a public visualization snapshot.
The snapshot contains the `curobo_alignment.frames`,
`curobo_alignment.sim_obstacles`, `curobo_alignment.curobo_obstacles`,
`curobo_alignment.curobo_spheres`, and `curobo_alignment.link_errors` layers,
plus the `mission.curobo.alignment` metric series. The fixed alignment
thresholds are not a public configuration surface. A transition is also
published as `mission.curobo.alignment.alarm`: failure is immediate, duplicate
steady-state alarms are suppressed, and recovery requires three consecutive
accepted samples.

For a successful same-state acceptance, `mission.capture.completed` and
`mission.curobo.capture.completed` report the coherent capture identity,
3 m world-filter policy, collision count, captured geometry count, payload
exclusions, and captured robot-root world pose. The admitted/excluded obstacle
partition is carried by the alignment sample and visualization metric metadata.
These events and overlays are observation interfaces; they do not grant control
authority or replace a sealed submission handle.
