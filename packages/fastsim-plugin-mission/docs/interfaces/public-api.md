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
`plugins.mission.config.solvers` and select it from a `JointMotion` or `PoseMotion` with
`solver_profile`. They do not construct or call the internal alignment,
capture, materializer, or backend modules. Pose candidates and live frame facts
are closed by Mission before the cuRobo v2 pose call. A non-same-state arm
trajectory is submitted only after standard strict revalidation yields the
one-shot public planning handle for the exact multi-frame `ControlChunk`.

Immediately after coherent capture `C1` is acquired—and before any geometry
resource or collision-world materialization—Mission binds every non-carrier
locked-joint position from that capture into cuRobo's fixed transforms and
rebuilds the native model. Active axes from the same `C1` become the planning
start state; frozen carrier x/y/yaw remain exact zeros. Mission then publishes
`mission.curobo.locked_state.verified` for the resulting `C1`-bound effective
lock state. Schema
`fastsim-mission-curobo-locked-state/3` includes `ordinal`, `attempt`, `solver_profile`,
`capture_id`, `generation`, `sim_tick`, locked-joint IDs/count/state SHA-256,
the capture-derived `locked_joint_source`, `locked_position_model_bound`, and
frozen-carrier IDs/position units/state SHA-256/exact-zero. Split profiles
publish an empty carrier tuple, null carrier digest, and `false`; whole-body
profiles publish the complete zero x/y/yaw tuple. The sealed `C2` capture only
validates the `C1` values and drift; it does not refresh the model. No base
control is submitted.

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

If a typed cuRobo `MotionPlanResult` is non-successful, Mission publishes
`mission.curobo.plan.failed` with schema
`fastsim-mission-curobo-plan-failure/1` before propagating the original contract
error. The bounded, JSON-safe payload binds the motion ordinal/profile/operation,
capture identity, exact start joints, joint or sampled pose goals and goal digest,
plan status/timing/errors/diagnostics, collision-world counts and object digest,
payload exclusions, and attachment revision/state digest. Failure to publish this
additional observation is attached as a note and never replaces the planning error.

When a physical payload is attached, the alignment event's
`attached_sphere_fits` records the requested budget (default 16), actual active
count, configured capacity, sphere-set digest, public fitter mode/seed, and
coverage/gap/protrusion/volume metrics. The actual count may be lower than the
budget and full coverage is not an acceptance requirement. Missing, invalid,
or over-capacity sphere facts fail closed.

## Public attachment settlement

An attachment tail uses the optional public `scene.command` service only after
its owning Motion succeeds. `mission.attachment.settled` reports the
deterministic command/attachment identities and the newer capture that closed
the scene and collision-geometry records. `mission.attachment.failed` and
`mission.attachment.settlement_unknown` preserve failed or cancellation-boundary
evidence. These events mirror public authority results; Mission does not keep a
second physical attachment registry. The verified attachment facts feed the
central `CollisionWorld`/`RobotAttachmentState` projection used by later
navigation and cuRobo planning.
