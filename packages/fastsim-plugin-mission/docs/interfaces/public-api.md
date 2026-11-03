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
capture, materializer, or backend modules. Every PoseMotion supplies one named
`target` (`pose` plus zero or more `trans` relations). Pose candidates, live
root-frame facts, and attachment-backed relations are closed from the same
capture before Mission evaluates the final pose and makes the cuRobo v2 pose
call. The target calculation neither chooses a solver nor declares a controlled
link. A non-same-state arm
trajectory is submitted only after standard strict revalidation yields the
one-shot public planning handle for the exact multi-frame `ControlChunk`.

Immediately after coherent capture `C1` is acquired—and before any geometry
resource or collision-world materialization—Mission binds every non-carrier
locked-joint position from that capture into cuRobo's fixed transforms and
rebuilds the native model. Active axes from the same `C1` become the planning
start state; frozen carrier x/y/yaw also use captured positions. When the backend's
effective model contains the complete ordered x/y/yaw prefix, that prefix is
active without an additional configuration switch. Mission rebases its captured
position to `(0, 0, 0)` for cuRobo, restores the solver trajectory to physical
joint coordinates, and checks physical velocity against the 0.02 SI units/s stationary gate at both
capture and sealed revalidation, and submits carrier plus arm as one resource
and one `ControlTrack`. Mission then publishes
`mission.curobo.locked_state.verified` for the resulting `C1`-bound effective
lock state. Schema
`fastsim-mission-curobo-locked-state/4` includes `ordinal`, `attempt`, `solver_profile`,
`capture_id`, `generation`, `sim_tick`, locked-joint IDs/count/state SHA-256,
the capture-derived `locked_joint_source`, `locked_position_model_bound`, and
frozen- and planned-carrier identities. Split profiles publish an empty carrier
tuple and null digest; frozen whole-body profiles publish the complete zero
x/y/yaw tuple; planned profiles report `atomic_with_arm` physical base
submission. The sealed capture only validates captured values, drift, and the
planned-carrier stationary gate; it does not refresh the model. Planned
execution provenance uses `fastsim-mission-arm-control/2` and binds the full
carrier trajectory plus both stationary-capture digests.

Before the real v2 `plan_cspace` call, Mission publishes one
`mission.curobo.alignment.sample` event and a public visualization snapshot.
The snapshot contains solid entities read from the actual loaded collision
checker: `curobo_world.collision_bodies`, `curobo_world.robot_spheres`, and,
when a payload is attached, `curobo_world.attached_spheres`. It no longer
publishes mesh wireframes, sphere wireframes, root frames, or link-error
segments. The snapshot also carries the `mission.curobo.alignment` metric
series. The fixed alignment
thresholds are not a public configuration surface. A transition is also
published as `mission.curobo.alignment.alarm`: failure is immediate, duplicate
steady-state alarms are suppressed, and recovery requires three consecutive
accepted samples.

For a successful same-state acceptance, `mission.capture.completed` and
`mission.curobo.capture.completed` (`fastsim-mission-curobo-capture/5`) report the coherent capture identity,
3 m world-filter policy, collision count, captured geometry count, payload
exclusions, captured robot-root world pose, and any planned-carrier
stationary-start evidence. The admitted/excluded obstacle
partition is carried by the alignment sample and visualization metric metadata.
Entity rendering is built only from admitted loaded-checker facts; objects
excluded by the 3 m world filter enter neither numeric cuRobo geometry validation
nor the visualization entities.
For `acquire` and `pick`, only the `grasp` PoseMotion receives a request-scoped
target-contact policy. For an object/object-link pose, its alias must exactly
match the unique attach-tail alias and both frozen maps must resolve to the same
Scenario entity. World/robot/EE poses carry no object alias, so the frozen
attach-tail alias alone identifies that target. The entity must have exactly
one collision object and at least one collision ID; Mission disables all and
only those IDs for both alignment materialization and pose planning.
`pre_grasp` and every other Motion use an empty policy. The capture and
postprocess payloads include the bounded sorted ID sample, count, SHA-256, and
`request_only` scope; the retained source world is unchanged.
These events and overlays are observation interfaces; they do not grant control
authority or replace a sealed submission handle.

Kinematic Motions never carry attachment state. A standalone
`PhysicalAttachmentMotion` selects its physical control group with `arm`. A
standalone `CuroboAttachmentMotion` instead selects only a solver profile; the
solver's native model joint layout must uniquely match one control target for
the Action robot.

If a typed cuRobo `MotionPlanResult` is non-successful, Mission publishes
`mission.curobo.plan.failed` with schema
`fastsim-mission-curobo-plan-failure/2` before propagating the original contract
error. The bounded, JSON-safe payload binds the motion ordinal/profile/operation,
capture identity, exact start joints, joint or sampled pose goals and goal digest,
plan status/timing/errors/diagnostics, collision-world counts and object digest,
payload exclusions, request collision-policy evidence, and attachment revision/state digest. Failure to publish this
additional observation is attached as a note and never replaces the planning error.
Each cuRobo profile may set `motion_plan_max_attempts` (default `30`); Mission
copies that positive bound into every pose and joint planning request without
changing the profile's end-to-end `motion_timeout_s` fence.

When a physical payload is attached, the alignment event's
`attached_sphere_fits` records the requested budget (default 16), actual active
count, configured capacity, sphere-set digest, public fitter mode/seed, and
coverage/gap/protrusion/volume metrics. With `fast`, the actual count may be lower
than the budget and full coverage is not an acceptance requirement. `bounded`
requires `full_volume_covered` and its verified outward bound. `rim` reports
`rim_contour_covered: true`, a positive `rim_verified_margin_m` from converted
and native-readback contour witnesses, and `full_volume_covered: false`.
It certifies the outer convex contour height band rather than the plate centre
or volume. Missing, invalid, or over-capacity sphere facts fail closed. The
combined base and payload evidence catalog is bounded to 32,768 spheres,
matching the native signed-int16 index capacity; facts are never truncated.
This catalog bound does not override individual payload allocation limits. The
effective fitter is selected by `attached_object_sphere_fit_overrides` for an
exact object ID, falling back only to the configured default policy for an
unmatched ID; algorithm failure never falls back to another fitter.

## Independent attachment settlement

A standalone physical attachment Motion uses the optional public
`scene.command` service. `mission.attachment.settled` reports the deterministic
command/attachment identities and the newer capture that closed the scene and
collision-geometry records. `mission.attachment.failed` and
`mission.attachment.settlement_unknown` preserve failed or cancellation-boundary
evidence. These events mirror public authority results; Mission does not keep a
second physical attachment registry. The verified physical facts feed later
physical-world and navigation captures.

A standalone cuRobo attachment Motion rebuilds and applies that solver
profile's context, using the native attachment parent link declared by the
solver configuration. `mission.curobo_attachment.settled` records the explicit
logical transition. It neither reads nor changes physical attachment state.
