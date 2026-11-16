# Mission Scenario configuration

[Action authoring](actions.md) · [固定模型与中文说明](../interfaces/fixed-model.zh-CN.md)

`scenario.behavior` contains exactly one `task`, a `mission-blueprint/3` graph.
Actions directly select a robot and solver profile. Cartesian targets name an EE,
including QP primary, secondary, point and axial targets. No actor registry or
control-group selector belongs in task authoring.

```yaml
scenario:
  behavior:
    task:
      schema: mission-blueprint/3
      name: mission
      entry: close
      close:
        kind: action
        action:
          type: grasp
          robot: g2
          joints: {finger_joint: 0.0}
```

Motion execution supports direct JointMotion, world navigation, cuRobo joint/pose
planning, Lula pose trajectories, QP revolute interaction, and explicit fluid and
attachment operations. PoseMotion requires a cuRobo or Lula solver. Lula resolves
named goals with captured kinematics and generates a full-model C-space trajectory;
it reports `collision_checked: false`. The result is checked and projected to the
authorized controller, then resampled to its command cadence without speeding up.

The adapter derives the smallest granted control target covering all unlocked
model coordinates (or explicit joints for a direct command). Omitted direct-control
axes retain their last commanded values, initially seeded from the locked Scenario.
Solver-controlled locks use the actual motion-start capture. Extra model joints
remain part of kinematics and collision checking; they are never dropped to match
a controller. Every uncommanded model coordinate must be held throughout the result.

Navigation targets are world metres/radians. The manifest supplies the physical
planar joints and their mapping to the world. The solver profile locks all other
model joints. Region candidates share one native search and budget. A Motion's
completion remains its execution boundary; it adds no task-success evaluation.

Fluid operations require `robot` and explicit effect parameters; they accept no
EE, solver or kinematic attachment fields. A custom Action's preceding kinematic
Motion provides its source capture. Configured emitters remain manual and disabled
until the fluid Motion starts. See the [Action reference](actions.md) for recipes.

## Navigation projection budget

`plugins.mission.config.navigation_projection.max_polygons` bounds obstacle
polygons rasterized during each navigation-world build or changed-obstacle
revalidation. It defaults to `500000` and accepts integers from `1` through
`5000000`; booleans, fractional values and unknown fields are rejected.

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    config:
      navigation_projection:
        max_polygons: 2000000
```

Increasing this limit allows more geometry work and can increase build latency.
It does not remove collision geometry or change rasterization. The independent
10-million cell-work limit, resource-byte, per-mesh, costmap and timeout limits
remain unchanged. Cache hits do not consume new polygon work. World-build progress
reports phase `raster_polygons`, with the processed count and configured limit;
exhaustion remains an explicit `COSTMAP_LIMIT` error. This setting does not change
the native navigation solver's search budget or prove that a route exists.

## Arm drive-reference continuity (opt-in)

Available in Mission `0.1.46`. `plugins.mission.config.preserve_drive_reference`
defaults to `false`. When
enabled, ordinary frozen-carrier cuRobo arm motions continue from this Mission
session's last fully applied HOLD drive targets instead of resetting the drives
to the slightly different measured joint positions at each motion boundary.
Navigation, direct joint control, Lula, QP and the default arm path are unchanged.
Planned-carrier motions and joint transition routes are not supported by this
option and are rejected explicitly when continuity would be needed.

Measured positions remain authoritative for capture, FK alignment and pre-submit
freshness. Only commanded, unlocked axes with complete references in the same
run/generation/session/entity scope may continue. Differences must remain within
the existing postprocess position tolerances. No tolerance is increased.
Explicit held joints retain their captured values. First control without an owned
reference and same-state motions retain their original behavior.

For a moving motion with a different owned reference, Mission first validates the
ordinary measured-start plan, then replans the same authored goal from the owned
reference. Both plans retain the authored collision/contact policy and options.
The reference is the already active HOLD command; no corrective motion is inserted.
The submitted trajectory comes entirely from cuRobo; capture and reference freshness are checked
again before sealed submission. Failure is explicit, with no discontinuous fallback.
This adds one planning call for affected motions. It does not guarantee zero
physical tracking error or continuous velocity/acceleration between motions.

Postprocess evidence `drive_reference_continuity` records `measured_start`,
`drive_start` and `measured_plan_sha256`. This distinguishes a controller reference
from physical observations; neither is substituted for the other.

## Motion postprocessing

Every kinematic Motion has a mandatory postprocess phase. FluidMotion instead
uses its bounded renderer settlement and evidence receipt as its completion
condition. The default tolerances used by the optional live-state verification
path are:

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    config:
      postprocess:
        position_tolerance_m: 0.001
        position_tolerance_rad: 0.05
        accept_controller_settle_timeout: false
```

Without world capture, postprocessing for a submitted direct Motion verifies
Core's controller-convergence terminal result and final observation. When a
Motion submits control with world capture enabled—including profiled
navigation—Mission also acquires a static post-motion capture, rejects any
joint outside the configured unit-specific tolerance, and advances internal
state from observed rather than commanded positions. A stationary profiled
cuRobo arm Motion submits no control; its postprocess instead records the
accepted alignment sample, real cspace/pose plan, selected pose candidate where
applicable, and verified stationary waypoints from the planning capture. A
non-stationary profiled arm Motion must reach controller convergence and pass
the same observed-state postprocess boundary. No path uses an arbitrary sleep
or fabricates a controller-convergence result.

For contact tasks, `accept_controller_settle_timeout: true` admits only a
completed trajectory whose terminal reason is exactly
`control.controller_settle_timeout`. It requires world capture and still rejects
the Motion unless the post-motion captured joints satisfy the configured
unit-specific tolerances. Planning, admission, stale-capture, cancellation, and
all other control failures remain fatal.

## Optional coherent world capture

The default is deliberately off:

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    config:
      world_capture:
        enabled: false
        geometry: false
```

This preserves the direct path: no planning capture, no geometry publication,
and no geometry resource reads. Enable live public state without collision
geometry with `enabled: true`; omitted joints then retain the captured simulator
value rather than a Scenario-seeded cache value. This switch applies to direct
Motions only. Profiled navigation and cuRobo arm Motions always force
collision-aware capture, even when both values above are `false`. A Lula
PoseMotion instead forces a coherent static capture without geometry, because
this backend's task-space generation is explicitly collision-unaware.

Set both fields to `true` for a collision-aware capture. Mission reads the
coherent scene catalog/state, entity/link/articulation poses, frame transforms,
geometry catalog/transforms, and the complete resource-reference publication.
FastSim `0.1.0a20` still returns this coherent full envelope on every capture;
the separate `scene.geometry@2` service supports ID-scoped transform reads and
bounded deltas, but the current navigation path does not request it. Mission
consumes captured dynamic state by ID and uses the public batch contract to
resolve/read only the immutable resource payloads needed by the current adapter. It verifies their
public schema, byte size, and SHA-256. Mesh bounds are computed privately from
those verified bytes because the resource catalog does not provide a
`local_bounds` field. Mission does not retain provider paths or native handles.

For a direct Motion, this option does not select or emulate a solver. For
profiled navigation, Mission uses a collision-aware planning capture (`C0`) to
build the costmap and footprint, call Hybrid A*, construct the multi-frame
track, and finish the debug PNG. It then takes a fresh collision-aware handoff
capture (`C1`) and immediately calls the public standard strict
`revalidate(...)` operation. Success returns a public revalidation lease whose
`validated_at` capture is `C2` and whose `submission` is a one-shot
`PlanningSubmissionHandle`. Mission re-anchors from `C2`, validates the complete
path on the original `C0` costmap, and uses its immutable-payload cache plus the
public `C2` batch lease for a focused `C0`-to-`C2` delta check over the actual
submission path. Mission applies fixed reference-track speed limits of
`5.0 m/s` translation and `3.0 rad/s` yaw. Segment timing uses those limits and
the public target descriptor's `max_command_rate_hz`, with Mission privately
rounding the minimum interval upward to an integer cadence multiple; there is
no cadence helper or timing field in the public contract.

Only current focused evidence is sealed into an exact `ControlChunk` bound to
the `C2` dependency and observation, then submitted directly through the public
scoped control session with the one-shot handle. Navigation uses no private
Easy interface or custom revalidation callback. Strict or authority-admission
freshness performs a bounded same-plan retry with a new `C1`/`C2` pair. Only
focused stale evidence starts from a new `C0` and rebuilds the map, footprint,
Hybrid A* path, timeline, and debug evidence. Other resource, contract, solver,
authority, validation, or control failures fail closed. All captures, planning,
debug work, bounded retries, and controller settlement share one end-to-end
`motion_timeout_s`.

With the normal omitted `access` block (or `access: all`), the compiler grants
the optional service when it is available. If a deployment deliberately writes
an exact restricted access block, that block must include `planning.capture`,
`control`, and `control.targets`; otherwise `prepare` fails before simulation
control begins. A selected cuRobo arm profile additionally requires the public
`visualization` service for mandatory alignment overlays and metrics. Any Task
with a `physical_attachment` Motion requires `scene.command`; Mission also requires
collision-aware `planning.capture` to verify the settled physical attachment
record before completing the Motion.

`event.publish` is always required. Mission emits ordered, bounded progress and
terminal events; the default access policy grants it automatically.
`run.lifecycle` is also required. Mission requests exactly one matching Run
terminal outcome (`MISSION_COMPLETED`, `MISSION_FAILED`, or
`MISSION_CANCELLED`) after its own terminal event is published.

The following are rejected rather than downgraded: unknown `behavior` fields,
empty Task, legacy Task envelope fields, unprofiled pose Motions, a profile used across
both arm and navigation roles, a missing or role-mismatched solver declaration,
an arm profile whose model axes differ from the selected FastSim group,
navigation without the exact embedded-base capability, an attachment object or
link that does not close against locked/captured facts, snapshot policy,
relative local pose paths without an admission base path, invalid or oversized
external pose payloads, and evaluation input.

## Solver declarations

One `plugins.mission.config.robots.<alias>` declares the complete `fastsim-robot/2`
model and its native `tool_frames`. Independent coordinates and velocity ceilings
come from the verified URDF; acceleration and jerk construction ceilings are
provided once. Joint weights and construction seeds remain in the robot asset.

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    bindings: {g2: g2}
    config:
      robots:
        g2:
          model: /path/to/robot.yaml
          tool_frames: [right_gripper_center, left_gripper_center]
          limits: {acceleration: 4.0, jerk: 60.0}
      solvers:
        right_arm:
          robot: g2
          solver: /path/to/solvers/curobo.yaml
          motion:
            lock_joints: {except: [shoulder, elbow, wrist]}
            limits:
              velocity: {wrist: 0.5}
```

`solver` is a `fastsim-solver/1` asset, inline or a file (optionally a named
fragment). It owns backend construction, collision representation and capacities.
`motion` contains only numeric selection: `lock_joints`, `limits`, and navigation `stationary_tolerance`.
cuRobo and Lula also accept `motion.position_bounds: {joint: [lower, upper]}` for
per-motion SI position intervals within the shared construction model. See
[fixed models](../interfaces/fixed-model.md) for envelope switching and mobile Lula XY.
`lock_joints` is a list or `{except: [...]}`. All locks capture actual SI values
at motion start, including nonzero base joints. A scalar limit covers every
coordinate; a partial map overrides model defaults. No limit may exceed its
construction ceiling. QP accepts velocity limits only.

All aliases for the same `(robot, backend)` reuse the same complete model and
native instance. Their backend construction configurations must agree. Changing
locks or speed changes numeric bounds, never topology, EE inventory or collision
branches. `backend`, `role`, `config`, `profile`, `arm` and `ee` are not fields of
a Mission solver declaration. Robot and solver identity remain fixed during
runtime parameter binding. See [fixed models](../interfaces/fixed-model.md).

### cuRobo and Lula execution

cuRobo captures the complete physical joint state, robot/world alignment, geometry
and payloads once for planning. The full model is retained while motion locks
change numerical bounds. Joint GoalSets and named EE GoalSets go through one native
request. Retiming and submission preserve controller limits and captured identity.
A fresh revalidation checks the start state and captured holds before sealed
submission. Invalid selection indices, ungranted motion or changed holds fail.

The embedded planar joints are physical coordinates relative to the robot's native
root; they are not world XY. World base goals use the captured root transform.
A free base is normalized for cuRobo's local planning call and restored on return;
a held base keeps its measured values, which need not be zero. The base must be
entirely locked or entirely available, and its model prefix matches the manifest's
ordered `(x, y, yaw)` coordinates. Arm-only selection keeps those base coordinates
and collision links in the complete model.

Lula uses the same complete model and named EE goals with captured kinematics,
then generates a C-space trajectory. It does not check collisions. The adapter
verifies held joints before projecting the full path to the granted controller.
Tree planners require all physical loop-coupled joints to be locked in the selected
motion profile. Joint-limit changes cannot replace a closed-loop mechanism model.

Captured Lula first attempts one native C-space trajectory for the complete
Cartesian path. If native cubic timing rejects a boundary plateau, Mission uses
a bounded quintic B-spline instead of inserting stationary joins at each IK
waypoint. Endpoint position, velocity and acceleration are exact; position
control hulls and derivative control hulls bound position, velocity,
acceleration and jerk before sampling. This reference changes joint-space
geometry, so all named EEs are checked together at four times the command
cadence and every spline knot. The path corridor is at most 0.1 mm and 0.001 rad,
or the author's stricter endpoint tolerances. Up to three bounded IK refinements
are allowed within the original waypoint budget; failure rejects the plan.
Diagnostics identify `CapturedKinematics+BoundedQuintic` and
`mission_bounded_quintic_c2` when this timing is used. Native successful paths,
captured holds, controller cadence, collision semantics and endpoint tolerances
retain their contracts. Dense FK checks and continuous reference derivatives do
not certify collisions or the acceleration/jerk of LINEAR command playback.

See [GoalSets](goalsets.md), [axis holds](axis-hold.md),
[joint policy](motion-joint-policy.md) and [collision world](../interfaces/collision-world.md)
for the existing numerical and capture contracts. Boundary contact permissions
are planning constraints, not post-Motion task evaluation.

### QP targets

```yaml
type: custom
robot: g2
solver_profile: door_qp
motions:
  - name: turn
    kind: revolute_door
    ee: right_gripper_center
    door: {object: fridge, joint: hinge, target_angle_rad: 1.2}
    contact:
      geometry: handle_collision
      robot_frames: [right_finger]
    secondary_ee:
      ee: left_gripper_center
      target:
        name: world_to_assist
        pose:
          source: inline
          frame: world
          data:
            - name: assist
              position: [0.8, 0.1, 1.2]
              quaternion: [1, 0, 0, 0]
        trans: []
```

QP primary, secondary, point and axial targets name their frames. A contact
geometry ID grants collision permission and never selects an EE. The robot model
contains all branches; locked coordinates stay fixed. Numeric settings are applied
from the initial capture before starting the QP execution. Motion completion
continues to use its measured door-angle condition, with no added task evaluator.
See [revolute door Motion](revolute-door-motion.md).

### Independent attachments and fluid operations

```yaml
type: custom
robot: g2
motions:
  - name: close
    kind: joints
    joints: {finger_joint: 0.0}
  - name: physical-attach
    kind: physical_attachment
    operation: attach
    object: cup
    link: gripper_link
  - name: planning-payload
    kind: curobo_attachment
    solver_profile: arm_solver
    operation: attach
    object: cup
```

These operations remain separate. Closing a gripper does not create an attachment;
a physical attachment does not silently add planning collision spheres. Detach
operations likewise remain explicit. Payload geometry and fit budgets belong in
the robot/solver assets. Planner changes preserve payload topology within the
same robot/backend scope. FluidMotion retains its existing explicit renderer and
bounded emitter contract; it is placed in a custom Motion sequence after its
kinematic source Motion. See the [public API](../interfaces/public-api.md).

### Navigation

```yaml
type: navigate
robot: g2
solver_profile: navigation
position: [4.85, 2.3]
yaw: 0.0
```

The navigation solver asset selects `fastsim_navigation`; its numeric profile
leaves only the three planar coordinates unlocked. Use `goalset.region` for bounded
world station choices, including heading tolerance. One native search owns the
whole candidate set and deadline. Mission retains its captured costmap, collision
checks, retiming, stationary-start checks and sealed submission. It does not run
next-action IK or clearance evaluation after navigation has completed.

An explicit exception to joint convergence is the unprofiled joint
`completion: all_frames_applied` mode, exposed for pick closure as
`gripper.close_completion`. It requires world capture and records command
completion without contact verification; it does not enable the global settle
timeout override. See [bounded command completion](motion-joint-policy.md#bounded-command-completion).

## Physical navigation yaw bounds


See also the [Chinese motion-bound reference](motion-joint-policy.zh-CN.md#导航与移动操作的-yaw-硬限位).

For profiled navigation, Mission maps the captured raw planar yaw joint limits
onto the request's world-heading branch and sends `NavigationPlanRequest.yaw_bounds`
to native `PlanRequest.yaw_bounds`. The interval is shifted by
`world_start_yaw - current_raw_yaw`; goal headings remain equivalent modulo a
full turn. One-sided bounds use an infinite endpoint; unbounded joints omit the
interval. Continuous paths must start at the captured raw joint position and
remain within the physical interval. Per-waypoint wrapping cannot replace this
requirement. The independent execution-time physical-limit check is retained.

This requires rebuilt FastSim-Navigation bindings with `yaw_bounds`. Older
bindings reject a bounded request explicitly. No action configuration field is
needed, and robot construction limits and collision checks remain unchanged.
Bounded routes retain analytic straight/arc/rotation segments without optional
Bezier refinement, whose interior yaw extrema are not yet certified.

## Rebased manipulation yaw bounds

For mobile manipulation, Mission subtracts the captured physical yaw anchor from
both physical joint bounds and passes the local interval through
`MotionConfiguration.position_bounds`. These optional SI intervals narrow the
constructed model limits for that request; an empty map restores the defaults.
Captured holds must remain inside the effective interval. cuRobo updates its
existing native planner; unsupported adapters reject nonempty position bounds.
Mission checks every mapped physical trajectory point before control submission.
It does not wrap individual samples, which would create discontinuous commands.
