# Nested UniSolver internal interface

This document is the authoritative internal contract for the private
`fastsim_plugin_mission.task.unisolver` subsystem. It is not a separately supported product API.
The former root package, flat scene API, and compatibility aliases are not part
of this contract.

## 1. Architectural boundary

UniSolver receives normalized state from its owning Task and routes it to one
or more solver backends. Ownership is deliberately narrow:

| Layer | Owns |
| --- | --- |
| Simulator / state adapter | USD assets and prims, frame discovery, immutable physical robot model, authoritative atomic robot/link/joint state, articulated forward kinematics |
| Task aggregate | Simulator access, exact-revision snapshot capture, reference-link Planning View compile/project/restore, solver-profile routing, one UniSolver session, cancellation, and end-to-end cleanup |
| UniSolver core | Backend-neutral collision shapes and object/link hierarchy, stable ids, revisions, framed poses, joint observations, robot-root observations |
| Solver backend | Robot kinematic model, joint limits, planning and locked joints, self-collision model, end-effector selection, native caches and solver-specific preprocessing |

For cuRobo, robot topology and the planning/locked joint name sets come from its
YAML/URDF configuration. UniSolver does not duplicate that model. A captured
`JointState.joint_names` tuple identifies and orders an observation; it is not
a second source of topology. The adapter may bind captured values to the
already-declared locked names because values are runtime state, not topology.

For Lula, the robot model comes from a Lula robot-description YAML plus a URDF.
The USD robot remains an upstream simulation asset and is not a sufficient or
consumed kinematics-model input.

USD is an upstream source of truth. The Task-owned adapter extracts collision
shapes and resolved poses, freezes a planning snapshot, and pushes only the
required values into UniSolver. UniSolver does not retain a Simulator port,
callback, simulator object, USD prim handle, or sensor buffer.

The current collision contract covers rigid objects and articulated objects
whose link transforms are resolved upstream. Deformable bodies and fluids are
outside the contract.

## 2. Packages

Within a session, `(robot_key, backend_id)` owns one backend instance. Keys for
different layouts or speed modes alias that instance. Registry extensions may
register `profile_factory(configs)` to admit all selections before allocation;
the returned backend implements `activate_profile(config)` without replacing its
native solver. Without this contract, only identical configurations may share an
instance. Switching during a solve is rejected and switching clears every alias's
planning context. An update failure invalidates the shared instance. Prepare and
close run once per instance. See [runtime profiles](../reference/robot-configuration.md).

The fixed-model `from_model()` factory differs from the structural profile factory
above: its complete public model and joint layout stay resident, while
`configure_motion()` may rebuild the private numerical planner when exact captured
holds change. Rebuilding clears loaded world, payloads and attestations; planning
requires the context to be reapplied. Identical holds with numeric limit updates
reuse the planner. Results retain the complete joint layout and public FK model.

- `fastsim_plugin_mission.task.unisolver.core`: frames, transforms, robot observations, collision values, errors,
  capabilities, `Result`, and backend registry.
- `fastsim_plugin_mission.task.unisolver.arm`: backend-neutral arm requests, results, and protocols.
- `fastsim_plugin_mission.task.unisolver.navigation`: backend-neutral navigation requests, results, and protocols.
- `fastsim_plugin_mission.task.unisolver.backends.curobo`: cuRobo configuration, conversion, lifecycle, and solving.
- `fastsim_plugin_mission.task.unisolver.backends.lula`: Isaac Sim Lula kinematics and task-space trajectory adapter.
- `fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation`: SE(2) Hybrid A* navigation adapter.
- `fastsim_plugin_mission.task.unisolver`: the aggregate session and stable solver facade used internally by Task.

Subsystem packages never expose tensors, CUDA state, cuRobo result objects, or
native navigation objects. FastSim deployments use `scenario`; the
packages listed here are private backend-implementation contracts.

## 3. Common data rules

- Length is measured in metres, time in seconds, and angles in radians.
- Quaternion order is `wxyz`; public values normalize quaternions.
- Every spatial observation has an explicit `FrameId`.
- Cross-frame inputs are rejected. UniSolver never guesses a transform.
- Joint-name order is semantic. Backends align values by name.
- Stable public values are frozen, slotted dataclasses containing Python
  scalars, tuples, mappings, enums, and `Result` variants.

`Transform` is unframed and represents a parent-to-child rigid transform.
`Pose` is a transform expressed in an explicit frame. Composition follows:

```text
frame_from_child = frame_from_parent * parent_from_child
```

## 4. Collision world

The only public 3D environment model is:

```text
CollisionWorld
  CollisionObject
    CollisionLink
      CollisionElement
        CollisionShape
```

Its value types are equivalent to:

```python
@dataclass(frozen=True, slots=True)
class CollisionElement:
    collision_id: str
    geometry: CollisionShape
    local_pose: Transform = IDENTITY_TRANSFORM

@dataclass(frozen=True, slots=True)
class CollisionLink:
    link_id: str
    collisions: tuple[CollisionElement, ...]
    object_from_link: Transform = IDENTITY_TRANSFORM
    revision: int = 0

@dataclass(frozen=True, slots=True)
class CollisionObject:
    object_id: str
    pose: Pose
    links: tuple[CollisionLink, ...]
    revision: int = 0

@dataclass(frozen=True, slots=True)
class CollisionWorld:
    frame_id: FrameId
    revision: int
    objects: tuple[CollisionObject, ...] = ()
```

`CollisionShape` is exactly:

```python
TriangleMesh | Cuboid | Sphere | Capsule | Cylinder
```

A triangle mesh references immutable topology through `file_path`, has a
three-axis `scale`, and may provide a conservative static `bounding_radius`.
Realtime updates never submit changed vertices.

Object ids are unique within a world, link ids are unique within an object,
and collision ids are unique across the entire world. The final pose is:

```text
world_from_collision =
    world_from_object
    * object_from_link
    * link_from_collision
```

The upstream adapter computes `object_from_link` after an articulated joint
moves. UniSolver composes transforms but stores no articulation axes, joint
limits, or object kinematics.

## 5. Explicit collision updates

`CuroboBackend` retains the latest explicitly accepted source
`CollisionWorld`. Environment mutation is available only through:

```python
update_collision_world(world)
upsert_collision_objects(objects, *, world_revision)
update_object_poses(updates, *, world_revision)
update_link_poses(updates, *, world_revision)
remove_collision_objects(object_ids, *, world_revision)
```

`CollisionWorldConsumer` is the backend-neutral Protocol for this surface;
solver adapters implement it structurally and materialize the retained data in
their own native form.

The pose-only payloads are
`ObjectPoseUpdate(object_id, pose, object_revision)` and
`LinkPoseUpdate(object_id, link_id, object_from_link, link_revision)`. Each
method accepts a tuple, so all updates in one call succeed or fail together.

- `update_collision_world` installs a complete authoritative snapshot.
- `upsert_collision_objects` creates objects or replaces geometry/topology.
- `update_object_poses` is the high-frequency whole-object rigid update.
- `update_link_poses` is the high-frequency articulated-link update.
- `remove_collision_objects` removes complete objects.

Object and link pose updates carry only ids, resolved transforms, and
revisions. Their stored immutable geometry is reused. Mutations are atomic and
return `Result[None, WorldUpdateError]`. Stale revisions, same-revision
conflicts, missing ids, duplicate ids, and frame mismatches are typed `Err`
values.

IK, FK, motion planning, and MPC step never read a simulator and never mutate
the source world. The caller must complete an explicit update before invoking
a solver operation that should observe it.

## 6. Robot observations

UniSolver exposes two distinct kinds of robot state:

```python
JointState(
    robot_id,
    frame_id,
    joint_names,
    position,
    velocity=None,
    acceleration=None,
    revision=0,
)

RobotRootState(
    robot_id,
    pose,
    revision=0,
    timestamp_s=None,
)
```

`JointState` is supplied with each solve or control step. The backend does not
treat it as a robot model. `RobotRootState` is the observed world pose of the
kinematic root and can be retained explicitly with:

```python
update_robot_root(root) -> Result[None, RobotStateUpdateError]
```

`RobotRootConsumer` is the backend-neutral Protocol for this retained state.

An arm request may provide a `robot_root` snapshot for that operation. If it
does not, the backend uses the most recently accepted root; if no root has
ever been supplied, it uses an identity root in the request frame. A request
snapshot does not mutate the retained root.

The retained root and collision world must use the same frame. Root identity,
frame, and revision conflicts are rejected by `update_robot_root`.

### Planning View normalization remains outside UniSolver

Some physical robots keep their native root at the spawn pose and encode an
SE(2) carrier with three joints. This is not a solver-backend convention. The
simulator adapter publishes `PhysicalRobotModel` and one exact
`PhysicalRobotSnapshot`; it does not invent a virtual root or normalize the
carrier. The authored robot/solver binding names a stable `reference_link`.
The Task-owned middle layer derives and validates the unique carrier path
without robot-name or joint-name heuristics.

`TaskSolverModelDescriptor` is the configured expected lock for the solver
model ID/digest, compatible physical-model digest, root, joint layout, and
neutral transforms for selectable reference links. The loaded backend publishes
the authoritative `ArmSolverModelDescriptor`; prepare rejects any expected/
actual solver identity, digest, root, layout, link, or neutral-transform
mismatch. A missing or malformed backend descriptor is also a typed failure.

The physical native root and solver root may differ; the neutral transform on
the selected actual `ArmSolverReferenceLink` defines that relationship and
drives projection. The solver layout must use the same stable physical joint
IDs because joint-name remapping is not supported. One stateful solver key may
bind multiple robot instances only when the actual descriptor advertises
`multi_robot_isolation=True`. Planned-carrier bindings remain rejected.

The pure projection compiler does not own collision metadata; attachment state
is authenticated separately in the planning-environment digest.
For a non-identity binding, a separately supplied middle-layer
`TaskProjectionSafetyEvidenceProvider` must return a fully matching attestation
for the profile, robot/arm, physical and solver digests, reference link,
carrier-joint IDs, and compiled projection digest. Both
`carrier_prefix_preserved` and `collision_geometry_preserved` must be strictly
true. This proof cannot be authored in `TaskProjectionBinding`; a topology-only
compile or configuration boolean is not sufficient evidence.

Every projected binding, including identity, requires the simulator to
implement `ProjectedMotionAdmissionPort`. cuRobo exposes
`ArmSolverModelDescriptorProvider` only with
`CuroboConfig.publish_model_descriptor=True`; its default publishes none. Lula
has no provider. No product safety-evidence/admission implementation is wired,
so the projected product path remains closed.

The current profiled Mission cuRobo arm acceptance does not enter this generic
projection/restoration path. It keeps the carrier frozen, submits no physical
base control, accepts only same-state validation, and fails closed after
planning a non-same-state request. Consequently, periodic-lift and complete-turn
unit tests below are utility-level evidence only, not production Mission
capability evidence.

For a request, the middle layer neutralizes the carrier and supplies the solver
with the same ordinary `JointState` and `RobotRootState` described above. If
`L` is the reference link and `S` is the solver root, it computes:

```text
T_WS* = T_WL * inverse(T_SL(qn))
```

Goals and the `CollisionWorld` stay in their existing world frame. cuRobo,
Lula, and future backends receive no `reference_link`, projection kind, SE(2)
codec, periodic branch, or restoration token.

The inverse basis lives only in an immutable request-local
`ProjectionContext`. After solving, Task validates the request identity,
digests, revisions, and joint layout and restores a `PhysicalJointTrajectory`.
For a planar carrier this uses group composition, not component-wise offset:

```text
x = x0 + cos(yaw0) * x' - sin(yaw0) * y'
y = y0 + sin(yaw0) * x' + cos(yaw0) * y'
yaw_lift = yaw0_lift + yaw'_lift
```

The restored `TimedTrajectory` retains `PhysicalTrajectoryProvenance`: exact
request and publication basis, timestamp, physical/solver model digests,
projection/input/context digests, reference link, carrier-joint IDs, captured
carrier position, world frame, and captured native root. At command
submission, `ProjectedMotionAdmissionPort.submit_projected_motion` atomically
revalidates that provenance against the current model, world, attachments,
controller, and authority basis; acquires the carrier hold; and submits the
motion. A successful port retains the hold until the returned motion reaches a
terminal result or is cancelled. A missing port or typed admission error fails
closed. The Scenario intent codec does not implement this gate and explicitly
rejects physical provenance.

Sequential yaw samples are unwrapped on one continuous request-local lift; the
restored result is never wrapped point-by-point near `-pi` and `+pi`. A future
planned-goal bridge must use the shortest signed turn for ordinary targets,
while complete turns require explicit winding intent. Ambiguous wrapped input
and unexpected near-`2*pi` jumps are typed failures.

The first slice supports identity and `frozen` projection. World-frame pose
goals and the collision world are unchanged; joint goals that target carrier
coordinates are rejected. Before solving, every carrier velocity and
acceleration must be explicitly observed at zero; missing derivative
observations return `CARRIER_NOT_SETTLED`. The atomic admission port, not Task
configuration, owns the carrier hold at submission. The projection core also
supports verification of `planned` restoration, but Task always rejects planned
execution before solving. Coordinated, synchronized base-and-arm submission and
cancellation are not yet implemented.

The durable ownership and restoration rules are recorded in
[ADR 0008](../architecture/adr/0008-physical-planning-view-projection.md).

## 7. Arm solver requests

Arm requests do not contain a scene or collision world. The supported request
families are:

- `IkRequest(goals, current_state, retract_position, collision_policy,
  robot_root)`;
- `BatchIkRequest(goals, current_state, retract_position, collision_policy,
  robot_root)`;
- `FkRequest(state, link_names, robot_root, collision_policy)`;
- `PosePlanRequest(start_state, goals, options, collision_policy,
  robot_root)`;
- `JointPlanRequest(start_state, goal_state, options, collision_policy,
  robot_root)`;
- `ArmMpcStartRequest(waypoints, current_state, collision_policy,
  use_motion_gen_seed, robot_root)`;
- `ArmMpcStepRequest(current_state, robot_root)`.

`CollisionPolicy.disabled_collision_ids` is request-scoped solver input. It
can exclude, for example, the door panel being actively pushed while keeping
the handle, cabinet, and surrounding world collision-enabled. It never changes
the retained source world.
Mission also carries the pose-planning policy into the alignment `FkRequest`,
so alignment materializes and attests the same active collision world used by
the following plan. The policy does not alter kinematic FK output.

`UniSolverSession` tracks one active arm-planning call per solver key. cuRobo
v2 `MotionPlanner` exposes no public cancellation or interruption operation;
its public `destroy()` method is lifecycle cleanup and is not a concurrent
cancel primitive. `cancel_active()` therefore returns
`UNSUPPORTED_CAPABILITY / arm_cancellation_unavailable`, marks the eventual
native result for discard, and requires the caller to drain that call. A
concurrent `close()` returns
`BACKEND_CLOSE_FAILED / arm_cancellation_unavailable` without closing the
backend; closing must be retried after the arm call drains. This fail-closed
path never reports that native computation was interrupted.

`arm_locked_joint_positions(solver_key)` is the typed Task facade for the
backend's currently loaded effective lock state. At construction, cuRobo
publishes a sorted immutable tuple after resolving the robot file and applying
`CuroboConfig.locked_joints`; those numeric entries are startup/fallback values.
`apply_arm_locked_joint_positions(solver_key, positions)` accepts a canonical
tuple for exactly the same name set. The cuRobo consumer rebuilds the fixed
transforms and native model, invalidates Motion/IK/MPC caches and prior planning
context, and returns whether the values changed. It rejects a changed name set,
non-finite or non-canonical input, an active arm plan, and an active MPC session.
Missing providers/consumers and malformed results are typed session errors.

An MPC session retains its waypoint sequence, collision policy, observed
world revision, robot-root revision, and state revision. To move an object or
articulated link while the session is active, update the backend first and
then call `step`. `advance` changes only the active waypoint.

cuRobo V2 returns `ArmMpcStepResult.command_sequence` as an immutable four-command
execution window, with `command` equal to its first item and `command_dt` in
seconds. Feasibility does not mean measured goal convergence. The optional fields
retain their empty/`None` defaults for other providers. `UniSolverSession.wholebody_backend` provides the separate `wholebody` role and
`wholebody.velocity_qp` capability. `wholebody_qp` opens a measured-state execution
with an optional secondary EE target. The former path Motion/session helper is
removed; the standalone cuRobo MPC backend interface remains available. See the
[door Motion contract](../reference/revolute-door-motion.md).

`WholeBodyCommand.reference_window` optionally carries a bounded sequence of
future model-coordinate proposals. Existing commands default to `None`.
`WholeBodyReferenceWindow(basis_timestamp_s, frames)` identifies one real measured
capture and contains 2..16 immutable `WholeBodyReferenceFrame` values. The first
offset is zero; offsets strictly increase, the final offset is at most 0.1 s,
and every frame has the same nonempty set of finite joint positions.
`command.positions` must equal the final frame and `command.done` must be false.
Construction validates the data shape; it grants no physical admission.

The physical Host additionally bounds a window by the original controller period
and enforces the public physics tick and command-rate grid. Initial activation
is limited to certified serial whole-body withdrawal and entry. Before creating
any proposal, the Host explicitly selects the single-point mode if the admitted
clock/rate cannot cover one complete original reference period within the window
budget on an evenly spaced tick grid with at most 15 intervals; invalid clock/rate
metadata still fails. `mission.revolute_door.reference_window_selected` reports
the choice. An enabled window's admission failure never switches modes. A fresh C0 and
any required fresh C1 validate the original full reference, every frame and each
adjacent chord, preserving fixed-world holds, measured tracking, joint limits,
collision and future-door checks. The 2 mm command increment applies between
adjacent physical frames, so the cumulative window displacement may exceed 2 mm.
Joint velocities use the actual physical frame intervals. Future proposals never
replace measured feedback or measured phase completion.

The Host submits the entire sealed window through the existing public control
transaction. Cursor and feedback proposal history commit once only after genuine
complete application and final active-axis reference verification. Proven zero
application discards the proposal while retaining real observations and original
deadlines. Partial or unknown application fails the Motion, drains control and
invalidates unproven affected-axis references; it cannot be restored as zero.
Window submission does not establish gap-free replacement or a task duration.

## 8. cuRobo robot-origin conversion

cuRobo requires the robot kinematic root at its native origin. The adapter
therefore materializes a solver-specific view without changing the public
world:

```text
robot_from_world = inverse(world_from_robot)
robot_from_collision = robot_from_world * world_from_collision
robot_from_goal = robot_from_world * world_from_goal
world_from_fk_result = world_from_robot * robot_from_fk_result
```

World obstacles and goal poses enter cuRobo in robot-root coordinates. FK
poses return in the caller's world frame. Joint trajectories and commands are
unchanged inside the cuRobo adapter because they have no Cartesian origin. If
the Task used a Planning View, Task restores that solver trajectory to physical
carrier coordinates after cuRobo returns; the backend remains unaware.

`CuroboConfig.publish_model_descriptor` defaults to `False`, preserving lazy
native-model loading. When explicitly `True`, construction loads one actual
native `RobotConfig`/`CudaRobotModel`, publishes its base link, ordered active
joint layout, deterministic model digest, and only a root identity
`ArmSolverReferenceLink`, then reuses the same native configuration for
Motion/IK/MPC construction. The digest binds the resolved robot configuration
and loaded kinematic maps/transforms, limits, retract state, and
collision-sphere facts. Missing or non-canonical native facts fail closed
instead of publishing a guessed descriptor. A non-root reference is not
selectable from this cuRobo descriptor.

A successful runtime locked-value update republishes the descriptor and
alignment source from the rebuilt native model. The root, active-joint layout,
reference-link IDs, isolation mode, and collision-sphere ID layout must remain
unchanged, while the model digest and capture-derived fixed transforms may
change. Profiled Mission arm planning supplies every non-carrier locked value
from coherent capture `C1`; active axes use the same capture as their start
state. Carrier x/y/yaw are zero in the rebased solver frame, while physical capture
values define the hold. Stationary velocity and position drift use the bounds
in [robot configuration](../reference/robot-configuration.md#captured-stationary-base-holds). Sealed capture `C2`
validates the `C1` values and drift but never performs another update.

`CuroboConfig.world_filter_radius` defaults to `4.0` metres and uses conservative
primitive bounds or a mesh's static `bounding_radius`. Set it to `None` to
disable the radial filter. `robot.reference_link` optionally names the physical robot
link whose world pose from the coherent simulation capture centres that radius;
a new captured pose invalidates the loaded collision-world key. This pose is not
recomputed from the CuRobo `JointState`, which may already contain a zeroed
mobile-base projection.
When omitted, the solver root is the centre. Materialized obstacle poses remain
solver-root-relative in either case. Independently, the materializer applies a fixed,
non-configurable support-floor cutoff: a whole collider is omitted only when
its verified maximum Z relative to the captured native robot-entity root is at
or below `+0.15 m`. Geometry crossing that plane is retained whole. Only this
maximum-Z test uses the native root; obstacle poses, kinematics, and goals remain
solver-root-relative. Movement of the solver root, native floor-filter root, or
configured radius-filter link invalidates the native collision view even when
the source world revision is unchanged.

Robot YAML/URDF topology, planning and locked joint name sets, end-effector
configuration, self-collision, and robot collision geometry remain entirely
inside cuRobo's configuration and adapter. Runtime locked-joint values come
from Task-owned captured simulation state and are applied through that adapter;
this requires no modification to third-party cuRobo.

## 9. Lula task-space backend

The `lula` backend owns thin kinematics and task-space trajectory adapters over
the standalone native Lula API. It deliberately does not import Isaac Sim's
deprecated Motion Generation wrapper, `isaacsim.core`,
`ArticulationKinematicsSolver`, a USD prim, or an Isaac Sim `Articulation`.
Its complete static configuration is:

```python
LulaConfig(
    robot_description_path="robot_description.yaml",
    urdf_path="robot.urdf",
    end_effector_frame="tool0",
    robot_root_frame=None,
    meters_per_stage_unit=1.0,
    position_tolerance=None,
    orientation_tolerance=None,
    interpolation_dt=1.0 / 60.0,
    cspace_velocity_limits=None,
    cspace_acceleration_limits=None,
    cspace_jerk_limits=None,
    min_time_span=0.05,
    max_trajectory_waypoints=4096,
)
```

The Lula robot-description YAML selects active and fixed joints and supplies
Lula-specific c-space data that is not fully represented by either USD or
URDF. The URDF supplies the kinematic tree, joint/link names, and joint limits.
`end_effector_frame` must name a URDF frame accepted by Lula. For robots already
supported by Isaac Sim, these two files may come from the Motion Generation
extension's bundled robot configuration; a USD file is still not passed to the
solver.

Canonical UniSolver lengths are metres. The Mission-owned binding seam retains
the explicit Isaac Sim stage-unit boundary, so `meters_per_stage_unit` must
match the authoritative stage setting. It converts root poses, goals,
tolerances, and FK output before calling native Lula, whose lengths are metres.
Quaternions remain `wxyz`. `JointState` values and optional retract seeds are
aligned to Lula's active-joint order by name. `RobotRootState` is passed
explicitly for each request; no Simulator state is read by UniSolver.

For `PosePlanRequest`, the adapter seeds a Lula `CompositePathSpec` with the
exact captured c-space start, adds the pose goal through
`LINEAR_TASK_SPACE`, and calls `LulaTaskSpaceTrajectoryGenerator`. Lula converts
that task-space segment to c-space and applies its time-optimal spline
parameterization under the configured velocity, acceleration, jerk, and
`min_time_span` limits. Mission never substitutes single-point IK plus an
authored joint interpolation. It samples the continuous native trajectory at a
uniform cadence no faster than `interpolation_dt`, includes the exact endpoint,
and verifies joint layout, captured start, zero endpoint velocities, configured
sampled velocity limits, waypoint bound, and terminal FK errors. Joint-plan
requests are explicitly rejected.

The backend advertises `arm.ik`, `arm.fk`, and `arm.motion_planning`, so a
Task-owned arm `solver_profile` can select `backend: lula` for `PoseMotion`.
Mission binds the profile to an exactly matching control group, obtains a
coherent static capture, optionally relocates the model root to the live link
named by `robot_root_frame`, plans in a worker thread, and submits the sampled
path through public capture revalidation and joint control. The returned event
and postprocess evidence identify `LulaTaskSpaceTrajectoryGenerator` and
`collision_checked: false`.

Lula task-space generation in this adapter is collision-unaware. It rejects
request collision exclusions and does not claim realtime MPC, collision-world,
or attachment capabilities. Payloads that were physically attached upstream
move with the simulator articulation, but must be registered with a
collision-aware planner separately after the Lula move if later planning needs
their collision geometry.

The backend must be created after the Isaac Sim application has initialized.
It first imports an already exposed `lula` module; for Isaac Sim 6 pip installs,
it otherwise discovers only the bundled
`isaacsim.robot_motion.lula/pip_prebundle` below `ISAAC_PATH`. It never adds the
whole `extsDeprecated` tree or imports the deprecated Motion Generation/Core
Python stack. A missing native bundle fails with an actionable import error.

## 10. Navigation boundary

Core does not generate a planar map and does not retain a navigation
footprint. In FastSim Plugin deployment, `scenario` projects the
exact-revision Geometry snapshot into the robot-and-payload footprint. Costmap
projection, height filtering, rasterization, gap closing, inflation, and
footprint policy remain responsibilities of the upstream navigation adapter,
not `fastsim_plugin_mission.task.unisolver.core`.

The current `fastsim_navigation` backend accepts its solver-native public
input, `NavigationCostmap`, through `update_costmap`. The upstream navigation
adapter is responsible for producing that costmap. `plan_path` consumes
`NavigationPlanRequest` and never changes the map. The separate contract is in
[navigation interface](navigation.md).

If a future navigation backend consumes `CollisionWorld` directly, its map
projection remains backend code; it must not be added to
`fastsim_plugin_mission.task.unisolver.core`.

## 11. Backend lifecycle and registry

Mission registers its built-in backends lazily in the product registry, so both
editable installs and wheels expose the same stable IDs: `curobo`, `lula`, and
`fastsim_navigation`. Optional third-party backends are discovered through the
`fastsim_plugin_mission.task.unisolver.backends` entry-point group.

```python
match registry.create("curobo", config):
    case Ok(solver):
        use(solver)
    case Err(error):
        handle(error)
```

Capabilities are advertised by `SolverDescriptor`. Unsupported features are
not inferred from missing methods. A backend instance is non-thread-safe by
default; its mutable native state is protected by its instance lock. Closing
a backend or session is idempotent.

Session creation uses `registry.create_scope()`. Registrations may supply
`scoped_factory`, a lazy provider of a `(config, robot_key)` factory for that
scope. Ordinary single-argument factories and `registry.create()` retain their
existing behavior. The provider owns backend-specific sharing decisions; cuRobo
groups workspace locks by robot identity within one session. Other robots and
sessions remain independent. Backends own the resulting resources and release
them on close. A factory that fails after allocating an instance must clean it
up before propagating the error; Session closes previously accepted instances.
Session does not import concrete backend classes to arrange shared resources.

Task creates a session from immutable `SolverSpec` values. The session state
machine is:

```text
created --prepare()--> prepared --close()--> closed
```

`prepare()` is idempotent, builds configured navigation backends, and invokes
the optional arm preparation hook. cuRobo creates and warms its MotionPlanner
there, using an empty world until a captured context is applied. Mission runs
creation and preparation in a retained worker thread; cancellation drains the
thread before releasing its session. Planning is rejected before
prepare, after close, or before Task has applied a context for the selected
solver key. `close()` visits owned backends in reverse specification order,
attempts every cleanup, and reports the first typed cleanup failure.

cuRobo validates candidate locked-joint layouts before mutating native state.
Validation rejection preserves the previous usable model. If the native copy,
seed reset, or subsequent old IK/MPC cleanup fails, the affected backend is
invalidated and closed. Cleanup attempts every retained solver and preserves the
original failure. Its context, model, cache attestations and warmup state are
discarded; model-state queries and further planning reject the instance. Recovery
requires a new backend/session. Other resident profiles remain independent.

Before every Task-integrated arm solve, `apply_arm_context` forwards one
atomic `ArmPlanningContext` envelope:

```text
revision + CollisionWorld + solver RobotRootState + RobotAttachmentState
         + optional native-filter RobotRootState
```

The envelope rejects revision regression and conflicting contents at one
revision. A backend must validate the complete candidate before mutating any
retained field. Granular world/root mutations invalidate the accepted
envelope, preventing later code from treating a partially updated state as an
exact Task snapshot. The optional native-filter root is backward-compatible
for generic projection paths and is used only by cuRobo's fixed floor
maximum-Z test.

The cuRobo backend advertises `world.attachment_control` for MotionPlanner and
accepts multiple payloads on distinct predeclared collision slots in `RobotAttachmentState`.
It preserves each payload
inside the central `CollisionWorld`, fits a bounded sphere set through cuRobo's
public API, and verifies native readback/FK for every payload before planning.
Shared slots, invalid geometry, anchor mismatch, or capacity overflow fail closed.
See [planning payloads](../reference/planning-payloads.md).
IK and MPC still reject an active attachment because only MotionPlanner owns
the synchronized native attachment manager.

cuRobo delays CUDA/native solver creation until the first corresponding IK,
MotionGen, or MPC operation. `fastsim_navigation` uses explicit `build`,
`rebuild`, `update_costmap`, and `close` operations. Lula loads its native
robot model when its backend is created, after Isaac Sim initialization.

## 12. Removed interface

There is no compatibility path for `PlanningScene`, `Obstacle`, `Mesh`,
`AttachedGeometry`, `WorldObjectState`, request-level `scene`, or
`update_world`. Callers must construct `CollisionWorld`, use `TriangleMesh`,
perform explicit world mutations, and submit arm requests without scenes.

This is intentional: there is one environment model and one mutation path,
so a solver call cannot accidentally use a different world from the backend's
retained state.
