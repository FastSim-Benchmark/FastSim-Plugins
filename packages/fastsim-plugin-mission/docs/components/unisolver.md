# UniSolver

Pose and joint planning requests accept [per-motion axis hold](../reference/axis-hold.md), resolved from the same capture as the motion.

UniSolver is the simulator-neutral solver subsystem embedded in the Task
product. Its built-in solver backends are cuRobo for arm solving and
`fastsim_navigation` for SE(2) Hybrid A* global navigation. Capabilities and
the registry preserve the internal extension boundary for additional solvers.

The FastSim deployment caller uses `scenario.ScenarioPlugin`; it does
not construct UniSolver independently. Internally, one Task execution owns one
`UniSolverSession`, and that session owns its backend instances until the Task
reaches a terminal state. This repository documents the subsystem for internal
backend implementers and maintainers, not as an application-facing composition
root or separately supported extension API.

See the [UniSolver interface](../interfaces/unisolver.md) for the internal
contract and the [navigation interface](../interfaces/navigation.md)
for the navigation path-planning contract. They
define:

- the nested package layout and internal multi-backend discovery;
- typed poses, joint states, worlds, arm solving, navigation, and MPC values;
- the explicit `build/rebuild/update_*` lifecycle;
- collision policies and robot-root conversion;
- Task/Plugin-pushed navigation context and upstream Geometry projection; and
- upstream/downstream responsibilities, errors, versions, and acceptance.

The implemented hierarchical collision model, pose-only object/link updates,
and cuRobo robot-origin conversion are specified in
[collision-world interface](../interfaces/collision-world.md). `CollisionWorld`,
`RobotRootState`, and `RobotAttachmentState` are the central environment,
robot-root, and payload facts; the former flat scene API has been removed.

A solver changes persistent state only after an explicit `build`, `rebuild`,
`update_*`, or collision-mutation operation. Solve and MPC-step
operations do not read a simulator scene or update the world implicitly.

### Fixed-model numerical holds

`CuroboBackend.from_model()` retains the complete public joint layout, FK model,
tool frames, and collision geometry throughout its lifetime. `configure_motion()`
validates limits and captured holds against that complete model. The private
MotionPlanner compiles held coordinates into fixed transforms and optimizes only
the remaining coordinates. Returned joint states and trajectories restore the
complete public layout, with constant held positions and zero held derivatives.

An identical model and exact captured-hold values reuse that numerical planner;
changing only speed or position limits does not replace it. Different captured
holds retire it and invalidate its loaded world, payload spheres, and readback
attestations. The next planning context is loaded and checked on the replacement
planner before use. Public FK remains on the complete resident model. This is an
internal lifecycle rule and introduces no public configuration option. Structural
profile selection through `from_profiles()` keeps its existing lifecycle.

A posture request that leaves every remaining numerical coordinate terminal-free
uses the original complete numerical parameterization when captured coordinates
still constrain its complete public target mask. This explicit request case keeps
the original SDK posture pipeline, limits and collision checks; it is not a failure
fallback. An all-public-free request remains invalid. All-public-held requests
retain the original complete planner with constant position bounds. Returning to
ordinary requests selects the reduced planner and reloads its world and payloads.

## Task-owned session boundary

`UniSolverSession` accepts only frozen, revisioned values pushed by Task. It
never accepts a Simulator port, callback, USD handle, or scene query object.
For arm planning, Task atomically applies an `ArmPlanningContext` containing
the collision world, solver-root observation, attachment observation, and an
optional native-filter-root observation before calling `plan_to_pose` or
`plan_to_joints`. The optional root is used only by cuRobo's fixed floor
maximum-Z test; other backends and generic projection paths may omit it.

Session lifecycle is `created -> prepared -> closed`. Backend construction and
contract validation happen during `create`; navigation backends build and cuRobo
motion planners warm up during `prepare`; `close` releases every owned backend in reverse configuration order
and is idempotent. Expected backend failures and boundary exceptions are
translated into `SolverSessionError`.

Mission runs solver creation and preparation in a retained worker thread and
awaits completion before declaring itself prepared. Cancellation drains that
thread and closes any returned session. Initial cuRobo warmup uses an empty
world; the first captured world is still loaded and attested before planning.
World capacity or mesh replacements may require a rebuilt, warmed planner.
Runtime cuRobo yaw-bound and planar derivative configuration also use retained
worker threads: changing held coordinates can retire a planner, so a later
configuration call may warm it again. Control and planning heartbeats remain
schedulable during this work; cancellation drains the worker before cleanup.
Preparation timeouts and heartbeat deadlines remain separate budgets.

cuRobo advertises `world.attachment_control` for its MotionPlanner path and
accepts independent payloads in distinct predeclared collision slots from the exact
Task-owned attachment context; single-arm planning retains all registered payloads. It
fits and synchronizes payload collision spheres through cuRobo's public APIs;
IK and MPC remain fail-closed while an attachment is active because they do not
share that native synchronization boundary. The installed FastSim Plugin routes
Navigation, Joint, or Pose Motion `solver_profile` values through this
Task-owned session. Profiled navigation
pushes a capture-derived navigation context and preserves the returned
`NavigationPath` as a multi-frame `ControlTrack`; navigation without a profile
remains the separate direct embedded-base path. Profiled cuRobo Joint/Pose
Motions submit non-stationary results only through FastSim's sealed planning
submission contract.
Profiled Lula Pose Motions instead use one coherent static capture, generate a
time-parameterized linear task-space path with
`LulaTaskSpaceTrajectoryGenerator`, and submit its uniformly sampled joint path
through public capture revalidation. They are explicitly collision-unaware and
do not accept JointMotion.

## cuRobo FastSim acceptance boundary

A cuRobo profile is declared under `plugins.mission.config.solvers` with
`backend: curobo`, `role: arm`, exactly `world_filter_radius: 3.0`, and
`publish_model_descriptor: true`. A `JointMotion` or `PoseMotion` selects that declaration by
key through `solver_profile`; solver configuration is never embedded in
`scenario.behavior.task`. The selected FastSim resource group must exactly
match the model descriptor's ordered cspace. The PoseMotion `target` root
candidates are frozen at admission; root frames and any attachment-backed
`trans` relations resolve from the same coherent capture before the target
evaluator produces the final pose for cuRobo v2 `plan_to_pose`.

The G2 matrix contains exactly `split_left.yml`, `split_right.yml`,
`whole_body_left.yml`, and `whole_body_right.yml`. The split models have eight
planned axes; the whole-body models have an effective native twelve-axis
upper-body layout (five body plus seven arm) after the lock overlay. A raw
cspace-list length in the source YAML is not an accepted planner layout.
For either whole-body model, `CuroboConfig.locked_joints` declares the three
mobile x/y/yaw joints and the selected gripper leader as locked. The overlay
wins over a same-name `lock_joints` entry in the robot YAML. An overlay name
outside cspace is accepted only when the resolved URDF proves that it is a
non-fixed, non-mimic movable joint reachable from the configured `base_link`;
fixed, mimic, unreachable, misspelled, or unresolved names fail closed. The
file and overlay values are startup/fallback values, while their resolved name
set is immutable for the session. Runtime updates may replace values but may
not add or remove names. The resulting whole-body descriptor has exactly twelve
planned axes.

Before geometry resources are resolved or a collision world is materialized,
each planning attempt starts from one coherent full-articulation simulator
capture (`C1`). Mission consumes every axis declared by the resolved cuRobo
model: active axes form the planner start state and, through `UniSolverSession`,
each non-carrier locked value is replaced by its position from the same `C1`.
It then rebuilds cuRobo's fixed transforms, native robot model, and solver
caches. This in-memory adapter update uses unmodified third-party cuRobo.
Independent simulator joints intentionally excluded from that model remain
capture-only; for current G2 profiles this is the eight wheel steering/rolling
joints, whose collision geometry is represented by fixed `mobile_base_link`
sphere proxies. Every declared locked name must close
through the captured catalog and physical state with an SI `m`/`rad` position
unit. Mobile carrier axes must be complete in x/y/yaw order. A frozen profile
keeps their solver values zero in the rebased capture frame and holds their
captured physical positions. Frozen position revalidation allows 0.001 SI drift;
measured velocity must be within 0.02 SI/s. An explicitly opted-in planned profile keeps them active, consumes the
live captured values, and applies the `0.02` SI units/s stationary gate at both
the initial capture and sealed revalidation. Other captured locked-joint
velocities are finite diagnostic evidence only. Success publishes
`mission.curobo.locked_state.verified` with the capture identity, effective
locked-joint IDs/digest, and frozen/planned carrier identity. The sealed
capture does not refresh the model: it checks locked positions against their
captured values within the fixed `5e-4` SI envelope and rechecks the active
carrier stationary gate. This is a bounded sealed handoff check, not proof of
a trajectory-long physical hold. A planned trajectory submits every native
model axis, including the carrier prefix, in one atomic control track.

Split models use captured `mobile_base_link` as root; whole-body models use
captured `base_link`. A non-zero world root pose remains a frame fact, while a
whole-body embedded carrier remains exactly zero. All four acceptance profiles
use a frozen carrier and submit no physical base control. The frozen path holds the current captured base pose. The planned path admits a
stationary live carrier but rejects unauthenticated periodic branch crossings
and complete turns; it does not call the generic periodic
projection/restoration path. Unit tests around `-pi`/`+pi` therefore do not
claim general periodic-turn support for Mission runtime.

Three additional G2 V2 files—`base_navigation.yml` and the left/right
`mobile_manipulation` profiles—exercise active carrier axes. Mission admits
these as arm-role profiles when the backend's effective joint model exactly
matches the target and contains the complete SI `(x, y, yaw)` carrier as the
ordered prefix. No separate carrier-motion option exists. CuRobo sees the
captured base as `(0, 0, 0)` and Mission restores its SE(2) output before
carrier and non-carrier model axes are submitted in one atomic
control track. cuRobo also accepts X/Y optimization with yaw in the motion
profile's `lock_joints`: yaw is excluded from optimization and is zero in the
captured local solver frame. Capture, SE(2) restoration and atomic control still
use the complete ordered `(x, y, yaw)` state, retaining the captured physical yaw.
Returned trajectories are checked against configured locks at every waypoint.
This does not add a tool-axis constraint or restrict separate navigation motions.
Other partial carrier selections, incomplete or reordered state, periodic branch
crossings and complete-turn carrier trajectories fail closed.

One collision-aware planning capture supplies the full eligible `COLLISION`
set from FastSim's public composed-Stage collision capture after collision
filtering and robot/attached-payload exclusion. This is not a legacy `UsdHelper`
Stage scan. The capture adapter deliberately performs no 3 m spatial prefilter. The cuRobo world
materializer admits a collider exactly when its conservative shape bound
intersects the closed 3D ball of radius 3 m around the configured
`robot.reference_link` pose from the coherent simulation capture, or the solver
root when that option is absent. Changing that captured link pose rebuilds the selected obstacle set. Its fixed
support-floor rule then excludes the whole collider only when
its verified maximum Z relative to the captured native robot-entity root is at
or below `+0.15 m`; geometry that crosses this plane is retained whole, and
the cutoff is not configurable. Only that maximum-Z test uses the native root;
obstacle poses, kinematics, and goals remain relative to the solver root, while
only radius admission may use the configured link. Its
`admitted_obstacle_ids` and `excluded_obstacle_ids` must be disjoint and close
exactly over the captured expected IDs; the admitted IDs must also exactly
match the materialized mesh facts.

cuRobo v2 does not load analytic primitive buckets in this Scene path. Cuboids
remain native; spheres, cylinders, and capsules are materialized as
deterministic conservative outer triangle meshes, not shrinking inscribed
approximations. Per-`collision_id` native-mesh signatures force a solver/Warp
cache rebuild when shape content, scale, or source changes, while pose-only
updates reuse the mesh. Alignment first synchronizes and attests the native
materialization, then a Mission-private, version-pinned checker-data adapter
freezes the same solver's active slots and Warp BVH into Mission-owned
projections. No cuRobo snapshot type crosses the backend boundary, and
`CollisionWorld` remains the central representation.

If the robot config declares the fixed `attached_object` extra link,
`attached_object_sphere_budget` overlays its native sphere capacity and defaults
to 16. `attached_object_sphere_fit_type` selects this fork's public `fast`
(default), `bounded`, or `rim` fitter with that explicit budget.
`attached_object_sphere_fit_overrides` is an immutable mapping from exact payload
object IDs to these modes. Unmatched IDs use the default mode; substrings and
object names do not select a mode. Missing selected APIs, a result from another
algorithm, or fallback fails closed. MORPHIT/SURFACE selection and
`attached_object_sphere_radius` are removed. Every sphere's
lowest local Z must be at least the source mesh minimum local Z minus
`attached_object_max_bottom_protrusion_m` (default 0.002 m). This finite numeric
setting accepts [0, 0.015] m; the default remains 0.002 m. Profiles can tighten
the default or explicitly allow a larger mesh-local bottom protrusion. A zero
value avoids spending the support-contact penetration allowance on deliberate
fitting protrusion. Changing this setting does not change contact tolerances or
collision checks. For `bounded`, the effective all-direction outward bound is
the minimum of this setting and `attached_object_max_protrusion_m`; both must
exceed `1e-5` m, and the complete-volume certificate remains required.
Check the resulting coverage and surface-gap metrics and increase the explicit
sphere budget when necessary. The selected bound is
enforced after fitting and dtype conversion. This is not a world-gravity bound
for arbitrary rotations. Metrics describe the clipped spheres; active count may
be below budget. The exact finite positive set is verified through link-local
readback, public FK, and a digest. Coverage, surface-gap,
protrusion, and volume metrics remain evidence rather than a full-coverage
acceptance gate. An actual count above capacity fails closed without truncation.

For example, solver `config` can use:

```yaml
attached_object_sphere_budget: 50
attached_object_sphere_fit_type: fast
attached_object_sphere_fit_overrides:
  objects.plate: rim
  objects.cup: fast
```

`rim` requires a budget in [4, 50]. It covers the height band along the outer
convex projected contour, including the original boundary vertices; concavities
are bridged by that convex contour. It does not cover the plate centre or certify
whole-object volume coverage. Mission requires the public `curobo-rim-fit/1`
certificate and independently checks every assigned contour section corner and
boundary vertex after clipping, object-to-attachment float32 conversion, and
native world-FK readback. Sphere convexity covers each continuous assigned
section between those corners. Any lost coverage rejects the fit. Alignment
reports `rim_contour_covered`, `rim_verified_margin_m`, and
`full_volume_covered: false`; general whole-mesh quality metrics remain evidence.
`bounded` requires `attached_object_max_protrusion_m` and positive outward/bottom
bounds above 1e-5 m, and retains its full-volume containment/outward certificate.
If a bounded default or override exists, that outward setting is required; it is
passed only for payloads whose effective mode is `bounded`. Fit reuse is bound
to the effective mode, budget, seed, clip plane and protrusion policy. Collision
checking, attachment-link collision policy, and native capacity checks remain active.

Payload fitting orders collision parts by their exact object-local vertex and
face content after applying the existing scale and transforms. Capture link and
collision IDs do not select the order. Part topology and duplicate parts remain
unchanged. A single-part fit retains its previous input and digest; multipart
fits may change and require fresh sphere evidence and validation. Existing
`capture_arm_alignment_facts` returns the native fitted payload spheres and fit
mesh digest for preflight checks; generators must use that shared runtime path
rather than reproduce the private mesh assembly.

Before every `plan_cspace` call, Mission compares the captured world with
native cuRobo facts. Model/layout identity and the ordered joint-state digest
must match exactly. Fixed, non-configurable thresholds are:

| Fact | Position/center/vertex | Orientation/radius |
| --- | ---: | ---: |
| robot root | 1 µm | 1 µrad |
| FK links | 2 mm | 0.5 degrees |
| 154 G2 base collision spheres plus the actual attached set | 2 mm | 1 µm radius |
| admitted obstacle meshes | 1 mm symmetric nearest surface | exact ID/source-asset digest; loaded local surface at 1 µm per coordinate; pose translation at a per-object float32 ULP bound and angle at 1 µrad |

Oriented triangle-surface identity uses float32 coordinates quantized to 1 µm.
It canonicalizes only cyclic vertex rotations, sorts the triangle set, and
ignores vertex IDs, face order, same-winding duplicate faces, and
collision-degenerate faces. Reversed winding remains distinct because collision
sign can depend on it. CuRobo `process=True` may merge duplicate vertices or
reindex faces within the fixed per-coordinate 1 µm local attestation bound;
larger surface changes fail closed. The loaded world `content_sha256` remains
actual-checker evidence. Its difference from the source-world digest and raw
indexed-topology differences are diagnostics; the symmetric 1 mm world-space
nearest-surface gate remains blocking.

For each loaded obstacle, the pose translation gate is L-infinity distance at
`32 * float32_ulp(max(1 m, max(abs(expected_position))))`; it uses one scale for
the complete position vector, including axes near zero. The 1 µrad orientation
gate is unchanged. Every alignment event retains separate per-sample
p50/p95/p99/max translation errors, axis/L2/angle maxima, bound range, and the
worst object's delta, scale, float32 ULP, multiplier, and resulting bound.

Any missing fact or threshold violation rejects the Motion before planning.
Every sample is published as `mission.curobo.alignment.sample`, rendered through
the public visualization service as solid admitted collision bodies, robot
collision spheres, and attached-payload spheres read from the actual loaded
collision checker. Mesh/sphere wireframes, root frames, and link-error segments
are no longer drawn. Each sample is also reported in the
`mission.curobo.alignment` metric series. The transition-only alarm rejects
immediately and reports recovery only after three consecutive accepted samples.

The private adapter freezes loaded-checker facts into Mission-owned in-memory
projections for alignment and live visualization. Mission does not write offline
collision PLY files, object/range manifests, or filled-surface PNG previews, and
no longer emits `mission.curobo.alignment.artifact`. Observers use the retained
alignment sample, content digest, metrics, alarms, and live entity overlay;
planning no longer waits for collision artifact serialization or disk writes.

FastSim's public composed-Stage collision capture and the world passed to cuRobo
are complete indexed triangle surfaces, not line meshes. Final geometry evidence
is read from the actual loaded collision checker rather than reconstructed from
the materializer input. Public debug transport uses resource-backed mesh
instances: collision bodies retain their world-space triangle surfaces, while
collision spheres instance one shared unit-sphere resource at their loaded
centres and radii. The conservative `world_filter_radius` bound retains an
object whenever the closed filter region overlaps its bound; an object fully
outside that bound enters neither the loaded checker, numeric surface gate, nor
the entity overlay. Numeric acceptance remains in memory and validates the
loaded geometry before planning.

An accepted same-state Joint/Pose Motion still calls the real cuRobo v2 planner;
every returned waypoint must remain at the captured state. Mission then records
validation success without submitting a control chunk. A non-same-state result
is strictly revalidated, lowered to an exact multi-frame arm `ControlChunk`,
and submitted through the scoped control session with the one-shot public
planning handle. Controller convergence is required; frozen carrier joints are
never submitted.

The checked-out third-party cuRobo dependency now uses Warp 1.13's public
`wp.device_from_torch` API in place of legacy
`wp.torch.device_from_torch` calls. CPU and real-CUDA mesh-cache regressions pass,
so that specific dependency boundary is repaired in the current checkout. This
is not a claim that the complete eight-case G2 acceptance matrix passes end to
end. OBB conversion, disabling mesh collision, or silently dropping meshes
would still weaken the accepted collision contract and remain unsupported.

## Navigation backend

Install Mission with the native navigation solver, for either a regular or an
editable installation:

```bash
python -m pip install 'fastsim-plugin-mission[navigation]==0.1.17'
python -m pip install -e '.[navigation]'
```

The registry id is `fastsim_navigation`; it advertises
`navigation.path_planning`. A complete Result-based example is in
[navigation interface](../interfaces/navigation.md).

## Real cuRobo acceptance entry point

The supported installed-path acceptance is the companion FastSim-Demo
`task/scenario_type_1/1b/run-curobo-alignment.yaml`, driven by
`curobo_alignment_observer.py`; its colocated `CUROBO-ALIGNMENT.md` contains the
exact `isaac6` command, dependency-compatibility boundary, and evidence status. This path is the
source of Run-level evidence because it uses public planning capture, Mission's
fixed alignment gate, public visualization, and the real v2 cspace planner.

Direct construction through `examples/real_user_smoke.py` is an internal
backend-development probe. It is not evidence for the installed Plugin's
sealed arm-control admission or the G2 world-alignment acceptance.
