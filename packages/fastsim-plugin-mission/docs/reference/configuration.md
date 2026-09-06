# Mission Scenario configuration

The FastSim authoring boundary has exactly one Task field:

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
          name: close
          type: grasp
          robot: arm
          motions:
            close:
              kind: joints
              arm: arm
              joints:
                joint1: 0.0
                joint2: 0.0
```

`behavior` must be a mapping containing only `task`; `task` must be a non-empty
list. Each list item is an Action. `motions` remains the closed recipe mapping
inside an Action because it identifies the ordered robot operations belonging
to that Action.

Version `0.1.17` executes direct `kind: joints` and `kind: navigation` Motions,
collision-aware `kind: navigation` Motions selected through `solver_profile`,
profiled cuRobo `kind: joints` and `kind: pose` Motions, profiled Lula
`kind: pose` Motions, bounded
`kind: fluid` Motions, and independent `kind: physical_attachment` and
`kind: curobo_attachment` Motions. A PoseMotion must select a cuRobo or Lula arm
profile. cuRobo uses a collision-aware capture and native v2 pose planning;
Lula uses a static capture and `LulaTaskSpaceTrajectoryGenerator`, reports
`collision_checked: false`, and accepts PoseMotion only. A PoseMotion without a
profile is rejected. Before public control submission, Mission linearly resamples
Lula's generated joint path onto the selected target's exact
`max_command_rate_hz` cadence. The submitted duration is rounded up, so this
conversion never speeds up the solver trajectory, and the original solver cadence
and duration remain available in the postprocess evidence under the
`solver_trajectory_*` fields. A FluidMotion requires
no `arm`, `solver_profile`, or `attachment`, and executes its renderer without
submitting a kinematic control target. The closed codec rejects all three
fields. In the `fill` recipe, the required preceding `fill` Pose supplies the
arm-bearing target from which the adapter derives its internal source-capture
target.
Joint values are absolute. The Action `robot` selects a compiled FastSim binding
role; a pose/joint Motion's `arm` selects a granted resource group. Every authored joint must
exist in the target's `joint.position@1` command space. Omitted joints retain
their latest successfully commanded Mission value, seeded from the locked
Scenario `initial_state.joints`. Every axis in a direct-only group therefore
needs an authored initial position. A navigation Motion contains an absolute
world `x`, `y`, and `yaw` goal. Its bound entity must expose exactly one
Manifest-declared embedded-base group with `(m, m, rad)` physical joints and the
`holonomic` model. Omitting `solver_profile` maps the goal directly to that base
group and does not perform obstacle-aware planning. For navigation, naming a
profile selects the matching `config.solvers` entry, which must use role
`navigation` and backend `fastsim_navigation`; Mission then runs the native
Hybrid A* path. For joints or pose, a profile must select role `arm` and backend
`curobo`. Stationary results provide alignment/planning evidence without
control; non-stationary results use strict revalidation and a one-shot planning
handle to submit a sealed multi-frame arm `ControlChunk`.

Version `0.1.14` supports the `fill` Action recipe
`pose:pre_fill? -> pose:fill -> fluid:dispense -> pose:retreat?`. The required
`fill` Pose positions the robot; the required `dispense` FluidMotion is the next
ordered step. Its effect fields are flat siblings of `kind` rather
than an Action-level `special.liquid` value:

```yaml
motions:
  pre_fill: null
  fill:
    kind: pose
    arm: left_curobo
    solver_profile: left_curobo
    target:
      name: world_to_ee
      pose: {source: inline, frame: world, data: [...]}
      trans: []
  dispense:
    kind: fluid
    verification: visual_only
    renderer: particle_emitter
    fluid: water
    emitter: fill_cup
  retreat: null
```

`renderer` is required and missing or unknown renderers fail closed. The
`particle_emitter` body contains only `fluid` and `emitter` after the common
`verification` and `renderer` fields; its disabled/manual outlet source, flow,
seed, and exactly one finite limit must be
declared under `scenario.scene.fluids.<fluid>.emitters.<emitter>`.
Mission pins that locked declaration during `prepare`, then controls the
Core-created emitter with `status` and `set_enabled` without calling `start`.
The `emitter` value is the ID of that locked declaration, not a trigger time.
The declaration remains `trigger.mode: manual` and `enabled: false` until the
ordered `dispense` Motion is reached and Mission calls `set_enabled(true)`. A
time limit belongs in the declaration's `limit.duration_s`; a volume or
particle limit may be used instead, with exactly one finite limit.
The Core emitter `bind` identifies the outlet source, not a receiver.
Reservoir-bound configured emitters are not admitted in this release. The old
`receiver` field is outside both renderer schemas and is rejected.
`visualization_overlay` retains the inline source and volume/duration shape,
uses `fluid` only as a semantic label, and performs a strict
publish/hold/clear operation through public `visualization` without requesting
`fluid.emitters`. Its entity/link source must set
`inherit_velocity: false`; spray half-angle contributes to a bounded visual
spread. Both run only when the ordered `dispense` Motion is reached after the
`fill` Pose, and only after a fresh static source identity/frame capture using
the target derived internally from that Pose succeeds. The `fill` Action
composes positioning with fluid emission, but
FluidMotion itself does not declare a landing point or container and provides no
received-volume guarantee.

Mission treats the navigation goal and captured collider transforms as world
coordinates. FastSim poses use `quat_xyzw`; Mission applies the complete 3D
captured transform while projecting colliders and uses the normalized SE(2) yaw
for the robot-local footprint and embedded-base conversion. Only converged,
postprocessed segments advance its internal state. The selected controller must
advertise convergence support; Mission submits with `CONTROLLER_DONE` and
refuses to complete a Motion without the corresponding final observation.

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

Solver backends and their backend-specific configuration belong to the Mission
plugin instance, not to `scenario.behavior.task`:

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    bindings:
      mobile_robot: mobile_robot
    config:
      solvers:
        navigation:
          backend: fastsim_navigation
          role: navigation
          config: {}
```

The Motion selects this declaration by its key:

```yaml
scenario:
  behavior:
    task:
      schema: mission-blueprint/3
      name: mission
      entry: navigate
      navigate:
        kind: action
        action:
          name: navigate
          type: navigate
          robot: mobile_robot
          motions:
            navigate:
              kind: navigation
              solver_profile: navigation
              pose:
                x: 4.85
                y: 2.3
                yaw: 0.0
```

The declaration path is exactly `plugins.mission.config.solvers`. A Scenario
Motion contains only its `solver_profile` reference; backend configuration does
not belong under `scenario`.

### Profiled cuRobo arm Motions

The public FastSim cuRobo adapter supports profiled `kind: joints` and
`kind: pose`. A typical declaration and its separate Scenario reference are:

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    bindings:
      g2: g2
    config:
      solvers:
        left_curobo:
          backend: curobo
          role: arm
          config:
            robot_config: /path/to/split_left.yml
            device: cuda
            world_filter_radius: 3.0
            world_filter_link: mobile_base_link
            attached_object_sphere_budget: 16
            publish_model_descriptor: true
scenario:
  behavior:
    task:
      schema: mission-blueprint/3
      name: mission
      entry: verify-left-curobo-alignment
      verify-left-curobo-alignment:
        kind: action
        action:
          name: verify-left-curobo-alignment
          type: move_to_joint_state
          robot: g2
          motions:
            move:
              kind: joints
              arm: left_curobo
              solver_profile: left_curobo
              joints:
                idx21_arm_l_joint1: 1.531141
                idx31_gripper_l_inner_joint1: -0.7
```

A profiled pose reference uses the same solver declaration:

```yaml
scenario:
  behavior:
    task:
      schema: mission-blueprint/3
      name: mission
      entry: approach-dish
      approach-dish:
        kind: action
        action:
          name: approach-dish
          type: move_to_pose
          robot: g2
          motions:
            approach:
              kind: pose
              arm: left_curobo
              solver_profile: left_curobo
              target:
                name: world_to_ee
                pose:
                  source: inline
                  frame: object
                  object: dish
                  data:
                  - name: grasp
                    position:
                    - 0.0
                    - 0.0
                    - 0.08
                    quaternion:
                    - 1.0
                    - 0.0
                    - 0.0
                    - 0.0
                trans: []
```

Pose quaternions are WXYZ. `world`, `robot`, `object`, `object_link`, and `ee`
frames are resolved against the coherent captured state. Multiple named
candidates are passed to the v2 pose planner; its selected index is frozen into
the Task pose-binding result.

Every PoseMotion uses this `target` shape. `name` names the root result after
the nested pose has been resolved into world coordinates. `trans` is a finite
linear calculation chain and may be empty. Names encode transform direction and
adjacent names must close. Evaluation composes the forward relations:

```text
world_T_next = world_T_current * current_T_next
```

For example, placement authors the desired cup pose and derives the required EE
pose from the live attachment relation, without reading or composing the cup's
current world pose:

```yaml
target:
  name: world_to_place
  pose:
    source: inline
    frame: world
    data:
      - name: cup-on-pad
        position: [3.4, -0.8, 0.07]
        quaternion: [1.0, 0.0, 0.0, 0.0]
  trans:
    - name: place_to_cup
      position: [0.0, 0.0, 0.0]
      rotation_axis: z
      samples: 16
    - name: cup_to_ee
      from_object: cup
      to_link: ee
```

`place_to_cup` holds the position and Z-axis alignment while producing 16 evenly
spaced yaw candidates. `cup_to_ee` resolves the unique live cup-to-`ee` relation
from the attachment in the same planning capture. It uses the attachment's
relative transform directly and never reads the cup's current world pose. A
constant relation instead uses exactly `position` and WXYZ `quaternion`.
The target module computes poses only: `arm` and
`solver_profile` stay on the PoseMotion, and no solver/EE ownership is encoded
inside the chain. Broken name continuity, mixed value forms, invalid sample
counts, missing link/object identities, and ambiguous live relations fail closed.

`world_filter_radius` must be exactly 3 m. `world_filter_link` may name the
simulation-captured visual link used as that radius centre (for example
`mobile_base_link`).
`publish_model_descriptor` must be true. The selected resource group's ordered
joint axes must exactly match the cuRobo model descriptor. That effective
solver model is the sole authority for active axes; there is no
`planned_carrier` option. If its ordered layout contains the complete
manifest-declared SI `(x, y, yaw)` triplet as a prefix and none of those axes is
locked, Mission rebases the captured base to `(0, 0, 0)` for cuRobo, restores
the returned SE(2) coordinates, and submits that prefix with all remaining descriptor axes in one
atomic `ControlTrack`. Partial/reordered carrier layouts and yaw trajectories
that cross an unauthenticated periodic branch or complete a turn fail closed.
The same carrier axes may also belong to the robot's navigation group because
Mission waits for each Motion's controller-converged terminal result before
starting the next one. Runs using overlapping groups must keep Mission as their
only control producer for those axes; Core leases remain keyed by resource-group
identity and do not arbitrate aliases across concurrent producers.

The frozen-carrier G2 acceptance contains exactly four configurations:
`split_left.yml` and `split_right.yml` use eight axes each (seven arm joints and
one inner-gripper joint held at `-0.7`), while `whole_body_left.yml` and
`whole_body_right.yml` resolve to effective native twelve-axis upper-body
descriptors (five body plus seven arm). Raw source-YAML cspace-list lengths are
not planner-axis counts. Each G2 model declares 154 base collision spheres.
The asset matrix also loads `base_navigation.yml` and the two
`mobile_manipulation_*.yml` profiles with active carrier axes. They remain valid
standalone backend inputs and may be selected by Mission with the explicit
planned-carrier contract above. `base_navigation.yml` has no attached-object
slot, so it must not be used for a motion that follows a physical attachment.

When its robot file declares the fixed `attached_object` extra link, Mission
overlays `extra_collision_spheres.attached_object` with
`attached_object_sphere_budget` (default 16). The value is an explicit public
fit budget and native capacity, not a required active count. By default the
backend uses MorphIt. Optional `attached_object_sphere_radius` selects the public
surface fit and fixes every active sphere to that positive radius in metres.
CuRobo may return fewer spheres. Mission reads back and verifies exactly those active spheres and
records coverage, surface-gap, protrusion, and volume metrics without requiring
full surface coverage. Invalid/empty spheres or an actual count above capacity
fail closed; the set is never silently truncated.

`config.locked_joints` is an explicit overlay on the robot file's
`robot_cfg.kinematics.lock_joints`; an overlay entry wins on a name conflict.
Together, the file and overlay declare the immutable set of joints that cuRobo
must remove from its optimized cspace. Their numeric values are used to build
the startup model and as pre-capture fallback values; for profiled arm planning
they are not required simulator positions. Names outside the file's cspace are
accepted only when the resolved URDF proves they are independent, non-fixed,
non-mimic movable joints reachable from the configured `base_link`. A runtime
value refresh must provide exactly this resolved name set and cannot add or
remove a name.

This lets a G2 whole-body profile declare `joint_mobile_forward`,
`joint_mobile_side`, and `joint_mobile_yaw` at exactly `0.0`, plus the selected
gripper leader, producing the native twelve-axis body-plus-arm descriptor. On
every profiled arm attempt, Mission starts from one coherent full-articulation
simulator capture (`C1`). It consumes each axis declared by the resolved cuRobo
model: active-axis values become the planner start state and every non-carrier
locked value is replaced with its position from that same capture. The adapter
then rebuilds cuRobo's fixed transforms, robot model, descriptor, and solver
caches in memory before geometry materialization; third-party cuRobo itself is
unchanged. Simulator joints intentionally absent from the model remain
capture-only. Current G2 configurations use this exclusion for eight wheel
steering/rolling joints and represent the wheels with fixed collision-sphere
proxies on `mobile_base_link`. For a frozen-carrier profile, carrier x/y/yaw
remain configured at exactly zero, and their captured positions and velocities
must also be exactly zero. A planned-carrier profile instead consumes their
live captured values as active planner state. Other captured locked-joint
velocities must be finite but are diagnostic
only. Mission publishes `mission.curobo.locked_state.verified` for the resulting
`C1`-bound map. The sealed capture does not refresh locked values; it checks
them against `C1` within the fixed `5e-4` SI position envelope, including the
observed secant drift projected over one minimum target command interval. For a
planned carrier it also requires all three active carrier velocities to remain
within `1e-3` SI units/s at both capture boundaries. This is a bounded handoff
envelope, not a trajectory-long hold claim. Frozen profiles reject a non-zero
embedded carrier; planned profiles reject unauthenticated periodic branches
and complete turns.

Mission takes a complete collision-aware capture before every plan. The solver
root is the captured world pose of the model's physical root link
(`mobile_base_link` for split G2 and `base_link` for whole-body G2). cuRobo
materializes the world relative to this root, so its internal base origin is
`(0, 0, 0)`; it is not an authored or submitted command. The four-configuration
acceptance keeps the carrier frozen and submits no physical base control. The
production Mission arm path does not call periodic projection/restoration or
turn lifting. Generic projection tests around `-pi`/`+pi` and complete turns
test only that utility layer; they are not production Mission evidence.

The capture adapter closes the complete eligible `COLLISION` set after
collision-filter and moving robot/payload exclusions and does not run the 3 m
filter itself. The materializer admits exactly those shapes whose conservative
bounds intersect the closed 3D ball of radius 3 m around the configured
`world_filter_link` world pose from the coherent simulation capture, or around
the solver root when omitted. A change in that captured link pose rebuilds the selected obstacle set. It then omits
a whole collider only when its verified maximum Z
relative to the captured native robot-entity root is at or below the fixed
`+0.15 m` support-floor cutoff. This cutoff is not a YAML option, and geometry
crossing the plane is retained whole. Only this maximum-Z test uses the native
root; obstacle poses, kinematics, and goals remain relative to the solver root,
while only radius admission may use the configured link.
Its disjoint admitted/excluded ID sets must close over every expected captured
collider; admitted IDs must exactly match the meshes actually given to cuRobo.

cuRobo v2 does not load analytic primitive buckets in this Scene path. Cuboids
remain native cuboids; spheres, cylinders, and capsules become deterministic
conservative outer triangle meshes rather than shrinking inscribed
approximations. A per-`collision_id` native-mesh signature forces a solver/Warp
cache rebuild when mesh content, scale, or source changes, while pose-only
updates reuse that mesh. Mission synchronizes and attests the same native
materialization before running the alignment gate.

Before each planner invocation, the fixed alignment gate compares exact
model/layout and joint-state identity, native FK, all 154 G2 base collision spheres,
the actual attached-payload sphere set when present,
and admitted obstacle meshes in world coordinates. The thresholds cannot be
configured: root 1 µm and 1 µrad; link position 2 mm and angle 0.5 degrees;
sphere center 2 mm and radius 1 µm; obstacle vertex 1 mm; exact obstacle ID,
digest, and topology. Mission publishes every sample, metric, and world overlay
through the public event/visualization services. Its alarm is transition-only:
rejection is immediate, while recovery requires three consecutive accepted
samples.

The Stage/FastSim capture and the collision world passed to cuRobo remain
complete indexed triangle surfaces. Solver geometry is not converted to lines.
The public overlay uses resource-backed mesh instances for admitted loaded
collision bodies and one shared unit-sphere resource for loaded robot and
attached-payload collision spheres. It publishes no mesh/sphere wireframes,
root frames, or link-error segments. Objects fully outside the conservative
`world_filter_radius` bound are absent from the loaded checker, numeric obstacle
comparison, and entity overlay; an overlap with the closed bound retains the
whole object. The alignment gate still compares every complete admitted fact,
and offline artifacts retain the complete indexed surfaces.

A same-state goal still calls the real cuRobo v2 cspace or pose planner. All
returned waypoints must remain at the captured state, after which Mission
records a successful validation without submitting control. A non-same-state
result is strictly revalidated, converted into an exact multi-frame arm
`ControlChunk`, and submitted with the resulting one-shot public planning
handle. The controller must converge. Frozen profiles submit no base control;
planned profiles submit the carrier prefix and arm axes together in one atomic
track. `PoseMotion` is never silently translated to joints.

### Independent attachment Motions

Physical and cuRobo attachment state are changed only by their own Actions.
Authors place these Actions anywhere in the Task, so the two states may
intentionally differ until another authored Action changes them:

```yaml
- name: physically-attach-dish
  type: physical_attachment
  robot: g2
  motions:
    change:
      kind: physical_attachment
      arm: left_gripper
      operation: attach
      object: dish
      link: ee

- name: add-dish-to-curobo
  type: curobo_attachment
  robot: g2
  motions:
    change:
      kind: curobo_attachment
      solver_profile: left_curobo
      operation: attach
      object: dish
```

`object` is a locked Scenario alias. A physical attach `link` may be either a
declared planning-frame semantic name such as `ee`, or a direct authored robot
link name such as `left_gripper_link`; it must resolve to exactly one physical
link. Physical detach omits `link`. Mission calls public `scene.command` with
deterministic IDs, then captures and verifies the newer scene and collision
attachment records before publishing Motion completion. Missing, ambiguous,
stale, partial, or wrong-parent evidence fails closed.

A cuRobo attachment Motion has no `arm` or `link`. It names the solver profile,
operation, and object. The selected cuRobo robot configuration owns its native
attachment link (for example,
`robot_cfg.kinematics.extra_links.attached_object.parent_link_name`). Mission
applies the rebuilt solver context and synchronizes the native attachment
manager before publishing completion. It never infers this state from the
physical scene attachment. Kinematic and Fluid Motions reject an `attachment`
field; close/open, pick/place, and fluid recipes therefore contain only their
own motion data.

The checked-out third-party cuRobo dependency has been repaired at the Warp
1.13 compatibility boundary: legacy `wp.torch.device_from_torch` calls now use
the public `wp.device_from_torch` API, and CPU plus real-CUDA mesh-cache
regressions pass. This removes that specific blocker from the current checkout;
it is not a claim that the complete eight-case G2 acceptance matrix passes end
to end. Disabling mesh collision, converting Scene meshes to OBBs, or silently
dropping geometry remains unsupported because it would weaken this contract.

### Profiled navigation

There is no additional navigation-world configuration. Mission derives a
world-Z query interval from the captured robot and attached-payload collision
assembly, raises its lower boundary by a fixed 0.1 mm contact epsilon, and adds
a fixed 5 cm upper allowance. Supporting floors and overhead geometry outside
that interval are omitted by strict positive-overlap tests. No floor height,
entity ID, costmap, footprint, collision list, rasterization, or debug-output
configuration is authored in YAML.

For every profiled Navigation Motion, Mission derives the bounded map window
from the captured base pose and absolute goal, selects only actual live
`COLLISION` entries through their collision filters, and removes the target
robot and its attached payloads from the obstacle set. Remaining inline
primitive or digest-verified convex/triangle mesh colliders are projected into
a 2D lethal-obstacle map. The target robot's actual colliders and attached
payload colliders are projected into a conservative robot-local
`MultiPolygonFootprint`. Every projected moving-collider polygon receives the
fixed 5 mm L∞ Minkowski envelope for the robot footprint and bounded capture
noise; this is not an obstacle-motion tolerance, and there is no configuration
field for the policy. Unsupported or incomplete geometry, invalid resources, or
missing robot colliders fail the Motion; Mission does not silently omit them.

For profiled navigation, immutable rigid mesh payloads are cached by FastSim's
digest-bearing `resolution_key` in a fixed entry/byte-bounded LRU. Unchanged
resources are therefore resolved and read once; later attempts combine cached
shape bytes with fresh captured poses and joints, and only decode geometry when
the map/footprint adapter needs it. Cold selected obstacles combine metadata
extraction and rasterization in one decode. Captured planning geometry is
already the effective physical geometry, including provider-applied entity-root
scale in local/compound offsets and shape scale; Mission forwards it unchanged
instead of multiplying locked Scenario scale again. Neither cache behavior nor
entity scale adds a configuration field; locked uniform scale remains an
admission consistency check.

Internally these facts remain keyed by geometry/entity ID. The current a20
capture nevertheless publishes a complete coherent world every time; there is
no running Mission per-frame delta subscription or selective pose feeder. The
existing `GeometryQuery(entity_ids=...)` and transform-delta services are
reserved for a future feeder. Deformable shapes require their own revisioned
shape-update contract and are not accepted as rigid pose updates.

For Lula, `robot_description_path`, `urdf_path`, and `end_effector_frame` are
required. `robot_root_frame` may name a live simulator link used as the dynamic
model root. `cspace_velocity_limits`, `cspace_acceleration_limits`, and
`cspace_jerk_limits` must each contain one positive value per active Lula joint
when supplied. `interpolation_dt` is the minimum uniform command period;
`min_time_span` is forwarded to Lula's c-space trajectory generator, and
`max_trajectory_waypoints` bounds sampled output at 4096. Lula profiles reject
JointMotion and collision-policy exclusions rather than falling back to IK
interpolation.

`fastsim_navigation` defaults to allowing both reverse motion and in-place
rotation. Most runs can therefore use an empty backend configuration. Common
backend overrides can remain small:

```yaml
config:
  max_planning_time_seconds: 2.0
  position_tolerance: 0.05
  yaw_tolerance: 0.05
```

Mission rejects unknown solver fields, unknown built-in backend IDs, and role
mismatches. Declaring a solver does not select it for a Motion; only the exact
`solver_profile` key does so. Hybrid A* returns a `NavigationPath`, which Mission
time-parameterizes as a multi-frame `ControlTrack` instead of reducing it to a
single joint target.

Each profiled planning attempt atomically writes one deterministic debug PNG to
`<tempdir>/fastsim-navigation-debug/<sha256(run_id)[:16]>/mission-navigation-ordinal-<ordinal:08d>-attempt-<attempt:04d>.png`
before requesting fresh `C1`. It publishes `mission.navigation.debug.attempt`
with `final: false`; a successful submission additionally publishes
`mission.navigation.debug` for the same file with `final: true`. Both events
contain the absolute path, PNG SHA-256 and byte size, image dimensions,
costmap/path revisions, and metadata digest. Debug generation is mandatory,
atomic runtime evidence, does not consume the `C1`/`C2` handoff freshness
window, and has no config field. Black pixels are lethal obstacle cells; cyan
outlines are sampled robot footprints along the path, not obstacle ghosts or a
motion-history trail. Embedded PNG metadata carries the costmap origin,
resolution, width, and height.
