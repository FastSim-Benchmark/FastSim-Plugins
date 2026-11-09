# Independent planning payloads

[中文](planning-payloads.zh-CN.md)

Use `curobo_attachment` to register collision geometry for an object already
held by a physical gripper. This Motion changes Mission's planning relationship;
it does not create a simulator attachment, weld, grasp force or contact filter.
Closing a hand does not register a planning payload automatically.

Each independent payload needs one fixed collision slot in the complete robot
model. The slot name is `attached_object` (legacy) or starts with
`attached_object_`. Each slot must be an identity `FIXED` child of exactly its
authored hand link or named TCP. Declare both hands in every cuRobo model/profile
used to plan this robot, including profiles controlling only one arm. A profile
without the other hand's slot rejects the full context; it cannot discard that
payload. Extra links are numerical model topology, not simulator attachments.

The public Run YAML uses `plugins.mission.config.solvers.<profile>.solver` with
`schema: fastsim-solver/1`. Merge this fragment into **each** existing solver
asset, keeping its complete `kinematics` geometry and self-collision mapping:

```yaml
schema: fastsim-solver/1
backend: curobo
config:
  attached_object_sphere_budget: 16
attachments:
  left_gripper_center: []
  right_gripper_center: []
```

`attachments` maps exact URDF anchor names to lists of intentional grasp-contact
links. Empty lists keep all hand/payload pairs enabled; add only the real gripping
contact links when needed. It does not request physical attachment. The compiler
emits `attached_object_<anchor>` for multiple anchors, independent of the selected
EE or mapping order. One anchor retains the legacy `attached_object` name. Both
anchor paths and their captured inactive-joint locks survive reduced-tree pruning.
Complete robot models also retain existing collision spheres when adding branches.

For explicit slot names, the same public **`solver.kinematics`** mapping accepts
the following `extra_links`. Keep the robot collision geometry and self-collision
configuration alongside them; `robot_cfg` is generated output, not a public solver
asset field:

```yaml
extra_links:
  attached_object_left:
    link_name: attached_object_left
    parent_link_name: left_gripper_center
    joint_name: left_payload_joint
    joint_type: FIXED
    fixed_transform: [0, 0, 0, 1, 0, 0, 0]
  attached_object_right:
    link_name: attached_object_right
    parent_link_name: right_gripper_center
    joint_name: right_payload_joint
    joint_type: FIXED
    fixed_transform: [0, 0, 0, 1, 0, 0, 0]
```

Explicit slots must have distinct URDF parents below the selected model root,
unique joint names and identity `FIXED` transforms. Optional
`extra_collision_spheres` must name declared slots and match
the configured anchor capacity (default `config.attached_object_sphere_budget`) per slot. If `attachments` also names an
explicit slot's parent, its contact exclusions are merged into that slot rather
than creating or replacing another one. Unknown anchors, movable links, slot
collisions and inconsistent capacities fail before native solver construction.

Mission allocates `attached_object_sphere_budget` spheres **per slot** (default
16), adds these slots to configured collision links and native FK tool frames,
and keeps them out of the selectable task EEs. Sphere fitting, capacity checks,
captured geometry digests, link-local readback and world-frame FK attestation
apply independently to each payload. A partial upload failure rolls back all
payload slots; a failed rollback invalidates the native planner.

Profiles for the same robot in one solver session share a bounded, four-entry
CPU cache of certified object-local shape fits. Geometry, fit policy and fitter
identity must match. Each use still recomputes grasp-frame conversion, float32
checks and native attestations; native tensors are not shared by this cache.
Different robots or sessions do not share it, and closing a backend clears it.

Optional `config.attached_object_sphere_capacity_overrides` maps declared anchor
links to smaller capacities, for example `{left_gripper_center: 3072}`. Values
must be positive integers no greater than the global budget; other anchors keep
the global allocation. Per-object fitting budgets remain controlled by
`attached_object_sphere_budget_overrides` and must fit the actual selected slot.
Omitting the option preserves existing behavior. Insufficient capacity rejects
the payload instead of truncating geometry or disabling collision checks.

Optional `config.attached_object_active_capacity_only: true` is available for
fixed-model motion planning. All profiles still declare the same complete anchor
topology. Native motion models reserve the full authored capacity for each
currently registered payload, and one inactive negative-radius placeholder for
each unoccupied slot. No occupied geometry is dropped. Changing the active anchor
set retires the previous native motion model and rebuilds world/payload readback;
the aggregate sphere index limit is checked before allocation. FK anchor links,
physical collisions, fitting tolerances and active-payload attestations remain
unchanged. The default is `false`; legacy structural-profile planning rejects
this option. A logical payload registration never creates a physical connection.

For fixed models, `config.warmup_on_first_capture: true` may defer synthetic
motion warmup until a captured numeric motion configuration is available. The
complete public FK model remains prepared; the first motion model still runs the
ordinary warmup before loading and attesting the captured world or planning the
task path. This avoids warming a whole mobile/bimanual coordinate space for a
fixed-carrier single-arm task. Default `false` keeps eager preparation unchanged.

Optional `config.warmup_on_model_rebuild: false` keeps a successfully completed
profile warmup when captured fixed transforms or active capacities require a new
native planner. The first warmup still runs; only repeated synthetic warmup
queries are skipped. New planner resources, world loading, geometry attestations
and native trajectory checks are still performed. The default `true` preserves
warmup after every rebuild. Closing the backend clears the warmup state.

After physically gripping the phone and charger, use explicit Motions in a
custom Action (the following is its `motions` mapping):

```yaml
register_phone:
  kind: curobo_attachment
  robot: g2
  solver_profile: arms_curobo
  operation: attach
  object: phone
  link: left_gripper_center
register_charger:
  kind: curobo_attachment
  robot: g2
  solver_profile: arms_curobo
  operation: attach
  object: charger
  link: right_gripper_center
```

`object` is a Task-resolved entity alias. `link` selects a predeclared hand anchor;
the hand-to-object transform comes from the same measured capture as the object's
complete collision geometry. Existing Motions omitting `link` keep the legacy
profile-owned `attached_object` anchor. Explicit anchors allow two payloads in
one profile. Different profiles on the same robot also share all registered
payloads for planning. Registration is fenced against concurrent planning.

With the existing optional `config.compound_payloads: true`, one profile may
register multiple distinct objects on the same anchor. Mission keys each such
registration by profile, anchor and resolved object identity; detach removes
only the specified object, including after checkpoint restoration. Duplicate
registration of the same object still fails. The default `false` keeps the
one-object-per-profile-and-anchor rule. The backend retains every member's
geometry, fit/capacity checks and captured collision-filter metadata in the
compound model. It is a co-moving planning snapshot, not a physical constraint;
articulated member motion must still be checked in simulation.

A left-arm Joint/Pose plan retains the right-hand payload, and vice versa.
Joint holds control which coordinates may move; a shared base/torso can move
both hands and their payloads through native FK. Both payloads participate in
environment and robot self-collision checks, including payload-to-payload pairs.
Keep their mutual and opposite-arm pairs enabled in `self_collision_ignore`;
grasp-contact exclusions must remain limited to the intended gripping geometry.
Payloads are excluded from the environment only while their robot collision
spheres represent them. Every submission revalidates both measured grasp
relations and payload selection witnesses; a slipped or removed payload cannot
silently disappear from the collision model.

To unregister one object, issue `operation: detach` with the same `robot`,
`solver_profile`, `object` and `link`. Only that registration is removed. The
other payload remains active, and the unregistered object's captured geometry
returns to the environment subject to the existing collision/floor/radius filters.
This does not open a gripper or alter physical constraints. Withdrawal recipe
`payload` mappings also accept `link`. Checkpoints retain each explicit anchor.

Register the charger as the entity containing **all** its collision geometry,
including every cable link or collider, rather than selecting a head-only proxy.
Mission fits the complete captured object's link geometry and checks both objects
against each other, the robot and the environment. Long thin cables can require
more spheres; use the existing `bounded` fit policy and explicit protrusion limits
when complete-volume coverage is required. An insufficient fit budget must be
resolved without discarding the cable. Captured geometry is a planning snapshot;
it does not predict flexible-cable deformation during physical motion.

The synchronized attachment manager belongs to MotionPlanner. Standalone IK and
MPC retain their existing refusal while planning payloads are active. This
feature provides collision planning, not proof of physical grasp stability or
force control. Verify the actual phone/charger meshes and gripper contacts in
the asset-backed physical task before treating a run as validated.

## Opt-in authored collision filters

CuRobo solver `config.preserve_authored_payload_collision_filters` defaults to
`false`. Omission preserves the existing planning collision policy, even when
captured assets declare collision layers. Set it explicitly to `true` to apply
bilateral authored payload/world exclusions through the companion cuRobo
`MotionPlanner.set_collision_pair_filters` API. Only the selected member's sphere
indices are excluded; other members, robot spheres and obstacles remain checked.
Missing API support and mixed filter policies within one combined fit fail
explicitly. Detach and world updates clear stale exclusions. Filter metadata is
retained in geometry/environment digests regardless of this execution option.
