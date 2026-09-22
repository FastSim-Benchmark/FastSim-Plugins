# Revolute door Motion

[English](revolute-door-motion.md) | [简体中文](revolute-door-motion.zh-CN.md)

`kind: revolute_door` is a post-grasp Motion in the `custom` Action's `move` slot.
It uses `backend: wholebody_qp`, `role: wholebody`. The standalone
FastSim-WholeBodyQP library owns Pinocchio, Coal, Pink and OSQP; Mission owns scene
capture, resource leases, physical bindings, control submission and cancellation.
No changes to the FastSim or UniRoboSim implementation are required.

The simple version opens a door with one hand. Adding **only** `secondary_ee`
gives the same QP another tool position objective. Omitting it preserves the
single-hand version. Both versions apply robot self collision, robot-door and
robot-environment constraints to the complete modeled robot, including both
arms and the enabled base. Higher positive joint weights discourage base motion;
they do not disable its coordinates.

```yaml
move:
  kind: revolute_door
  robot: g2
  ee: right_gripper_center
  solver_profile: door_qp
  door:
    object: door
    joint: hinge
    target_angle_rad: -0.872664626
  contact:
    geometry: door_recess_lip
    robot_frames: [gripper_r_left_support_link, gripper_r_right_support_link]
  secondary_ee:
    ee: left_gripper_center
    target:
      name: world_to_left_gripper_center
      pose:
        source: inline
        frame: world
        data:
          - name: assist
            position: [0.95, 0.1, 1.2]
            quaternion: [1, 0, 0, 0]
      trans: []
```

`door` selects the object, revolute joint and goal angle; `contact` owns
collision permissions and the optional `mode` (`grasp`, the default, or `push`).
Both groups are required. Omit `secondary_ee` for one hand.
Optional groups reject `null`, and all groups reject unknown fields. `grasp`,
`tool`, `tracking` and authored axes have been removed and are rejected.

Without handoff, Motion `ee` selects the primary EE at its origin.
Handoff uses the robot preset's local tip offset instead (see below).
The former `tool.point` specified a contact offset from the EE origin. Direct EE
tracking needs no such offset. Both primary and secondary EE names must belong to the complete robot model.

`door.joint` resolves a unique authored name on `door.object`. Its child link
automatically supplies the panel frame. At the first revalidated capture, read the
current EE position `p0` and panel pose `T_d0`, then freeze `p_local = T_d0^-1 p0`.
Each subsequent reference is `T_d(t) p_local`, advanced around the measured hinge
by the automatic lookahead. No authored grasp link, door-side point or tool-side
point is needed. Collision geometry never selects the kinematic position reference.
Capture once per Motion: recapturing each cycle would hide slip. A new Motion
establishes its own reference.

Physical grasp acquisition is a precondition. Initial zero error follows from
capture and cannot prove contact or an established grasp. Progress retains
`grasp_error_m` for the geometric EE-to-frozen-door-reference deviation. It detects
subsequent position drift, not contact force. At the first capture, opposing
contact normals on distinct declared contact frames can establish a geometric
witness. Those collider pairs stay frozen. During pulling, at least one original
pair must retain signed gaps within the model position tolerance (including the
penetration bound), with distinct surface witnesses separated across the current
finger centers. Mesh penetration normals can jump at triangle seams; they
establish the pair but do not redefine it every frame. This permits compliant or rolling
contact without treating the TCP as a welded material point. It does not prove
force closure. With retained contact, the arc advances from the current measured
grasp so permitted rolling does not pull the tool back toward a welded TCP.
Without an initial opposing witness, the captured-reference tracking and original
TCP drift guard remain active. The frozen diagnostic reference is never reset.

### Single-sided panel pushing

Set `contact.mode: push` for a hand that already touches a door panel. This mode
requires a declared finger collider within the position tolerance, a compressive
normal with a lever in the requested hinge direction, and continuity on the
initial panel side. It rejects missing geometry, excessive penetration, normal
separation, and contacts that would require pulling. Tangential surface sliding
is allowed. The QP tracks a measured finger surface witness with a point task;
it does not impose a frozen TCP-to-panel transform or opposing-grasp test.
`diagnostics.push_contact` reports the selected finger, gap, and surface point.
This geometric evidence does not measure contact force. A two-hand `handoff`
must still start in the default `grasp` mode.

Read the axis from the selected physical revolute joint. At the first capture,
freeze its tool-local direction `u0 = R_ee(0)^T a_h(0)`, then constrain
`R_ee(t) u0 ≈ a_h(t)`. This retains the EE's initial overall inclination relative
to the hinge while allowing only spin around the hinge axis. No predefined EE
axis needs to be parallel to the hinge. The numerical band reuses the solver's
`alignment_tolerance_rad`. Observed inclination drift outside that band fails
without a retained opposing-contact witness; with that witness, the same QP cone
continues correcting inclination while measured contact validity gates execution.

`contact.geometry` is the exact ID of the independently marked collider (formerly
`handle_geometry`). `contact.robot_frames` contains the robot frames permitted to
touch it (formerly `contact_frames`), typically finger or gripper contact surfaces.
QP clearance is exempted **only for those frames paired with that single collider**.
Other colliders on the same link, other robot parts and environment constraints
remain active. The list must be nonempty with unique nonempty names. It does not
create a grasp, change simulator collision flags or control contact forces.

Contact geometry may belong to the panel link or its fixed descendants. Runtime
checks its rigid relationship to the selected hinge; another door or an intervening
movable joint is rejected. Its owning link comes from the collision catalog without
extra authoring. Kinematic tracking always uses the hinge child and initial EE.

For a recessed grip, manually split the load-bearing lip into its own mesh and
declare it as an **independent physical collider**, then select it with
`contact.geometry`. No additional grasp link, point or handle naming is required.
Splitting only the visual mesh is insufficient if capture still exposes
the whole panel as one collider. The adapter preserves captured triangle meshes; declared convex components
remain separate. Avoid an upstream convex hull that already fills the cavity.

`secondary_ee.target` uses the existing **PoseTarget `name / pose / trans`**,
replacing the custom `tool_frame / position / weight` fields. The final relation
(`target.result`) selects the second tool frame, which must exist in the robot
model and differ from the primary tool. Inline, local and remote pose sources are
validated and frozen at admission. World, robot, object, object_link and ee frames
and constant, sampled and lookup transforms use the common Pose contract. Quaternions
are WXYZ; `trans` is required and can be empty. `robot` uses the aligned model root;
`ee` uses the current secondary tool pose.

The full chain is resolved from the first revalidated capture. Select the generated
position nearest to the current secondary tool in world space, breaking ties by
generation order, then freeze that world target. Progress includes
`secondary_goal_index`. This deterministic local selection is not a global
reachability search. The second tool retains position-only tracking with free
orientation. Quaternions still participate in chain translation and must not be
discarded before expansion. Its internal position weight remains 2.0. Secondary
error is reported but is not an additional door-completion condition.

Completion uses only the **measured physical door angle** and the internal
`RevoluteMotion` detector's default tolerance. `angle_tolerance_rad` is no longer
an authoring field; supplying it is rejected. Entering the internal tolerance in
the goal direction or passing the goal completes the motion. Predicted angles,
EE errors and command counts cannot declare success.

`door.target_angle_rad` must be finite and within the physical joint limits.

Tracking parameters are derived internally. Each cycle uses the perpendicular
captured EE reference radius `r`, control period `dt` and modeled joint speeds to
select the angular lookahead: `min(alignment_tolerance_rad, v_tan * dt / r,
remaining angle)`. Position alignment precision is a contact/measurement tolerance,
not an extra cap on the commanded arc chord.
Here `v_tan` is the reference-speed upper bound from the tangential point Jacobian
and movable joint rate bounds. Held joints contribute no speed; both URDF limits
and solver joint motion preferences bound the rates. This chooses a reference
advance; QP constraints still determine actual feasible velocity. Under the angular
precision cap, smaller doors receive proportionally smaller linear advances.
Reject a radius unresolved at model position precision or no modeled tangential
motion capability.

Contact gaps and the fallback EE-to-panel-reference guard reuse `alignment_tolerance_m`. Solver model
alignment defaults are 0.002 m and 0.01 rad; these remain shared model settings rather than per-Motion
tracking knobs. The command budget is `ceil(motion_timeout_s / dt)`. A final measured
completion check is allowed after the budget's last command, but no further command
can be sent. The outer Motion wall-clock timeout also remains active. Budget and
timeout exhaustion can only fail, never substitute for measured completion.

Legacy flat fields are rejected. Move `handle_geometry/contact_frames` to
`contact.geometry/robot_frames`. Remove `grasp`, `tool`, `tracking`, all authored
axes and `angle_tolerance_rad`; use PoseTarget for the secondary goal. Recompile
Plans and do not reuse checkpoints across a changed Plan.

Blueprint bindings may change existing numeric leaves, including inline secondary
candidate coordinates. Objects, joints, contact geometry, robot contact
frames, Pose names and external source identities are frozen selectors.

Physical grasp acquisition precedes this Motion. It creates no weld, door motor or
contact-force controller. The contact witness and fallback position guard above
validate subsequent observations. `contact.geometry` rejects compounds. The primary grasp
retains its initial hinge-relative inclination with free spin around the hinge;
both hands share whole-body velocities and hard constraints.
The secondary objective is weighted, not a strict priority. Moving geometry and
velocity are reread from each revalidated state, without authored angle gates,
waits or staging waypoints. Step-budget or Mission timeout exhaustion is failure.

## Installation and control contract

Install the standalone repository and Mission's optional `wholebody` extra in
the Python 3.12 `isaac6` environment. Other Mission backends do not import native
QP dependencies. Physical execution uses the three-layer declaration:

```yaml
door_qp:
  robot: /assets/robot.yaml
  solver: /assets/qp.yaml
  profile: /assets/profiles.yaml#door
```

Set `reference_link: mobile_base_link` in the robot asset alongside `schema` and
`urdf`. Mission owns this common robot mapping for alignment and the 1 m window;
it is not forwarded to the solver. `profile.base_link` selects the solve chain
and may differ from the physical reference link.
The following direct declaration constructs only the numerical backend; without
robot mapping it cannot execute a physical door motion:

```yaml
door_qp:
  backend: wholebody_qp
  role: wholebody
  config:
    urdf_path: robot.urdf
    tool_frame: right_gripper_center
    geometry_backend: cuda
    dt: 0.02
    safe_distance: 0.02
    activation_distance: 0.12
    max_iterations: 10000
    joint_motion:
      joint_mobile_forward: {speed_limit: 0.12, weight: 0.6}
      joint_mobile_side: {speed_limit: 0.12, weight: 0.6}
      joint_mobile_yaw: {speed_limit: 0.25, weight: 0.6}
    held_joints: [idx71_gripper_r_inner_joint1, idx31_gripper_l_inner_joint1]
    held_joint_targets: {idx71_gripper_r_inner_joint1: -0.78, idx31_gripper_l_inner_joint1: 0.0}
    excluded_frame_pairs: []
    allowed_static_contacts: {}
```

Supply audited self-collision exclusions for the actual mechanism; the generic
default excludes nothing. Explicit static contact permissions can handle modeled
wheel-ground contacts but cannot exempt dynamic geometry or any door geometry.
The physical component must grant one joint-position group containing **every
independent solver joint**. G2's reduced mimic model has 35 independent velocity
coordinates; mimic followers must not be commanded independently. `dt` must obey
the granted command-rate limit. The robot and door must both belong to the
plugin's compiled bindings.

Every command uses a public collision-aware planning capture and one-shot
revalidated submission handle. The QP consumes the revalidated observation,
including the measured hinge and moving geometry. All robot joints are submitted
atomically with `ALL_FRAMES_APPLIED`, then recaptured. Completion consumes a new
physical angle observation and submits no further motion segment. Reset, stale
timestamps, changed geometry layouts, mismatched model frames, solver rejection,
missing seals and failed control segments reject execution and release owned
resources. Existing submission cancellation drains the submitted segment.

Primitive geometry, declared convex meshes and original triangle meshes are supported. Unsupported
resource representations and nonuniformly scaled curved primitives are rejected.
The adapter verifies collision-bearing URDF frames against captured physical
frames; this is not a proof that two different mesh assets are identical.

This is a local differential controller. It can stop at a local minimum and does
not guarantee that every second EE target is reachable before the door goal.
Discrete linearized inequalities do not prove continuous physical collision
avoidance under arbitrary tracking error, latency or contact dynamics. Solver
rejection is not a certified physical emergency stop. Unit/contract tests are
separate from full G2 scene acceptance and end-to-end control-rate measurements.

`PosePathMotion`, `pose_path`, its transform expansion and MPC session helper
have been removed. Old configurations fail strict decoding. The shared navigation
trajectory utilities and standalone cuRobo MPC backend interfaces remain.

Position references are integrated persistently from the prior command, while
kinematics and inequalities always use measured state. Non-held joint tracking
error beyond `max_tracking_error_si` (default 0.05 in joint SI units) rejects the
execution. Locked coordinates have zero QP velocity at their current measured
positions: an uncommanded gripper cannot supply fictitious avoidance motion.
The drive reference separately retains the last fully applied command, including
completed physical-joint holds. Passive coordinates follow fresh measurements.

Passive closure measurements just outside a URDF limit are bounded only within
the existing positional/angular model precision. The numeric state and its hold
use the same bounded value, preserving zero modeled velocity. Raw observations
remain unchanged; `passive_limit_adjustments` reports measured and model values.
Larger deviations are rejected; active-joint limits are not relaxed.
For all scalar joints, float32-sized boundary roundoff (at most
`32 * float32.eps * max(1, abs(bound))` in joint SI units, allowing accumulated
pose/joint conversion roundoff as in geometry alignment) is reconciled before
constructing the numeric state and hold. `joint_limit_roundoff_adjustments`
discloses these corrections without changing observations or URDF limits;
larger active-joint hold violations still fail.
`held_joint_targets` is validated against locks and scalar limits; it does not
override the measured lock or command a new physical grasp. With no previous
applied reference, initialization uses the measured position. This preserves an
existing position-drive preload without estimating contact force.

## Geometric pull-to-push handoff

Add `handoff` to a custom Action's `revolute_door` Motion to enable Mission's
`pull → release → push` policy. `secondary_ee` alone retains its original,
fixed-world position objective; it does not release the pulling hand.

```yaml
# Fields inside the custom Action's move Motion; contact frames must match right_tip.
handoff:
  pull_effector: right_tip
  push_effector: left_tip
  push_geometry: door_inner_panel
secondary_ee:
  target:
    name: world_to_left_gripper_center
    pose:
      source: inline
      frame: object_link
      object: door
      link: panel
      data:
        - name: inside_push
          position: [0.35, 0.0, 1.1]
          quaternion: [1, 0, 0, 0]
    trans: []
```

`handoff.order` defaults to `support_then_release`, preserving the existing
supported transfer. `release_then_enter` requires the helper to be prepared at an
outside waiting pose upstream; it does not reposition the helper before release.
It certifies a swept entry, holds
the pulling pose until the measured panel angular speed stays below model angular
precision for at least `max(0.2, 2*dt)` seconds, releases incrementally, and finishes
the physical withdrawal before admitting helper entry. The helper arm is held
during release/withdrawal. The door must again be stationary, and every fresh
entry step rechecks the swept path. A moving released door or invalidated entry
fails explicitly. Only established inside contact enables final pushing.
This order requires passive door stability; it creates no brake, weld, supporting
contact, or hidden door actuator. Its telemetry stages are `pull`,
`wait_still`, `release`, `withdraw`, `enter`, `establish_contact`, and `push`.

These coordinates are illustrative and **must be annotated for the asset**.
Use a point on the permitted inner surface, avoiding bins, racks, handles and
contents. The annotation's +Z axis points into the permitted inside approach
space; its quaternion is WXYZ. It describes the surface side, not an EE attitude.
`link` must be the selected hinge child or a fixed descendant. The exact
`push_geometry` must belong to that moving door and be an independent,
non-compound collision shape. Keep the frame, bins and contents as separate
captured obstacles. Do not exempt a convex hull covering both the panel and bins.
A point annotation cannot compensate for missing obstacle geometry.

Declare the referenced presets in the robot asset (both `fastsim-robot/1` and
`fastsim-robot/2` support `effectors`):

```yaml
effectors:
  right_tip:
    frame: right_gripper_center
    point: [0.0, 0.0, 0.0]
    contact_frames: [gripper_r_left_support_link, gripper_r_right_support_link]
    open_joints: {right_finger_joint: 0.04}
  left_tip:
    frame: left_gripper_center
    point: [0.0, 0.0, 0.0]
    contact_frames: [gripper_l_left_support_link, gripper_l_right_support_link]
```

Frame/joint names and opening targets are asset-specific. `point` is a local
control-tip offset in metres, used to seed the region search. The pushing task
selects a measured surface witness from all permitted contact links and expresses
that witness in the registered EE frame; it does not drive the TCP into the panel.
Both finger bodies and pads can be declared, while the palm and wrist retain avoidance. Primary `frame` must equal the profile EE/tool frame;
the secondary result must match the pushing preset's frame. The primary contact
list must equal `contact.robot_frames`, and the two lists must be disjoint.
Primary opening joints must be scalar, independent URDF joints, held by the
profile during pulling; opening targets must respect URDF limits. Ordinary free
coordinates open through QP integration. A closure locked by the tree-planning
contract instead requires a separately admitted physical-joint group: after a
feasible release step, Mission closes the capture, executes that bounded physical
motion, and recaptures the changed geometry. It never unlocks the tree model.
Opening proceeds from measured positions in increments of at most one quarter of
the joint's linear or angular model tolerance (0.5 mm with a 2 mm linear tolerance).
Each physical increment requests one QP period; physical velocity limits and
settlement still apply. Between increments the whole-body QP can adjust the hand
pose; successful adjustments become the next hold reference. Further opening
pauses when another obstacle is closer than the avoidance distance. When every
declared primary finger clears the captured handle and its outward translation path,
release ends and
the measured partial aperture is held during retreat. The preset opening target
is a maximum stroke, not a mandatory full opening. Geometry-free numerical
callers instead require the authored opening position within model tolerance.
These discrete checks do not certify a continuously collision-free opening sweep.
Withdrawal admission additionally uses bounded conservative advancement against the
captured handle geometry. A positive current gap with an obstructed intermediate
exit pose does not admit release. The distance bound covers pure translation at the
captured door pose; it is not a certificate for later door motion or all scene obstacles.
`release_path_clear` records the result. An uncertified path keeps incremental release
active; reaching the gripper limit cannot bypass it.
When a finger approaches another obstacle, the primary pose reference recovers one
model tolerance of working clearance beyond the avoidance boundary before further
opening. This translation is limited by the currently available handle clearance;
`release_pose_offset_m` reports it. Holding exactly the measured pose at the hard
avoidance boundary is insufficient to make room for the next jaw increment.
Release and push each start a new progress interval; helper preparation time is
not counted against completion of the physical release.

Mission resolves/admit-freezes the Pose source and transform chain once. It then
freezes each candidate in the admitted panel-link frame and reconstructs
`T_world_link(t) * T_link_candidate` from every revalidated capture. The selected
candidate index stays fixed. The same capture supplies robot positions, measured
hinge state, door pose and obstacle geometry; an anchor identity change fails.
There is no per-tick file/network reload or repeated sampling.

In handoff mode, the annotation's +Z selects the inside approach direction; its
position is a region marker, not a unique contact target. Mission projects the
measured helper contact surfaces onto the inward-facing triangle-mesh or box surface with a
positive opening moment arm, clipping the hinge dead zone at model precision.
An interior visibility ray rejects hidden back faces of layered panels; an invalid
nearest projection searches the remaining surface candidates. The
surface reference is recomputed from measured geometry, preserving mesh holes.
This local projection is not a global reachability proof; QP collision and joint
limits still gate commands. Other geometry representations fail explicitly.
Without `handoff`, `secondary_ee` retains its point-target semantics.

The readiness gate uses the **measured finger-surface witness**: within model position tolerance of the selected visible inner surface and actual
panel collider, on the permitted side. Merely approaching within centimetres does
not authorize release. Each finger is admitted separately, so one inside finger
does not exempt another finger on the wrong side. The distance probe has a 1 mm radius. Full robot
geometry must clear all non-exempt scene pairs. Only the declared pushing links
are admitted against the exact push collider when approaching its inside region;
other robot parts, door frame and contents retain avoidance. QP feasibility
gates each submitted command. After the primary hand clears its handle, its
handle exemption is removed. Leaving the admitted push region fails.

If the assisting hand starts far away, the pulling hand first holds its captured
pose while the helper approaches the outside of the annotated surface. The
staging offset uses the panel's outermost extent and the complete tool branch's
support along the surface normal, plus safety and model margins. Its selected
panel-local reference stays fixed for this stage; the tool center must reach it
within model position tolerance. No bounding-sphere diameter is used as a reach
distance or completion tolerance.
A hand already in the admitted inside region skips this preparation. The phase
remains `pull`; this is not a grasp-acquisition step or a fixed door-angle gate.
Pulling ramps in over one second. The pushing-tip velocity starts at zero,
slews at 0.08 m/s², and approaches with a 0.06 m/s bound. Release and withdrawal
support references use a 0.005 m/s requested speed bound and 0.005 m/s² acceleration.
Both hands use the same QP.
After measured gripper opening, the primary hand follows a 0.15 m outward retreat
with a twelve-second quintic ramp. During withdrawal the helper follows the measured
inside surface without advancing the panel. Panel advance starts only after the
retreat reference finishes and the measured primary position reaches its endpoint
within model tolerance; elapsed time alone is insufficient. Completion also requires
measured retreat and subsequent door-opening progress. `primary_retreat_complete`
and `primary_retreat_error_m` expose this gate; measured retreat progress can refresh
the no-progress interval. After admission, normal pushing uses the full angular lookahead,
a 0.02 m/s requested speed bound and 0.08 m/s² acceleration, preserving the previous
velocity at the transition. These are local task references, not hard Cartesian speed bounds
or a certified global retreat
path; a blocked or unreachable route can still fail. Collision constraints may
change the achieved velocity. Reduce `solver.config.dt` for denser control; the
existing timeout determines the step budget, and the simulator must support that
control cadence.

Neither pulling nor switching requests, subscribes to, or tests force feedback.
A finger-surface witness within model contact tolerance permits readiness; this
is not evidence of applied force.
Before release, the helper also enters the inside half-space with all declared
finger geometry. Its entry reference uses the tool center projected onto the
region, offset by the measured outward support extent, safety margin, and model
position tolerance so the endpoint is not exactly on the avoidance boundary.
Before moving inside, all collision geometry on the terminal tool branch,
including non-contact palm/wrist geometry, must have a clear swept
translation to the entry reference against all non-exempt obstacles, including
the panel. A blocked path holds the helper's velocity at zero while the pulling
hand keeps opening the aperture. The gate uses measured geometry, not a fixed
opening angle or an asset-specific point; QP avoidance remains active. The
`assisting_inside_path_clear` diagnostic reports this geometric check.
The center must project onto the region and the finger bounds must be inside at
model precision. Once the complete entry path is clear, the primary hand holds
that measured pose while the helper enters and settles onto the panel. Pulling,
entry/contact, release/withdrawal, and pushing therefore run in successive stages.
If a fresh helper posture blocks entry again, stop the helper and resume pulling
until the path is clear; an earlier clearance check does not permanently admit it.
During this interval the helper uses an existing secondary SE3 task to retain its
prepared orientation, with translation advanced by a bounded control-period step.
An orientation-free point task cannot certify the translation-only swept path.
The ordinary surface-point task resumes once the declared fingers are inside.
The terminal branch is derived from the tool frame's parent joint; its complete
geometry also determines the outside staging envelope. While the primary pose
is held for entry, only the helper's independent arm branch moves. The shared
carrier and pulling branch retain their existing drive references. The arm
branch ends at the two tools' common kinematic ancestor, without joint-name rules.
Full-body control resumes during aperture creation and subsequent pushing.
Finger/panel avoidance remains active during entry; an edge touch cannot stand in
for an inside push. Actual finger-surface witnesses take over after entry. Helper
tracking includes the measured rigid velocity of the moving panel, so a constant
panel speed does not require a permanent position lag. After withdrawal completes,
the pushing reference removes any feedforward component opposite the requested
opening tangent. A panel recoil must not command the unilateral pusher to retreat;
the existing speed and acceleration bounds still apply.

No transition angle or force threshold is annotated. The no-progress interval is
five seconds during pulling and twenty seconds during release/pushing, allowing
the slower release and withdrawal to finish. Progress requires at least 0.005 rad of
measured opening or the stage-specific evidence below. During pulling, measured
helper approach exceeding model position tolerance also counts as progress, both
in outside preparation and the subsequent inside approach. During pushing, a
measured door advance starts a new helper-distance baseline; reducing that gap
also counts as progress while the finger reapproaches the moving panel. Increasing
the gap alone cannot restart the timer or baseline. During release, measured
movement toward the opening limit also counts. Admitted-region loss checks remain
active. Successful completion
requires the measured target angle plus measured progress during the push phase.

Mission owns this state machine in `task/motions/door_execution.py`. The numerical
backend now starts with `start()` and consumes `WholeBodyProblem(q, target,
obstacles, point_tasks, joint_targets)` in model coordinates. It only resets and
solves; it receives no Motion, door target or annotation source and never calls
FastSim. This replaces the previous `start(motion)` adapter contract. Mission
uses FastSim's existing public planning-capture and sealed-control channels;
no force service or protected runtime change is needed. Progress events include
`handoff_phase` (`pull`, `release`, `push`). Diagnostics include capture and
integration intervals, door-frame TCP drift and drive-reference displacement,
model-frame primary velocity, opposing-contact gaps, and helper preparation
state. Release diagnostics include incremental joint targets, measured release
positions, and minimum finger clearances to the handle and other obstacles.
`secondary_error_m` is the distance to the selected region reference in
handoff mode; `push_region_point_world_m` records that reference and `push_contact_frame`
identifies the selected finger geometry frame. These distinguish
measurement, geometry and command tracking.

`secondary_ee.target` is required when a secondary EE is present. The former flat
`secondary_ee: {name, pose, trans}` form is rejected; migrate it by wrapping those
fields in `target`, including Blueprint numeric binding paths.

### GPU geometry option

The example profile selects `geometry_backend: cuda`; omit it or set `cpu` for
CPU-only execution. Install Mission's `wholebody-gpu` extra and the standalone
QP `gpu` extra (Warp 1.13) in `isaac6`. CUDA must be available; there is no silent
CPU fallback. GPU initialization and kernel compilation occur during backend
preparation, not on the first command. Streams and buffers persist across
Motions and are released when the backend closes.

Mission remains the only source of captured geometry, poses, velocities and
contact permissions. `WholeBodyProblem` carries those values to the numerical
backend. GPU computes conservative collision bounds and relative Jacobian rows;
CPU Coal supplies distances against the captured convex or triangle geometry, and
CPU OSQP solves the dynamically compacted QP. TRIANGLE_MESH resources retain
their original triangles; CONVEX_MESH resources retain their declared convex model. No bottom-layer interface changes
are needed. Small scenes may be slower due to transfer and launch overhead.

`config.geometry_device: cuda:1` selects a visible device; omitting it selects
Warp's current CUDA device. The selection is passed Mission → numerical config →
GPU owner, and governs allocations, streams and launches. There is no hardcoded
GPU model or device zero. `cpu` requires this field to be omitted. This is NVIDIA
CUDA acceleration; AMD/Metal GPU acceleration is not implemented. See the
[Warp 1.13 compatibility matrix](https://nvidia.github.io/warp/v1.13/user_guide/compatibility.html).
Only the current Linux/Python 3.12/RTX 5090 combination was hardware-tested.

The adapter no longer fills triangle-mesh cavities by converting them into a
single convex hull. Original geometry IDs, transforms, scale and contact
permissions are unchanged. If the capture already contains a convex hull or box,
its lost concavity cannot be restored. Triangle surfaces do not certify global
inside/outside occupancy for non-watertight assets; ambiguous normals reject the
numerical step. This is not a physical opening guarantee. The read-only
`benchmarks/fridge_cavity.py` checks source USD triangle fixtures through the real
Mission resource adapter; it does not replace a live capture integration test.

### Physical-base obstacle window

Mission admits the conservative **1 m closed ball around the current measured
physical base link**, plus the Motion's declared contact and push geometries,
to the numerical QP. Those task dependencies remain available at extended arm
reach; no particular asset IDs are hardcoded. Configure `robot.reference_link` with that physical link's authored name.
The same measured link aligns the solver model and centers the obstacle window. The center comes from that link's world pose in the revalidated
capture and is transformed into the solver model frame. Missing physical link
state rejects execution; the USD entity root or reconstructed model root is
never used as a fallback. This is a 3D radius, not a whole-robot or EE envelope.

As in cuRobo's radius policy, obstacle size participates in conservative admission:
a large collider whose center is outside 1 m can remain if its bound intersects
the ball. Halfspaces use signed distance to their surface/solid side. Bounds only
select colliders and do not fill mesh cavities. The window is recomputed each
step as the base and obstacles move; declared pair exemptions stay unchanged.
Self-collision remains part of the numerical robot model. Obstacle capacity applies
to the selected list, and overflow is rejected rather than truncating it.

The complete geometry catalog/cache is retained, but the adapter filters ordinary
far-field obstacles before conversion and the policy filters again before
constructing `WholeBodyProblem`. Required contact and push geometry bypass both
windows. Conservative bounds admit the entire collider if any portion could
intersect the ball; they never select by centroid alone. Far-field
minimum-distance diagnostics are consequently absent from the numerical result.
The fixed 1 m window is the requested policy, not a guarantee for arbitrary arm
reach or high-speed obstacles approaching between control updates.
