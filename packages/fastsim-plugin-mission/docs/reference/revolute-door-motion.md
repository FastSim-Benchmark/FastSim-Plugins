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
  arm: whole_body
  solver_profile: door_qp
  door:
    object: door
    joint: hinge
    target_angle_rad: -0.872664626
  contact:
    geometry: door_recess_lip
    robot_frames: [gripper_r_left_support_link, gripper_r_right_support_link]
  secondary_ee:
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

`door` selects the object, revolute joint and goal angle; `contact` owns only
collision permissions. Both groups are required. Omit `secondary_ee` for one hand.
Optional groups reject `null`, and all groups reject unknown fields. `grasp`,
`tool`, `tracking` and authored axes have been removed and are rejected.

The solver's `tool_frame` selects the primary EE, using that frame's origin.
The former `tool.point` specified a contact offset from the EE origin. Direct EE
tracking needs no such offset. The solver's `tool_frame` remains a robot-model
frame selector, distinct from the removed Motion `tool` group.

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
subsequent position drift, not contact force or independent grasp validity.

Read the axis from the selected physical revolute joint. At the first capture,
freeze its tool-local direction `u0 = R_ee(0)^T a_h(0)`, then constrain
`R_ee(t) u0 ≈ a_h(t)`. This retains the EE's initial overall inclination relative
to the hinge while allowing only spin around the hinge axis. No predefined EE
axis needs to be parallel to the hinge. The numerical band reuses the solver's
`alignment_tolerance_rad`; observed inclination drift outside that band fails.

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
the whole panel as one collider. The adapter builds one convex hull per mesh
collider: decompose the surrounding collision pieces so they preserve the cavity.

`secondary_ee` now uses the existing **PoseTarget `name / pose / trans`** directly,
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
select the angular lookahead: `min(alignment_tolerance_rad, v_tan * dt / r, remaining angle)`.
Here `v_tan` is the reference-speed upper bound from the tangential point Jacobian
and movable joint rate bounds. Held joints contribute no speed; both URDF limits
and solver joint motion preferences bound the rates. This chooses a reference
advance; QP constraints still determine actual feasible velocity. Under the angular
precision cap, smaller doors receive proportionally smaller linear advances.
Reject a radius unresolved at model position precision or no modeled tangential
motion capability.

EE-to-panel-reference position error reuses `alignment_tolerance_m`. Solver model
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
contact-force controller. Model position alignment precision rejects subsequent
EE/panel position drift. `contact.geometry` rejects compounds. The primary grasp
retains its initial hinge-relative inclination with free spin around the hinge;
both hands share whole-body velocities and hard constraints.
The secondary objective is weighted, not a strict priority. Moving geometry and
velocity are reread from each revalidated state, without authored angle gates,
waits or staging waypoints. Step-budget or Mission timeout exhaustion is failure.

## Installation and control contract

Install the standalone repository and Mission's optional `wholebody` extra in
the Python 3.12 `isaac6` environment. Other Mission backends do not import native
QP dependencies. A profile declares:

```yaml
door_qp:
  backend: wholebody_qp
  role: wholebody
  config:
    urdf_path: robot.urdf
    tool_frame: right_gripper_center
    reference_link: mobile_base_link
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

Primitive geometry and per-collider mesh hulls are supported. Unsupported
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
execution. `held_joint_targets` retains calibrated gripper closing setpoints
under contact; these must name `held_joints` and lie inside scalar URDF limits.
Without an explicit target, a held joint keeps its initial measured position.
These settings preserve an existing position-drive preload; they do not estimate
contact force or replace physical grasp acquisition.
