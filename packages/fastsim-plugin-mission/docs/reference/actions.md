# Minimal Action configuration

[English](actions.md) | [简体中文](actions.zh-CN.md)

Standard Actions specify `robot`, `solver_profile` and invocation goals. Compilation
forwards them into `ActionConfig.motion_list`. Existing Motion
execution owns capture, planning, control, cancellation and completion. The
Action compiler has no simulator or control access and implements no solver.

## Standard actions

| type | Required parameters | Motion expansion |
| --- | --- | --- |
| `move` | `ee` + `pose`, or `targets` | `PoseMotion(move)` or `MultiPoseMotion(move)` |
| `navigate` | `position: [x, y]` / `goalset` | `NavigationMotion(navigate)` |
| `move_to_joint_state` | `joints` / `goalset` | `JointMotion(move)` |
| `retreat` | `directions`, `distance` | `PoseMotion(retreat)` |
| `pick` | `pose` | `PoseMotion(grasp)` → `JointMotion(close)` |
| `place` | `pose` | `PoseMotion(place, end)` → `JointMotion(open)` |
| `pick_and_place` | `pick_pose, place_pose` | pick → `PoseMotion(place, both)` → `JointMotion(open)` |
| `revolute` | `joint, angle` | `RevoluteDoorMotion(revolute)` |
| `insert` | `pose` | `PoseMotion(insert)` |
| `click` | `pose` | `JointMotion(prepare)` → `PoseMotion(approach)` → `PoseMotion(press)` → `PoseMotion(retreat)` |
| `grasp` | `joints` | `JointMotion(close)` |
| `release` | `joints` | `JointMotion(open)` |
| `custom` | `motions` | Execute the authored Motion list in order |

Pick ends after closing, without lift. Place has neither pre_place nor a retreat
after opening. Subsequent Motions own their departure contacts and path planning.
Physical attachments and planning payload changes remain explicit Motion kinds;
closing the gripper does not create a fixed attachment.

`safe_release`, `pull`, `push`, `pour` and `twist` are deferred.
`acquire`, `restore_joint_state`, `fill`, `pull_revolute`, `push_revolute`,
`pull_and_push_revolute` are not standard Blueprint Actions.
Attachment operations belong in custom Motion lists. These types and extra
standard fields such as `motions`, `special` and `lift_distance` are rejected.

## Simultaneous end-effector targets

`move` accepts `targets: {tool_frame: PoseTarget, ...}` for at least two tools of
one robot. See [the dual-EE Blueprint](../../examples/blueprint/dual-ee-move.yaml).
Embed it under `scenario.behavior.task` in an existing Run and execute that Run
through `fastsim run`. The example supplies goals only; it does not contain robot
assets or certify scene feasibility. Declare both tool frames on the robot and
make both arms available in the selected cuRobo motion profile.

Each value uses the same `name`, `pose` and `trans` structure as the
single-tool `pose`. Every tool must resolve to exactly one frozen candidate.
Use `trans: []` when no additional transform is needed.
Inline and admitted external pose sources, world/robot/EE/object/object-link
frames, constant transforms and captured attachment lookups are supported by the
live Mission path. Candidate alternatives and sampled transforms are rejected;
no implicit pairing or Cartesian product is performed. Each EE-relative target
uses its own captured tool frame. Quaternion order remains `[w, x, y, z]`.

All targets come from one coherent planning capture and enter one simultaneous
`EndEffectorGoal`. One collision-aware cuRobo solve produces one complete joint
trajectory, with the existing stale-capture revalidation, sealed submission and
cancellation lifecycle. The Motion succeeds only after controller convergence
and a single committed postprocess capture verifies every requested tool against
its frozen world goal. Position distance uses `postprocess.position_tolerance_m`;
quaternion angular distance uses `postprocess.position_tolerance_rad`. The
same-state shortcut also verifies every tool. The read-only Action graph
evaluator checks all tools in one snapshot and reports their errors separately.

`targets` is mutually exclusive with `ee`, `pose`, `hold_axis`, boundary-contact
options and withdrawal. It is available only on standard `move`, or as a custom
Motion with `kind: multi_pose`, `robot`, `solver_profile` and `targets`. Unknown
tool names and solvers without simultaneous multi-EE planning are rejected before
control. The live path currently requires cuRobo; it does not fall back to separate
single-arm plans. Existing single-tool Actions are unchanged.

This constrains endpoint poses; it does not enforce a fixed relative transform
between the hands throughout the path or add force control. Independent held
payloads use explicit [planning payload registrations](planning-payloads.md), including
the stationary hand during single-arm planning. Joint locks constrain joint
coordinates, so moving a shared base or torso can still move a tool in world space.

The retained synchronous Task ports support this Motion only for admitted,
single-candidate world-frame targets without `trans`, through
`MultiEEPoseSolverPort.solve_multi_ee_pose`. Dynamic targets require the installed
Mission capture path. The older asynchronous Task runtime and automatic atomic
metric decomposition reject this Motion explicitly; use native Mission execution
and the Action graph evaluator or explicitly authored atomic metrics.

## Boundary contact defaults

`place` sets `allow_boundary_collision: end` on its PoseMotion. `pick_and_place`
reuses the same pick and place Motion recipes, changing only the place Motion to
`both`. It has exactly four Motions: grasp, close, place, open. It adds no lift,
pre-place, or retreat. Its two PoseTargets may use independent candidate names.
There is no implicit policy propagation along Blueprint edges.

A custom PoseMotion or JointMotion may set `allow_boundary_collision` to `none`
(default), `start`, `end`, or `both`. The value is frozen at admission and cannot
be changed through runtime parameter bindings. Non-default values require a cuRobo
solver profile and the native per-call boundary contact API; unsupported backends
are rejected. Joint and retreat Actions can also forward supported Motion planning constraints.
Joint GoalSet contact scope and the `none/start` restriction are documented in [GoalSets](goalsets.md).

The solver captures selected sphere/static-cuboid contacts from the endpoint states.
The current native contract supports one cuboid per endpoint and one planning
problem, with at most 2 mm model overlap and a 5 mm release/approach clearance.
`both` requires departure and a later final approach, including when both endpoints
use the same support. Other world pairs, mesh obstacles, self collisions, and joint
limits retain their checks. Contact with mesh supports is not relaxed by this API.
No detected box contact leaves ordinary checks in place; deep or ambiguous box
contacts are rejected. CUDA graphs remain enabled and are recaptured when a contact
request changes the collision program; PRM is not used for contact queries.

`stationary_contact_links` may combine with `allow_boundary_collision: start`
when the installed cuRobo supports mixed holding and departure contacts. Captured
holding spheres are excluded from departure capture: they must remain fixed,
while disjoint departure spheres must separate without deepening contact. The
combined query retains the eight-support limit, 2 mm initial-overlap admission,
5 mm departure clearance and checks for all other pairs. `end`, `both` and
withdrawal combinations remain rejected. This models planning contacts only;
it neither attaches a hand nor proves a physical grasp.

The payload must already be represented correctly in the collision model. These
options do not attach an object, disable an entire world obstacle, or establish
physical grasp stability. See [the example](../../examples/blueprint/minimal-pick-and-place.yaml).

## Robot and solver selection

There is no `task.actors`, node `actor`, or Motion `arm`. Every standard Action
specifies `robot`; a custom Action can provide `robot` and `solver_profile` defaults
or put them directly on its Motions. One Action targets one robot. Node IDs supply
execution names. A PoseMotion requires `ee`; QP targets also name their EE frames.
Gripper actions specify actual joint targets. Pick/place/click take `gripper.open`
and/or `gripper.close` maps for the operations they use; no control group is authored.

```yaml
schema: mission-blueprint/3
name: minimal-example
entry: close
close:
  kind: action
  action:
    type: grasp
    robot: robot_a
    joints: {finger_joint: 0.0}
  next:
    success: [open]
open:
  kind: action
  action:
    type: release
    robot: robot_a
    joints: {finger_joint: 0.04}
```

`plugins.mission.config.robots` declares one complete model per robot. A selected
solver owns backend construction; its `motion` block supplies captured joint locks
and numerical limits. It cannot change the model, choose an arm, or choose an EE.
The adapter derives an authorized control target from the unlocked coordinates.
See [configuration](configuration.md) and [fixed models](../interfaces/fixed-model.md).

Navigation positions are world meters; optional `yaw` uses radians and defaults
to zero. `goalset` supplies world poses or a bounded station region.
`move_to_joint_state` accepts common `joints` and/or a `goalset`; `retreat` expands
allowed directions and a distance range into end-effector candidates. One native
planning call selects the first feasible result. Neither Action nor Motion adds
post-execution task evaluation. See [GoalSets](goalsets.md) for fields, coordinate
conversion, constraints and examples. Insert supplies a
PoseMotion target without adding force control or straight-line insertion
guarantees. Such process constraints belong to Motion/solver capabilities.

## Navigation entry recovery

Profiled `navigate` Actions and navigation Motions accept optional `entry_recovery`.
It is attempted only when the navigation solver reports `no_path`, before any
navigation control is submitted. Declare exactly the robot's three embedded base
axes in `free_joints` and keep `unspecified_joints: hold_current`.

```yaml
entry_recovery:
  solver_profile: curobo
  offsets: [[-0.3, 0.0], [0.0, 0.4]]
  timeout_s: 180.0
```

The recovery profile must support collision-aware joint withdrawal for the same
robot and is checked during preparation even if recovery is never needed.
Offsets are ordered XY translations in the captured base frame, rotated by its
world yaw without normalizing the joint's winding. Supply 1–16 distinct offsets,
each with a nonzero length at most 1 m. The total recovery timeout defaults to
60 s and must be positive and at most 300 s.

For each candidate, Mission plans and independently collision-checks a navigation
path from the proposed entry, retaining the captured world and payload footprint.
cuRobo then plans and executes the base withdrawal with other joints held. Only
`no_path` or an unexecuted, cleanly closed infeasible withdrawal permits another
candidate. Control failures, missing completion evidence, timeouts, cancellation,
and cleanup failures terminate recovery. After measured withdrawal completion,
Mission commits the measured positions, recaptures the scene and replans ordinary
navigation once with recovery disabled. The speculative path is never executed.
Logical payload ownership remains fenced throughout. Exhaustion is an explicit
failure. Recovery does not change collision tolerances or enable reverse driving.

## Joint transition routes

`move_to_joint_state` and custom joint Motions accept an optional `transition`.
This is a capture-local two-leg bridge for withdrawing, changing posture, or
reaching a declared navigation-entry posture. Existing Actions are unchanged
when this field is absent. It requires the live Mission cuRobo path.

```yaml
type: move_to_joint_state
robot: g2
solver_profile: curobo
joints:
  joint_mobile_forward: -0.22
  joint_mobile_side: 0.0
  joint_mobile_yaw: 0.0
transition:
  via:
    - {joint_mobile_forward: -0.10}
    - {joint_mobile_forward: -0.15}
  try_direct: false
  timeout_s: 30.0
```

These are physical joint coordinates, not world poses or relative displacements.
The example assumes the base starts at zero; choose targets for the actual task.
`via` contains 1–16 **alternatives**, not consecutive waypoints. Each nonempty
joint map overlays the captured physical state; unspecified coordinates retain
that state in the intermediate target. No wrap to principal yaw is performed.
An intermediate may target only axes already targeted or freed by the Motion;
configured locks and `hold_current` remain binding. The intermediate leg targets
all otherwise free coordinates to their captured values unless explicitly listed.
The departure leg restores the final Motion's original goalset/free/hold policy.

`try_direct` defaults to `true`: try the original request before the alternatives.
For each alternative, both `capture → intermediate` and `intermediate → final`
must succeed before any command is submitted. A dead-end intermediate is discarded.
Final `goalset` remains supported. `timeout_s` defaults to 30 and must be in
`(0, 300]`; it covers all candidate solves within one capture. Each native call
receives the remaining budget capped by the solver's per-call timeout. A late
native result is discarded; this does not promise preempting an unresponsive GPU.
Timeout is kept distinct from infeasibility. Backend errors and cancellation stop
the search immediately. No candidate result is reused across recaptures.

Both preview legs use the same captured collision world, payload, root, limits and model.
`allow_boundary_collision` supports only `none` or `start`; start permission applies
only to the first leg. `hold_axis` is explicitly unsupported because independently
anchoring it at each intermediate could change the intended world-axis constraint.
The planner does not use parallel calls into a mutable cuRobo instance. Native
batch motion planning does not yet carry this path's posture/contact semantics.

After both previews succeed, Mission executes only the approach. Its command grid
can be slowed without changing positions to satisfy the profile's finite-difference
velocity, acceleration and jerk bounds and command-rate limit. After controller
completion, Mission takes a new real capture and replans the departure with no
start-contact allowance. The preview is never spliced into control or repaired by
editing its first point. Each stage keeps normal alignment, physical joint checks,
payload witness, fresh revalidation and a distinct one-shot sealed submission.
The payload fence spans both stages, and submission IDs are disjoint across stages.

A stale capture replans only the current unexecuted stage. If departure fails after
the approach executed, Mission stops at that intermediate and reports failure;
it does not roll back, replay the approach, or repeat previous pick/release effects.
The Motion completes only after the departure completes. The existing end-to-end
`motion_timeout_s` wraps both stages, and the Blueprint timeout bounds the overall
task. The smaller transition preview budget is renewed on recapture and does not
replace the end-to-end deadline. Cancellation drains native work before cleanup.

`mission.transition.planned` records the capture attempt, status, selected `via`
index (null for direct), per-leg outcomes and elapsed time. This is planning
evidence, **not execution success**. Use normal motion completion events for that.
`mission.transition.approach.completed` identifies the intermediate handoff;
the final postprocess includes `transition_handoff: controller_done_then_recapture`
and the approach's capture/submission evidence.

Place a withdrawal Motion after the successful pick/attachment and before navigation;
place an empty withdrawal after release. This feature does not insert those effects,
automatically synthesize useful intermediate poses, certify the next navigation
route, or implement rolling planning during execution. Navigation still rebuilds
and validates its complete robot-plus-payload footprint from actual post-transition
state. An initial collision needs a valid 3D exit path; a smaller footprint or a
successful point-robot search cannot authorize that exit.

## Shared pose expressions

Move, pick, place, insert and click use the existing `PoseTarget`: `name`, root
`pose` and `trans`, with optional `world_offset_m`. Frames, candidates, external
sources and transform ordering retain their contract. Quaternions use WXYZ and lengths use meters. Actions do
not also accept object or grasp_pose parameters.

```yaml
kind: action
action:
  type: pick
  robot: robot_a
  solver_profile: arm_solver
  ee: tool
  gripper: {close: {finger_joint: 0.0}}
  pose:
    name: world_to_ee
    pose:
      source: inline
      frame: object
      object: cup
      data:
        - name: grasp
          position: [0, 0, 0.08]
          quaternion: [1, 0, 0, 0]
    trans: []
```

`world_offset_m` is an optional three-number translation in world meters. Its
default is `[0, 0, 0]`; the encoder omits that default, preserving existing target
documents. Each value must be finite and numeric; booleans, other lengths and
unknown target fields are rejected. The translation is applied after the root
pose is resolved into world coordinates and before the existing `trans` chain:

```text
world_T_result = TranslateWorld(world_offset_m) * world_T_root * root_T_next * ...
```

Thus `[0, 0, 0.02]` moves the target exactly 2 cm along world +Z, including when
the live object is yawed or tilted. It does not rotate that displacement into the
object or tool frame. Constant and live object-to-tool relations retain their
existing order, rotation and candidate expansion. For example, a custom lift
Motion can reuse the captured object root and current grasp relationship:

```yaml
name: world_to_cup
world_offset_m: [0, 0, 0.02]
pose:
  source: inline
  frame: object
  object: cup
  data:
    - name: current_object
      position: [0, 0, 0]
      quaternion: [1, 0, 0, 0]
trans:
  - name: cup_to_ee
    from_object: cup
    to_link: ee
```

The target is resolved from the Motion's validated planning capture. This field
specifies a pose calculation only; solver choice, collision policy and gripper
sequencing remain explicit Motion configuration. For a nonzero `world_offset_m`,
Action graph evaluation requires the authoritative final world goal resolved by
that planning capture if the root frame is dynamic (`object`, `object_link`,
`robot` or `ee`) or the `trans` chain contains a dynamic `from_object` relation.
Without that authoritative goal, evaluation remains unknown. A read-only observed
snapshot cannot reconstruct the planning capture (`C0`) and must not freeze its
first observed pose as the goal. World-framed roots with only constant transforms
remain supported. A zero offset retains the existing evaluation behavior.

An object-framed pick writes its explicit target into PoseMotion's
`grasp_object`, consumed by the existing grasp collision policy. This field must
match the root pose object and is also available explicitly in custom Motions.
Execution selects this policy from the Motion, not from Action types or step names.
Target binding verifies that the object has unambiguous collision geometry; it
does not disable that geometry. The body and handle remain collision obstacles
during grasp planning. A colliding grasp target must fail rather than silently
removing the entire object to obtain a trajectory.

Place authors the desired object pose and the live object-to-tool relationship:

```yaml
kind: action
action:
  type: place
  robot: robot_a
  solver_profile: arm_solver
  ee: tool
  gripper: {open: {finger_joint: 0.04}}
  pose:
    name: world_to_cup
    pose:
      source: inline
      frame: world
      data:
        - name: destination
          position: [0.6, 0.2, 0.1]
          quaternion: [1, 0, 0, 0]
    trans:
      - name: cup_to_ee
        from_object: cup
        to_link: ee
```

Click fixes tool +Z as the pressing direction and offsets approach/retreat by
2 cm along the target's local -Z. Its three PoseMotions share one candidate name
and it finishes with the gripper closed. Different directions, distances or
opening sequences use custom Motions. Trajectory execution remains in Motion.

## Independent revolute action

The Action forwards a named EE and exact contact permission to QP:

```yaml
turn:
  kind: action
  action:
    type: revolute
    robot: g2
    solver_profile: door_qp
    ee: right_gripper_center
    joint: fridge/door_hinge
    angle: 1.2
    contact:
      geometry: handle_collision
      robot_frames: [right_finger_a, right_finger_b]
```

Joint references use `<object>/<authored_joint_name>`; angles are absolute radians.
The physical joint supplies the axis and RevoluteDoorMotion captures the initial
EE reference at execution. Interaction must already be established. This Action
does not grasp, release or create attachments. Secondary-hand targets remain
available through a custom RevoluteDoorMotion.

## Custom actions and parameter bindings

```yaml
kind: action
action:
  type: custom
  robot: robot_a
  motions:
    - name: first
      kind: joints
      joints: {elbow_joint: 0.2}
    - name: second
      kind: joints
      joints: {finger_joint: 0.04}
```

Lists contain 1–1024 existing Motions with unique, nonempty names; nested Actions
are rejected. Every item retains its Motion codec, capability admission and
execution checks. Only custom accepts existing `special.pose_bindings` to share
candidate selection across Motions. List order is execution order; different
control groups are not implicitly synchronized.

Scalar Blueprint bindings address core parameters directly, for example
`[pose, pose, data, 0, position, 0]`, `[joints, elbow_joint]` or `[angle]`.
Custom paths use `[motions, 0, ...]`. Identity, robot, solver, EE, frame, joint selectors and
contact permissions stay frozen. Rebinding recompiles the Action while retaining
admitted external sources. Robot and solver references enter the Blueprint digest and checkpoint identity.

Legacy named recipe slots are not converted at runtime. Generate a reviewable
file with the explicit offline tool:

```bash
conda run -n isaac6 python tools/migrate_actions.py old.yaml new.yaml
```

The tool flattens old actor declarations. Map historical EE aliases to native model
frames explicitly; the runtime does not interpret control-group names as EE names.
Simple move/joint recipes become goal parameters; other recipes retain their
Motion order in custom lists. The destination must not exist. Review the result
and rebuild Plans/checkpoints. The old Task V1 codec and recipe table serve
internal IR and offline migration; they are not the Blueprint Action authoring API.

## Motion-specific constraints

Declare each robot/backend once under `solvers`; its `motion` block supplies numeric
defaults. Action and solver-driven Motion bodies accept `constraints`:

```yaml
robot: g2
solver_profile: curobo
constraints:
  lock_joints: {except: [right_arm_joint, wrist_joint]}
  limits:
    velocity: {wrist_joint: 0.3}
```

`lock_joints` replaces the whole selection. `limits`
merges by quantity and joint; a scalar replaces all joints for that quantity.
Motion overrides take precedence over Action defaults. Unspecified settings keep
the solver defaults, including bounds for joints absent from a partial map. Limits
cannot exceed robot construction bounds. QP supports velocity bounds; navigation
also accepts `stationary_tolerance`.

Authored solver `motion.position_bounds` remain hard when a Motion overrides locks
or velocity/acceleration/jerk limits, including an empty `constraints` object.
Position bounds are selected by the solver profile; `constraints.position_bounds`
is not a supported per-Motion field.

Constraints are immutable after Blueprint admission and participate in resource
reservation. Generated gripper commands and attachment/fluid operations do not
inherit solver constraints. Each planning capture resolves fresh locks and limits;
model, EE inventory and backend identity remain unchanged. Motion completion does
not run a task evaluator.

## Action completion with withdrawal

An Action may declare `withdrawal` to make a collision-planned exit part of its
completion. The existing recipe runs once, then an optional explicit planning
payload update, then the withdrawal. Mission reports the Action complete only
when the withdrawal controller has finished and a fresh observation verifies its
joint endpoint. Failure or cancellation stops the Action; it does not replay the
already completed close/open or other effect.

```yaml
type: pick
robot: g2
solver_profile: curobo
ee: right_gripper_center
pose: # existing object-framed grasp target
  name: world_to_ee
  pose:
    source: inline
    frame: object
    object: cup
    data:
      - name: grasp
        position: [0, 0, 0.1]
        quaternion: [1, 0, 0, 0]
  trans: []
gripper:
  open: {finger_joint: 0.0}
  close: {finger_joint: -0.02}
withdrawal:
  type: retreat
  solver_profile: curobo
  ee: right_gripper_center
  payload: {operation: attach, object: cup}
  directions: [[0, 0, -1], [0, 1, -1]]
  distance: {minimum: 0.15, maximum: 0.25, count: 3}
```

Joint names, grasp transforms and directions above are illustrative, not a G2
calibration. `retreat` generates up to 256 alternative endpoints relative to the
**measured tool frame at withdrawal time**. The directions describe endpoint
rays; the executed route comes from collision-aware trajectory planning, not a
straight Cartesian interpolation. The whole solver robot, self collision and
registered payload participate. The planner selects a feasible endpoint; this is
not an optimum over every exit/next-entry pair.

Alternatively, `withdrawal.type: move_to_joint_state` accepts the usual joint
policy, goal set, numeric constraints and optional two-leg `transition`. This
supports a whole-body retreat/stow with explicit held and free joints. Its joint
targets and `transition.via` remain absolute physical coordinates. Both variants
require an explicit `solver_profile` resolving to cuRobo and a `payload` choice.
The suffix inherits the parent robot and cannot nest another withdrawal.

- For `pick`, use `payload: {operation: attach, object: <grasp object>}`. The object
  must match the object-framed grasp target.
- For `place` or `pick_and_place`, use `payload: {operation: detach, object: <held object>}`.
- Other recipes may explicitly use `payload: unchanged`, or the same attach/detach
  mapping. The relationship must already be correct when using `unchanged`.

These are planning relationships, not physical welds or proof of grasp/support
stability. Physical attachment changes remain explicit Motions in a custom Action.
An absent or inconsistent payload is rejected by the normal captured attachment
path. Released objects return to the obstacle world. Action-level constraints also
apply to the suffix; nested withdrawal constraints override matching defaults.

Withdrawal defaults to `allow_boundary_collision: none`. A joint withdrawal may
explicitly request `start` **only** with `contact_scope: attached_object`; its
`max_initial_penetration` bounds the existing native contact-separation constraint.
This permits separation of the captured load from its support, not arbitrary robot
collision. End/both exemptions, robot-scoped start exemptions, and all boundary
exemptions on pose withdrawals are refused. A pose withdrawal from an invalid
start therefore fails; use an explicitly scoped joint separation where applicable.
Unprofiled control, Lula, and command-only completion cannot execute a withdrawal.
Serialized pose/joint Motions retain `withdrawal: true` so admission and runtime
cannot lose these requirements.

Planning uses fresh geometry, alignment, payload witnesses and bounded solver
calls. It keeps the normal one-shot pre-submission revalidation and capture-stale
retry limit. No solution, timeout, stale evidence, missing capability or cancellation
cannot fall back to direct control. `mission.withdrawal.started` and
`mission.withdrawal.completed` expose the boundary, with completion published after
measured endpoint verification and before `mission.action.completed`.

The observed exit state becomes the next Motion's observed start. The next Motion
still performs its own fresh planning and collision checks (including the complete
navigation footprint). This feature does **not** automatically detect a danger
region, skip a configured withdrawal when unnecessary, certify the next navigation
from a predicted arm posture, or parallelize a shared mutable solver. Authors choose
exit candidates and scope; a successful exit alone does not prove that navigation
or the following manipulation is feasible. Collision assurance remains bounded by
the captured model, its configured geometry/filtering and native path validation;
it is not a guarantee against arbitrary new obstacles during execution.
