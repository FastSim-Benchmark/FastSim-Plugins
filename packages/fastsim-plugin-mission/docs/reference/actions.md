# Minimal Action configuration

[English](actions.md) | [简体中文](actions.zh-CN.md)

Standard Actions specify `robot`, `solver_profile` and invocation goals. Compilation
forwards them into `ActionConfig.motion_list`. Existing Motion
execution owns capture, planning, control, cancellation and completion. The
Action compiler has no simulator or control access and implements no solver.

## Standard actions

| type | Required parameters | Motion expansion |
| --- | --- | --- |
| `move` | `pose` | `PoseMotion(move)` |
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

## Shared pose expressions

Move, pick, place, insert and click use the existing `PoseTarget`: `name`, root
`pose` and `trans`. Frames, candidates, external sources and transform ordering
retain their contract. Quaternions use WXYZ and lengths use meters. Actions do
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

Constraints are immutable after Blueprint admission and participate in resource
reservation. Generated gripper commands and attachment/fluid operations do not
inherit solver constraints. Each planning capture resolves fresh locks and limits;
model, EE inventory and backend identity remain unchanged. Motion completion does
not run a task evaluator.
