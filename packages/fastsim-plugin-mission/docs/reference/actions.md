# Minimal Action configuration

[English](actions.md) | [简体中文](actions.zh-CN.md)

Standard Actions accept only invocation goals. Compilation combines them with
task-owned actor bindings into `ActionConfig.motion_list`. Existing Motion
execution owns capture, planning, control, cancellation and completion. The
Action compiler has no simulator or control access and implements no solver.

## Standard actions

| type | Required parameters | Motion expansion |
| --- | --- | --- |
| `move` | `pose` | `PoseMotion(move)` |
| `navigate` | `position: [x, y]` | `NavigationMotion(navigate)` |
| `move_to_joint_state` | `joints` | `JointMotion(move)` |
| `pick` | `pose` | `PoseMotion(grasp)` → `JointMotion(close)` |
| `place` | `pose` | `PoseMotion(place, end)` → `JointMotion(open)` |
| `pick_and_place` | `pick_pose, place_pose` | pick → `PoseMotion(place, both)` → `JointMotion(open)` |
| `revolute` | `joint, angle` | `RevoluteDoorMotion(revolute)` |
| `insert` | `pose` | `PoseMotion(insert)` |
| `click` | `pose` | `JointMotion(prepare)` → `PoseMotion(approach)` → `PoseMotion(press)` → `PoseMotion(retreat)` |
| `grasp` | none | `JointMotion(close)` |
| `release` | none | `JointMotion(open)` |
| `custom` | `motions` | Execute the authored Motion list in order |

Pick ends after closing, without lift. Place has neither pre_place nor a retreat
after opening. Subsequent Motions own their departure contacts and path planning.
Physical attachments and planning payload changes remain explicit Motion kinds;
closing the gripper does not create a fixed attachment.

`retreat`, `safe_release`, `pull`, `push`, `pour` and `twist` are deferred.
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
are rejected. Standard Action bodies still accept only their core goal fields.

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

## Task actor bindings

Declare robots, control groups, solvers and gripper joint presets once in
`task.actors`. A sole actor is selected automatically; otherwise select `actor`
on the Action node. The node ID supplies the execution name; the Action body
does not repeat `name` or `robot`.

```yaml
schema: mission-blueprint/3
name: minimal-example
entry: close
actors:
  left:
    robot: robot_a
    arm: left_arm
    solver_profile: left_solver
    gripper:
      arm: left_gripper
      open: {finger_joint: 0.04}
      close: {finger_joint: 0.0}
    navigation:
      solver_profile: navigation_solver
close:
  kind: action
  action:
    type: grasp
  next:
    success: [open]
open:
  kind: action
  action:
    type: release
```

Declare only used bindings. Gripper open/close presets must come from the robot
configuration and name the same joints. Missing presets are rejected; joint
limits never imply opening direction. Arm and gripper groups can differ.
Omitting an arm solver profile preserves the Motion's existing direct-execution
semantics and capability checks.

Navigation positions are world meters. The standard recipe fixes world yaw to
zero; use a custom NavigationMotion for an explicit heading. Insert supplies a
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

Place authors the desired object pose and the live object-to-tool relationship:

```yaml
kind: action
action:
  type: place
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

Reuse whole-body group, solver and exact contact permissions in the actor:

```yaml
actors:
  right:
    robot: g2
    revolute:
      arm: whole_body
      solver_profile: door_qp
      contacts:
        fridge/door_hinge:
          geometry: handle_collision
          robot_frames: [right_finger_a, right_finger_b]
turn:
  kind: action
  action:
    type: revolute
    joint: fridge/door_hinge
    angle: 1.2
```

Joint references use `<object>/<authored_joint_name>`; angles are absolute radians.
The physical joint supplies the axis and RevoluteDoorMotion captures the initial
EE reference at execution. Interaction must already be established. This Action
does not grasp, release or create attachments. Secondary-hand targets remain
available through a custom RevoluteDoorMotion.

## Custom actions and parameter bindings

```yaml
kind: action
actor: left
action:
  type: custom
  motions:
    - name: first
      kind: joints
      arm: left_arm
      joints: {elbow_joint: 0.2}
    - name: second
      kind: joints
      arm: left_gripper
      joints: {finger_joint: 0.04}
```

Lists contain 1–1024 existing Motions with unique, nonempty names; nested Actions
are rejected. Every item retains its Motion codec, capability admission and
execution checks. Only custom accepts existing `special.pose_bindings` to share
candidate selection across Motions. List order is execution order; different
control groups are not implicitly synchronized.

Scalar Blueprint bindings address core parameters directly, for example
`[pose, pose, data, 0, position, 0]`, `[joints, elbow_joint]` or `[angle]`.
Custom paths use `[motions, 0, ...]`. Identity, frame, actor, joint selectors and
contact permissions stay frozen. Rebinding recompiles the Action while retaining
admitted external sources. Actor declarations enter the Blueprint digest and
checkpoint identity.

Legacy named recipe slots are not converted at runtime. Generate a reviewable
file with the explicit offline tool:

```bash
conda run -n isaac6 python tools/migrate_actions.py old.yaml new.yaml
```

Simple move/joint recipes become goal parameters; other recipes retain their
Motion order in custom lists. The destination must not exist. Review the result
and rebuild Plans/checkpoints. The old Task V1 codec and recipe table serve
internal IR and offline migration; they are not the Blueprint Action authoring API.
