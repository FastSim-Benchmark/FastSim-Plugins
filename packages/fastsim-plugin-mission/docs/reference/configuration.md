# Canonical configuration version 1

The root fields are:

```yaml
format_version: 1
name: task_name
actions: []
policy:
  retry:
    max_attempts: 1
  snapshot:
    enabled: true
```

`format_version` is only the serialization format version. It does not select
runtime behavior or a simulator protocol version.

Each Action mapping must place `name` first and contains only:

```yaml
name: unique_action_id
type: pick
robot: robot_name
motions:
  pre_grasp: null
  grasp:
    kind: pose
    arm: left_arm
    solver_profile: default
    pose:
      source: inline
      frame: world
      data:
        - name: grasp_a
          position: [0.4, 0.0, 0.6]
          quaternion: [1.0, 0.0, 0.0, 0.0]
  close:
    kind: joints
    arm: left_arm
    joints: {finger_left: 0.0, finger_right: 0.0}
    attachment: {operation: attach, object: box}
  lift:
    kind: pose
    arm: left_arm
    solver_profile: default
    pose:
      source: inline
      frame: ee
      data:
        - name: lift
          position: [0.0, 0.0, 0.1]
          quaternion: [1.0, 0.0, 0.0, 0.0]
  orient: null
```

For `pick_and_place`, the Action may additionally contain its required typed
binding section: `special: {pose_bindings: [{motions: [grasp, place]}]}`.

Action names are unique within a Task. A Motion name is its unique `motions`
mapping key and must not be repeated as a `name` field in the Motion body.
Every fixed optional recipe slot must be present as either a Motion body or
`null`; required and numbered-series slots cannot be null. Mapping order is not
execution order: loading validates the ActionDefinition and compiles slots into
its fixed recipe order. The 21 allowed Action types and exact recipes are in
[action-support-matrix.md](action-support-matrix.md).

## Motions

Pose Motion body under `motions.move`:

```yaml
move:
  kind: pose
  arm: left_arm
  solver_profile: default
  pose:
    source: inline
    frame: world
    data:
      - name: target
        position: [0.4, 0.0, 0.6]
        quaternion: [1.0, 0.0, 0.0, 0.0]
```

Absolute arm joints under `motions.move`:

```yaml
move:
  kind: joints
  arm: left_arm
  solver_profile: default
  joints: {joint_1: 0.5}

```

Planar navigation under `motions.navigate`:

```yaml
navigate:
  kind: navigation
  solver_profile: default
  pose: {x: 1.0, y: 2.0, yaw: 1.57}

```

Absolute end-effector joint targets under `motions.open`; never sent to SolverPort:

```yaml
open:
  kind: joints
  arm: left_arm
  joints: {finger_left: 0.04, finger_right: 0.04}
  attachment: {operation: detach, object: box} # optional by DTO, recipe-controlled
```

Joint values are always absolute. Navigation always requires `yaw`; a solver
adapter receives it as `base_x`, `base_y`, and `base_yaw`. Motion bodies use
`kind`; `type` is reserved for the enclosing Action and is rejected inside a
Motion body. `solver_profile` is an optional non-empty adapter-routing key.
When omitted, the Engine submits the Motion directly without a trajectory.
If every Motion omits it, the Engine may be constructed with `solver=None`.

## Poses

Pose is valid only on `PoseMotion`:

```yaml
pose:
  source: inline            # inline | local | remote
  frame: object_link        # world | robot | object | object_link | ee
  data:
    - name: candidate_a
      position: [0.1, 0.2, 0.3]       # meters
      quaternion: [1.0, 0.0, 0.0, 0.0] # WXYZ
  object: cabinet           # required for object/object_link
  link: handle              # required for object_link
```

For `local`/`remote`, `data` is a path/HTTP(S) URL whose content is the same
`PoseEntry[]` array. Admission freezes it; it is never fetched again during a
run. World/robot/EE frames forbid object/link, object requires object only, and
object_link requires both.

## Removed legacy fields

Strict decoding rejects headers/actors/action IDs, Goal/Evaluator and
visualization configuration, EE conventions and grasp mapping, planner/physics
flags, wait/snapshot fields on Actions, random seeds, collision tuning,
gripper heuristics, `motion_list`, nested Motion `name`, and `extra_parameters`.
Use named explicit Motion slots or an offline compatibility materializer instead.
