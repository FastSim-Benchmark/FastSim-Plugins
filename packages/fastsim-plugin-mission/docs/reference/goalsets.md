# Joint and navigation GoalSets

[简体中文](goalsets.zh-CN.md)

Actions describe bounded acceptable goals and compile to existing JointMotion,
PoseMotion or NavigationMotion values. Each Motion submits its candidates together
in one native planning problem and uses the first feasible result. It does not
rank completed plans, try separate Motions, predict the next Action's success or
run task evaluation after execution. Existing planning, controller completion,
collision checks and error semantics remain in force.

## JointMotion

Use `kind: joints` in a custom Motion, or the standard Action below, specifying
`robot` and `solver_profile` directly. GoalSets require the live captured cuRobo planning path
and its existing `MotionPlanner.plan_posture` API; unsupported planners reject them.
That native function name does not introduce a separate Mission Motion type.

```yaml
type: move_to_joint_state
robot: g2
solver_profile: motion_solver
joints: {shoulder_joint: -1.0}
free_joints: [wrist_joint]
tolerance: 0.005
goalset:
  samples:
    base_x: {minimum: -0.2, maximum: 0.2, count: 9, reference: current}
    base_y: {minimum: -0.2, maximum: 0.2, count: 9, reference: current}
hold_axis:
  ee: right_gripper_center
  frame: object
  object: mug
  axis: [0, 0, 1]
  tolerance_rad: 0.01
```

`joints` supplies common terminal targets. `goalset.candidates` can instead supply
explicit correlated partial targets, for example `[{a: 1, b: 2}, {a: 3, b: 4}]`.
All candidates must name the same nonempty joint set. Candidate joints, sampled
joints, common targets and explicit free joints must be disjoint and available in
the admitted control group. Omit `joints` when the GoalSet supplies all targets.

Each sample is an inclusive uniform grid. `reference: current` adds offsets to the
same motion-start physical joint capture; `absolute` supplies physical joint values.
A one-point grid requires equal bounds. Explicit candidates, grids and optional
base candidates form a Cartesian product of at most 256 complete joint goals.
Correlated triples remain intact; coordinates from different candidates cannot be
mixed. This is bounded sampling, not continuous region completeness.

`free_joints` releases coordinates for planning. With the default
`unspecified_joints: hold_current`, omitted coordinates hold their captured values
throughout the trajectory, within `tolerance` (default `0.00001`, native SI units).
`unspecified_joints: free` releases omitted axes except configured locks. Configured
profile locks cannot be overridden by Action fields. `hold_axis` preserves the
captured direction; the mug must already be upright to preserve an upright mug.

### World base goals and joint coordinates

`goalset.base` uses the same world-space GoalSet schema as navigation:

```yaml
type: move_to_joint_state
robot: g2
solver_profile: motion_solver
joints: {shoulder_joint: -1.0}
free_joints: [wrist_joint]
goalset:
  base:
    region:
      center: {x: 0.65, y: 4.54, yaw: -1.5707963267948966}
      radius_m: 0.15
      position_samples: 5
      yaw_tolerance_rad: 0.1
      yaw_samples: 3
```

World base goals require the robot's admitted ordered physical `(x, y, yaw)` joint
triple, fully covered by the control group and solver. They cannot overlap authored
base-joint targets, sampling or free declarations. Conversion uses `PlanarMapping`:

1. Convert each complete world pose through the inverse spawn anchor to physical
   joint coordinates. Lift yaw to the branch nearest the captured physical yaw.
2. Convert each complete physical goal through the inverse captured base anchor to
   cuRobo's local planning coordinates. The captured world/root uses the same anchor.
3. Map the chosen trajectory back to physical joints; rotate derivatives without
   adding the position anchor.

A world XY value is not a base joint value. `reference` on joint samples selects
joint-value arithmetic, not another navigation frame. Both physical XY axes may
be targeted, free, or held together at any yaw. Different XY roles at oblique yaw
cannot be represented by the native diagonal joint mask and are rejected; exact
quarter turns swap axis roles. No constraint is silently applied along the wrong
physical axis.

### Departure contact constraints

Joint GoalSets accept `allow_boundary_collision: none` or `start`. Start contact
uses existing native departure constraints. `max_initial_penetration` (default
`0.002` metres) bounds initial sphere-proxy overlap. `contact_scope: attached_object`
limits capture to the current payload spheres and requires a live attachment;
`robot` is the default. Up to eight static cuboid or mesh supports are supported.
Captured gaps cannot decrease before release, the endpoint must clear supports,
and released contact cannot recur. Other collisions and physical limits remain
active. These are constraints inside planning, not task evaluation after Motion.

## Navigation GoalSet

```yaml
type: navigate
robot: g2
solver_profile: motion_solver
free_joints: [base_x, base_y, base_yaw]
goalset:
  region:
    center: {x: 0.65, y: 4.54, yaw: 3.141592653589793}
    radius_m: 0.15
    position_samples: 5
    yaw_tolerance_rad: 0.1
    yaw_samples: 3
```

The optional `yaw` defaults to zero for existing single-goal Actions. A GoalSet
contains exactly one of `poses: [{x, y, yaw}, ...]` or `region`. It is authoritative
when supplied. `position`/`yaw` (Motion `pose`) can be omitted: the first candidate
becomes the nominal diagnostic pose, without duplicated coordinates. An explicitly
authored nominal pose is diagnostic only.
All navigation coordinates are world metres/radians. No relative-navigation mode
or next-action IK check is introduced.

A region samples an XY disk and a heading interval. XY and yaw sample counts are
odd integers in 1..15; zero extent requires one sample and nonzero extent requires
more than one. Heading tolerance is in [0, pi]. Radius 0.15 with counts 5 and 3
produces 39 candidates. The nominal candidate comes first. All candidates respect
the distance and heading bounds; the planner can accept the first feasible one.

FastSim-Navigation's native `PlanRequest.goals` shares one map, deadline, work budget
and multi-source search frontier. Colliding/out-of-map candidates are excluded;
all invalid endpoints fail explicitly. A successful `goal_index` refers to the
original request order. Mission covers every candidate in the captured costmap,
validates selection, and uses the selected endpoint for execution and diagnostics.
Rebuild FastSim-Navigation from source before using GoalSets; older bindings are
rejected, with no serial single-goal fallback.

## Bounded retreat Action

```yaml
type: retreat
robot: g2
solver_profile: motion_solver
ee: tool
directions: [[0, 0, -1]]
distance: {minimum: 0.15, maximum: 0.25, count: 5}
```

`retreat` requires `robot`, `solver_profile` and `ee`. It normalizes the allowed tool-frame
rays and expands positive inclusive distances into at most 256 PoseMotion targets.
All targets use the same motion-start end-effector capture and retain that captured
orientation. The existing PoseMotion planner handles the complete candidate set.
Optional `hold_axis` and `allow_boundary_collision` are forwarded to PoseMotion.

Distance bounds describe TCP displacement from its captured start, not a measured
gap between arbitrary object surfaces. Robot/payload geometry, collision margins
and any departure contact constraints remain the solver profile's responsibility.
No post-execution clearance evaluator, extra retreat Motion or success loop is added.
The recipe does not promise a straight-line trajectory. Use a joint Action with
world base goals for whole-base repositioning.

## Explicit migration from `kind: posture`

Replace `kind: posture` with `kind: joints`, move `posture.samples` to
`goalset.samples`, and move `free_joints`, `tolerance`, `max_initial_penetration`
and `contact_scope` out of `posture` to the Motion (or standard joint Action).
Preserve old tolerance explicitly: Posture defaulted to `0.005`; JointMotion
uses `0.00001`. An old posture with no samples needs no `goalset`; it must still
supply a nonempty `joints` map. Remove the `posture` field. Old Motion kinds fail
with a migration message; no runtime compatibility conversion is provided.
Recompile Plans and checkpoints after changing the authored document.
