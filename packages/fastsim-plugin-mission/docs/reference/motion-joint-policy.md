# Motion joint policy

[简体中文](motion-joint-policy.zh-CN.md)

## Configuration ownership

Robot construction bounds belong to `robots`; solver `motion` profiles declare
numeric defaults through `lock_joints` and `limits`. Tasks select a profile with
`solver_profile`. Action and Motion `constraints` may override these defaults for
the current call, without rebuilding the robot model. Motion overrides take
precedence over Action overrides. Limits must remain within the robot construction
bounds; acceleration and jerk overrides are not supported by WholeBodyQP.

Tasks express goals, samples and motion logic such as `free_joints` and
`unspecified_joints`. Declaring `free` cannot raise a resolved speed limit or remove
a resolved lock; explicitly freeing a locked joint is a conflict. Default holds
on unmentioned joints are per-motion semantics. The integration layer captures
and passes resolved holds and limits to UniSolver.
See [robot configuration](robot-configuration.md).

All joint-target, navigation and revolute-door Motions use the same
motion-start rule. Configured locks are captured at their actual SI positions;
they cannot be overridden by explicit goals or `free_joints`. This includes
frozen embedded-base coordinates: their captured position need not be zero.
Mimic relationships, physical closed loops, limits and collision constraints
remain model constraints and cannot be released by declaring a joint free.

| Declaration | Meaning |
| --- | --- |
| Configured lock | Hold the captured position throughout the motion |
| Explicit joint target | Move to the target |
| Explicit `free_joints` | No additional position hold or endpoint target |
| Unmentioned joint | Hold the captured position by default |

`unspecified_joints: hold_current` is the default. Explicitly setting it to `free`
releases unmentioned joints while preserving configured locks. A target, sampled
goalset target and free declaration must be disjoint. Conflicts and unknown names
are rejected. Free joints may remain stationary if the planner chooses that
solution. Values come from one capture and are not reset each control frame;
the next motion captures fresh values. Existing capture invalidation and
execution handoff checks remain active.

**PoseMotion is the explicit exception:** every unlocked joint in its planning
group is available for IK. It needs no `free_joints` declaration. Configuration
locks still use the captured state. Fluid and attachment operations have no
joint-planning variables and do not accept these policy fields.

```yaml
- name: shoulder-move
  kind: joints
  robot: g2
  solver_profile: right_arm
  joints: {shoulder: -0.8}
  free_joints: [wrist]
  unspecified_joints: hold_current
- name: base-move
  kind: navigation
  robot: g2
  solver_profile: navigation
  free_joints: [base_x, base_y, base_yaw]
  pose: {x: 1.0, y: 0.0, yaw: 0.0}
```

JointMotion uses one resolver for single targets and GoalSets. Partial cuRobo
joint goals use its native posture planner to hold omitted joints along the path.
Free joints are declared only at the Motion top level. See [GoalSets and explicit
Posture migration](goalsets.md). Overlapping declarations are rejected. Direct interpolation can
leave free coordinates at their captured value. Lula's Mission adapter continues
to support PoseMotion only; this policy does not add joint-trajectory capability.

For ordinary unprofiled joint commands, the measured first frame and source
snapshot remain unchanged. A future omitted `hold_current` coordinate that is
just outside the captured physical catalog bounds uses the existing captured-hold
roundoff budget to command the unchanged boundary. Larger excursions fail.
Explicit targets, including targets equal to the measurement, are never
clipped; free coordinates are never converted into holds. Every future endpoint
must satisfy the exact physical bounds. The same rule applies with and without
world capture. Pre-submission timing diagnostics retain the exact two-frame
command, joint roles, SI units, source identity and any corrections, including
when control fails. Physical release admission, explicit release holds and
continuous applied-reference transactions retain their separate exact segment
and ownership checks and do not use this ordinary omitted-hold projection.

During runtime `prepare`, Mission also checks every expanded joint Motion's
explicit absolute literals against the current public `scene.query` catalog,
including later stages and joints outside the selected solver coordinates.
Invalid literals fail before any control submission. This does not resolve
future captures, GoalSet samples, relative goals or IK, and is not a claim that
offline compilation or publication has checked the simulator's effective bounds.
Execution-time capture, planning and control revalidation remain required.

Navigation requires explicit freedom, normally all three base coordinates.
The SE(2) route generator is unchanged: the adapter validates captured holds on
the resulting sampled trajectory before submission and rejects routes that move
a held coordinate. It does not guarantee finding a route under a partial-axis
restriction. Door QP receives explicit captured position holds via
`WholeBodyProblem.held_positions`. A geometric handoff can release an implicit
motion hold for its explicit opening target, but cannot override a configured
lock. Effector opening joints are no longer required to be configured locks.

Standard `move_to_joint_state`, `navigate` and `revolute` Actions forward
`free_joints` and `unspecified_joints` to their generated Motion. Grasp/release
joint targets follow the default rule. Existing navigation and door documents
that relied on implicit freedom must be migrated explicitly; omitted fields do
not silently preserve the old behavior.

Action capability preflight checks all named targets, free joints and sampled/candidate
joints against the admitted control group. It does not require a fixed target for
every group joint: omitted coordinates are resolved from the execution capture
under the shared hold/free policy. Unknown names still fail before execution.

## Bounded command completion

### Measured locked-joint position tolerance

cuRobo numeric `motion` profiles may declare `held_position_tolerances`, a sparse
map from locked joint names to finite nonnegative SI distances (metres or radians).
The default is zero. This admits a captured locked position slightly outside its
construction interval only within the configured observation tolerance. The
planner holds the actual captured value and uses its actual collision geometry;
it does not clamp the measurement or widen the range of any movable coordinate.
Explicit per-call `position_bounds` remain hard, even for held coordinates.
Each subsequent motion restores construction bounds before applying fresh holds.

This is not a target tolerance, physical limit change or control-admission bypass.
Unknown/unlocked joint keys, nonfinite/negative tolerances and unsupported backends
are rejected. Motion overrides that unlock a joint with a configured tolerance are
also rejected; use a separate profile without that tolerance for movable joints.
For example, `held_position_tolerances: {finger_slide: 0.00005}` permits at most
50 micrometres of measured overshoot for that configured locked slider.

Unprofiled joint motions default to `completion: controller_done`. Explicit
`completion: all_frames_applied` ends after the velocity-limited command timeline
has been applied, without requiring the authored joints to reach their targets.
It requires `world_capture.enabled: true`; fresh observed positions are retained
and uncommanded joint holds remain checked. Control rejection, cancellation,
stale generations and other execution errors are still failures. The default
motion duration and timeout remain bounded by Mission configuration.

For command-only simulated grasping, set `gripper.close_completion:
all_frames_applied` on a `pick` action. This affects only closing; the approach,
opening, navigation and placement retain their existing checks. A following
attachment action may simulate grasping after closure. No contact is verified;
events report `verification_mode: command_frames_applied` and
`contact_verified: false`. This mode is not evidence of physical grasp success.

Actions ending in this explicit mode also skip the optional post-action scene-settling gate, so the next attachment can run immediately. Startup settling and other action boundaries remain unchanged.
