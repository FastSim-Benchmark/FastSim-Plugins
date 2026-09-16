# Per-motion axis hold

[简体中文](axis-hold.zh-CN.md)

`PoseMotion` and `JointMotion` accept the same optional `hold_axis` parameter.
The declaration uses the existing pose frames: `world`, `robot`, `object`,
`object_link`, and `ee`. Supply a nonzero direction vector in that frame;
Mission normalizes it. `object` and `link` follow the same rules as pose operands.

```yaml
carry:
  kind: joints
  robot: g2
  solver_profile: left_curobo
  joints: {joint_1: 0.5}
  hold_axis:
    ee: tool
    frame: object
    object: cup
    axis: [0, 0, 1]
    tolerance_rad: 0.01
```

The same `hold_axis` block can be placed beside `target` in a `kind: pose`
motion. To preserve the EE's own local Z direction, use
`hold_axis: {ee: tool, frame: ee, axis: [0, 0, 1]}`. Neither declaration constrains XYZ
translation or rotation around the held direction. Other constraints and the
motion endpoint still apply: a pose target retains its orientation, and a joint
target retains its specified joint values. An incompatible endpoint is infeasible.

Mission resolves the reference frame and EE from the same planning capture,
converts the reference axis to EE coordinates, and freezes that vector for the
call. cuRobo preserves its starting direction throughout the optimized trajectory
and checks it again on the interpolated trajectory. It is independent of the
goal quaternion and does not follow a moving reference frame during execution.
Parameters are cleared after each planning call, including failures.

For an upright, rigidly held cup, selecting the cup's local Z preserves cup-up
regardless of the EE's initial orientation. This assumes the cup's declared Z
is its opening axis and the grasp transform stays fixed. A tilted starting cup
stays at its initial tilt; this parameter does not level it. `tolerance_rad`
defaults to `0.01` radians (about 0.57 degrees) and must be between zero and pi.
These are sampled kinematic constraints, not a continuous-time or physical
liquid-retention guarantee.

The parameter requires a cuRobo solver profile and the cuRobo v2 per-motion
`AxisHold` API. Unsupported backends reject it. It adds an independent axis
cost and feasibility check; it does not replace collision checking. Native
`StartContact`, `GoalContact`, and `NormalLanding` policies can coexist with it.
Their explicit collision pairs and tolerances retain their existing semantics.

At the UniSolver boundary, both `PosePlanRequest` and `JointPlanRequest` accept
`hold_axis=ToolAxisHold(ee="tool", axis=(...), tolerance_rad=...)`, with the axis already
expressed in the controlled EE. Direct cuRobo callers pass a tool-name mapping:

```python
from curobo.types import AxisHold

hold = {"panda_hand": AxisHold(axis=(0, 0, 1), tolerance_rad=0.01)}
result = planner.plan_pose(goal, start, hold_axis=hold)
result = planner.plan_cspace(joint_goal, start, hold_axis=hold)
```
