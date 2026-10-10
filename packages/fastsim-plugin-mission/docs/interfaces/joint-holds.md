# Physical joint holds

[简体中文](joint-holds.zh-CN.md)

`JointHoldLayout` and `ArmJointHoldLayoutProvider` are exported by
`fastsim_plugin_mission.task.unisolver.arm`. The layout separates active planning
coordinates, physical held joints, and held joints retained by the numerical
model. The modeled set must be a subset of the physical set; active and held
sets must be disjoint. `project(positions)` requires complete, unique, finite SI
positions and returns a name-sorted model projection. Missing physical evidence
is rejected even when that joint has been pruned from the numerical tree.

```python
from fastsim_plugin_mission.task.unisolver.arm import JointHoldLayout

layout = JointHoldLayout(
    active_joint_names=("shoulder",),
    held_joint_names=("slider", "follower"),
    modeled_hold_names=("follower",),
)
modeled = layout.project((("slider", -0.019), ("follower", 0.4)))
assert modeled == (("follower", 0.4),)
```

The existing `locked_joint_positions` / `apply_locked_joint_positions` protocol
now carries complete physical hold evidence. cuRobo projects it internally,
keeps its numerical locks and model descriptors separate, and invalidates its
planning context when physical holds change, including changes to pruned joints.
Failed native updates do not publish new physical evidence. Lula publishes the
same layout with identical physical and modeled hold sets.

The robot/profile compiler preserves declared independent holds in the generated
cuRobo `physical_hold_positions` field before pruning native locks. This field is
compiler-owned for three-layer assets; task authors continue to use profile
`lock_joints`. No robot names, joint counts, drive ratios, or gripper types are
hard-coded. Profile activation resets physical evidence and the next planning
capture binds current values. Mission captures positions, velocities and units
from one planning lease, checks closed-loop coverage, and rechecks hold drift at
execution handoff. Physical drives and constraints are unchanged.

## Captured hold boundary roundoff

Mission's Lula and cuRobo adapters derive a numerical copy of captured holds.
A non-carrier held coordinate just outside its captured physical position bound
can be projected onto that bound when the difference is no greater than
`min(1e-6, 4 * 2**-23 * max(1, abs(bound)))` in the joint's SI unit. This is
the existing float32 unit-scale constant-coordinate roundoff budget, capped at
`1e-6`; it is not a ULP count at the observed value. Larger violations, invalid
units, non-finite values and incompatible native construction limits are rejected.
Active coordinates, carrier coordinates and authored goals are not clipped.

The original capture, observed velocities and physical state remain unchanged.
The hold configuration, numerical start and FK request use the same derived
values. Roundoff evidence binds the capture identity, original and numerical
state digests, original and corrected coordinates, signed differences and budgets.
For cuRobo, the derived alignment view composes with planar rebasing; original
simulation facts remain available, and measured link poses are still checked
against numerical FK using the existing fixed thresholds. Collision checks and
physical command limits remain active. This adaptation does not demonstrate
that an uncommanded held joint has physically returned inside its limit.

This supports staged grasping: settle the gripper, capture and plan the arm,
operate the gripper, then capture again before the next arm motion. Mimic
kinematics remain the backend's responsibility. Independently commanding a
closed-loop coordinate with a tree-only solver remains rejected. Reduced models
must still provide valid collision geometry or an appropriate conservative
representation; this interface does not certify that geometry. Soft deformation
and simultaneous arm/gripper motion need their own supported models.
