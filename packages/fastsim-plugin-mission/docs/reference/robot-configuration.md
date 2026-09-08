# Robot configuration assets

[English](robot-configuration.md) | [简体中文](robot-configuration.zh-CN.md)

Mission 0.1.18 accepts three inputs for each named solver selection:

```yaml
solvers:
  right:
    robot: svn://10.249.7.192/benchmark/trunk/data/robots/G2/configs/robot.yaml
    solver: svn://10.249.7.192/benchmark/trunk/data/robots/G2/configs/solvers/curobo.yaml
    profile: svn://10.249.7.192/benchmark/trunk/data/robots/G2/configs/profiles.yaml#mobile_manipulation_right
  button:
    robot: svn://10.249.7.192/benchmark/trunk/data/robots/G2/configs/robot.yaml
    solver: svn://10.249.7.192/benchmark/trunk/data/robots/G2/configs/solvers/lula.yaml#button
    profile: svn://10.249.7.192/benchmark/trunk/data/robots/G2/configs/profiles.yaml#right_arm_button
```

Motions select these names with `solver_profile: right` or `button`. Files and
inline objects use the same decoder. The Demo launcher resolves `demo://` and
authorized SVN URIs, snapshots all three YAML layers into the materialized Run,
and includes their content in the Run filename digest. Editing an asset cannot
change a compiled selection. Direct Python callers can use
`load_solver_assets()` and `compile_solver_assets()` from
`fastsim_plugin_mission.robot_configuration`; top-level local file references
must be absolute, while a robot file's URDF path may be relative to that file.
Other launchers own URI resolution and must snapshot files before compilation.
The decoder does not fetch assets or modify the URDF.

## Three owners

* `fastsim-robot/1`: `id`, `urdf`, `urdf_sha256`, `joints`, `chains`.
  The URDF owns topology, SI units and physical position/velocity bounds.
  `joints` names every independent movable coordinate exactly once; entries
  accept `default` (0) and `weight` (1). Mimics remain URDF-derived. `chains`
  maps names to ordered joint-name lists. A chain may combine a mobile base,
  body and arm. Dynamics parameters such as torque, inertia, stiffness and
  friction are not required by these four planning adapters.
* `fastsim-solver/1`: `backend` and optional native `config`. cuRobo additionally
  accepts `kinematics` for collision geometry/buffers/exclusions, and
  `attachments`, an EE-to-contact-link-list mapping. Selecting an EE derives its
  fixed attached-object link and self-collision exclusions. A solver file can
  have `variants`; `#name` selects a shallow override of native `config` only.
  This supports task-specific collision exclusions or algorithm tuning without
  repeating geometry. Robot paths, frames, locks, joint weights and motion
  bounds are rejected in this layer.
* `fastsim-solve-profile/1`: `chain`, `base_link`, `ee`, optional `lock_joints`
  and `limits`. Coordinates outside the chain are locked at robot defaults;
  explicit locks can override those values or remove coordinates from the
  active chain. Frames must exist, and active coordinates and EE must descend
  from the base. A `fastsim-solve-profiles/1` library instead contains a
  `profiles` mapping selected with `#name`.

Example profile body in a library:

```yaml
chain: right_arm
base_link: mobile_base_link
ee: right_gripper_center
lock_joints: {idx13_head_joint3: 0.417308224}
limits:
  velocity: {right_arm: 0.08}
  acceleration: {right_arm: 0.16}
  jerk: {right_arm: 0.64}
```

Limit maps accept joint names or chain names. Selectors must cover active
coordinates without overlap; inactive/unknown coordinates are errors. Velocity
defaults to the URDF limit and cannot exceed it. Acceleration and jerk require
explicit limits for each active coordinate on cuRobo, Lula and navigation.
All values are finite and positive in SI units (m/rad and their time
derivatives). Defaults and locks must satisfy URDF position bounds. Missing
names, unsupported fields, ambiguous layers and digest mismatches fail before
native solver construction. There is no implicit deep merge or solver fallback.

## Backend behavior

| Backend | Common costs | Limits | Frames and locks |
| --- | --- | --- | --- |
| cuRobo | `weight` supplies distance and null-space weights | Absolute per-joint velocity bounded by the URDF; absolute acceleration/jerk | Reduced model rooted at `base_link`, selected EE and relevant fixed coordinates; collision links must remain below that root |
| Lula | No joint-cost API in this adapter | Per-joint velocity/acceleration/jerk | Generated description fixes excluded coordinates and their mimic followers; reference-base pose is converted to the native URDF root |
| FastSim Navigation | No articulated-joint-cost API | Mission applies the selected bounds through Ruckig after SE(2) path search | Requires x/y/yaw coordinates; the existing public navigation/control projection owns world poses |
| WholeBody QP | Per-joint motion weight | Velocity bound; acceleration/jerk profiles are explicitly rejected | Full URDF model, EE, observed reference frame and held coordinates; continuous joints retain their native angle representation |

The weight is shared authored data, not a promise of numerically equivalent
objectives across algorithms. Navigation profiles supply Mission trajectory
limits automatically; do not also author `trajectory_limits` under the same
selection name. Its optional `stationary_tolerance` defaults to 0.001 and must
be between zero and every selected velocity bound. The older explicit
`backend`/`role`/`config` declaration remains supported independently; it cannot
be mixed with the three asset inputs.

## Switching and preparation

Mission creates/prepares solvers in a retained worker, awaits readiness, and
drains and closes a cancelled initialization. Configurations containing no used
solver do not allocate/warm a solver. Three-layer cuRobo selections with the same
robot ID and URDF digest share one native allocation owner. Only the first
selected profile is warmed during initialization; other profiles retain their
CPU descriptions. Native calls share a lock. Switching releases the previous
native state, collects native callback cycles, reconstructs the selected
profile and warms it before planning. Active MPC prevents a profile switch.
Captured worlds and attached-object geometry are still loaded and attested
before use. Per-profile captured contexts do not leak to another profile.

This implements a bounded resident planner count, **not millisecond native
hot mutation** of arbitrary EE/lock/base/limit layouts. Switching profiles can
take seconds, including when returning to a previous profile. Reusing the
currently active profile reuses its planner. GPU allocation depends on the
active joint layout, seeds, collision capacity and scene meshes; PyTorch's
reserved cache may retain the largest previous allocation. The number of
profiles is not a multiplier on simultaneously warmed planners. Legacy
declarations do not participate in this shared-asset lifecycle.

cuRobo velocity limits are materialized as absolute bounds in a public `KinematicsCfg`,
with unit native scale factors. This avoids repeated velocity scaling in the
current native loader and configuration clones; the URDF remains unchanged.
