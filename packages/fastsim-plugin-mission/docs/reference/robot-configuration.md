# Robot configuration assets

[English](robot-configuration.md) | [简体中文](robot-configuration.zh-CN.md)

## Explicit joints and fast/steady tiers (v2)

Current G2 SwiftPicker assets use `fastsim-robot/2` and `fastsim-solve-profiles/2`.
The inventory explicitly covers 35 independent movable, 12 fixed and 10 mimic
joints. Every independent joint declares its construction seed and weight;
fixed names and mimic equations must match the URDF. There are no `chains`.
Each profile has an ordered `joints` list and a name-only `lock_joints` list.
Together they must partition all independent joints without omissions or overlaps.

Velocity, acceleration and jerk maps explicitly name every active joint; group
selectors are forbidden. QP still supports velocity bounds only. `profiles.yaml`
is the steady tier; `profiles-fast.yaml` is the fast tier, using the same explicit
joint lists. Fast planar axes allow 5 m/s and yaw allows 3 rad/s; arm velocities
retain original URDF bounds. Acceleration/jerk require physical validation for the
specific robot, payload and path; configuration values alone do not certify stability.

Fast base limits (SI units):

| Joint | Velocity | Acceleration | Jerk |
| --- | ---: | ---: | ---: |
| `joint_mobile_forward` | 5 | 2 | 8 |
| `joint_mobile_side` | 5 | 2 | 8 |
| `joint_mobile_yaw` | 3 | 4 | 16 |

Empty-floor G2 calibration at 120 Hz physics / 60 Hz control reached about
5 m/s on a 30 m straight and 2.996 rad/s on a half-turn. These are separate
calibration motions; the loaded 1e task continues to select the steady tier.

Mission's capture at planning start owns lock values. Asset defaults are model
construction/optimization seeds, not runtime lock targets. cuRobo applies captured
fixed coordinates; QP holds its first control state. Lula paths use independent
`fastsim-kinematics` dynamic FK/IK followed by the resident Lula c-space time
parameterizer. Equal lock values reuse results; changed values update the model
without reloading it. Install Mission's `kinematics` extra. The numerical library
does not perform collision checking.

An internally rebased base coordinate of zero denotes the captured root; it does
not command the physical base to zero. Captured fixed coordinates may exceed a
local planning window; active optimization coordinates retain their position bounds.
The `/1` sections below document the supported legacy contract only. New SVN
configuration uses the `/2` contract above.


Mission 0.1.18 accepts three inputs for each named solver selection:

```yaml
solvers:
  right:
    robot: svn://10.249.7.192/benchmark/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/robot.yaml
    solver: svn://10.249.7.192/benchmark/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/solvers/curobo.yaml
    profile: svn://10.249.7.192/benchmark/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/profiles.yaml#mobile_manipulation_right
  button:
    robot: svn://10.249.7.192/benchmark/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/robot.yaml
    solver: svn://10.249.7.192/benchmark/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/solvers/lula.yaml#button
    profile: svn://10.249.7.192/benchmark/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/profiles.yaml#right_arm_button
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
selection name. Navigation does not inherit virtual-base URDF position bounds:
its coordinates are unwrapped world travel, while the arm model may use a local
search window. Mission checks captured physical joint bounds before submission,
including unwrapped yaw, and rejects out-of-range paths. Its optional
`stationary_tolerance` defaults to 0.001 and must
be between zero and every selected velocity bound. The older explicit
`backend`/`role`/`config` declaration remains supported independently; it cannot
be mixed with the three asset inputs.

## Switching and preparation

Inline assets also accept the runtime's recursively frozen mappings and tuples;
loading detaches them without mutating the execution Plan. Each profile warms synthetic goals once in an empty world before loading and
attesting the captured task world. Every selected profile prepares before Mission
becomes ready and remains resident. Switching profiles uses their existing native
instances under the robot's shared lock; active MPC prevents switching. Captured
contexts remain profile-specific. Prepared v2 planners reject collision-capacity
overflow instead of reallocating or rewarming. GPU memory must accommodate every
selected profile, including its seeds and collision capacity.

Mission creates/prepares solvers in a retained worker and drains cancelled
initialization before closing resources. Unused solvers are not allocated.
See [cache lifecycle](cache-lifecycle.md) for shared geometry, local obstacle
updates, navigation cell ownership and capacity limits.

Changing only captured locked-joint values preserves a v2 motion planner through
the public `Kinematics.update_kinematics_config` API. Its own tool-frame and sphere
layout is checked before updating fixed transforms in place. Obstacle allocations
remain valid; geometry-dependent graph buffers and attachment attestations are
invalidated, and captured attachments are reinstalled before planning. Separate
IK/MPC allocations and legacy motion bindings are still rebuilt for changed locks.
Unchanged lock values do not update either model.

cuRobo velocity limits are materialized as absolute bounds in a public `KinematicsCfg`,
with unit native scale factors. This avoids repeated velocity scaling in the
current native loader and configuration clones; the URDF remains unchanged.

A planned mobile-base C0 capture must still satisfy the 0.002 SI/s
stationary threshold. After a controller terminal receipt, residual settling
may require another measured capture. Mission releases a moving C0 capture and
waits for 50 ms of committed simulation progress through `scene.query` before
retrying within its 16-retry capture budget. Cached reads cannot consume the budget
on one physics tick. The bounded wait closes its subscription on completion, timeout
or cancellation and rejects a Run/generation change. Before binding a model or
planning, it repeats the same stationary check. It publishes `mission.curobo.carrier.settling` for each retry. Invalid
state, cleanup failure and an exhausted budget remain fatal. A moving C1
revalidation also discards the trajectory, closes both leases and waits before
replanning. Both C0 and C1 retain the same stationary threshold; no motion is
submitted to force the check to pass.

Profiled navigation honors `postprocess.accept_controller_settle_timeout`, just
like profiled arm and direct motions. This opt-in accepts only the controller's
settling timeout and still requires a terminal observation followed by measured
position verification against the authored postprocess tolerances. Other control
failures remain fatal; the default remains strict controller convergence.

The planned-carrier threshold accounts for measured 60 Hz contact-solver residuals:
a stationary G2 yaw reported 0.00120–0.00129 rad/s while varying less than
1.4e-6 rad over three seconds. The gate bounds one-tick residual displacement
to 3.4e-5 SI and retains measured velocities in evidence; C0/C1 position and
geometry revalidation remain independent. It does not change navigation
`stationary_tolerance` or any trajectory speed/acceleration limit.

Robot assets may declare `effectors` for Mission's [geometric door handoff](revolute-door-motion.md#geometric-pull-to-push-handoff).
Each named preset contains `frame`, local `point` (default zero), `contact_frames`
and optional `open_joints`. Both robot schema versions preserve these through
profile compilation into `WholeBodyQPConfig.effectors`; placing them in the
three-layer `solver.config` is rejected. The Motion references preset names,
while panel-relative annotations remain in its existing Pose channel.
