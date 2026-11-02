# Robot configuration assets

Navigation identifies its consecutive prismatic/prismatic/revolute base chain
from URDF topology, including fixed ancestors before the first movable joint.
The order of robot-model mapping keys and URDF joint declarations does not select
the base. Ambiguous branches and nonconsecutive chains are rejected.

Public cuRobo solver assets declare `attachments` for every planning payload
anchor, including the non-current hand. Multiple anchors produce stable,
independent `attached_object_<anchor>` slots. Explicit
`solver.kinematics.extra_links` and `extra_collision_spheres` are also accepted
for identity fixed payload slots with validated parents and capacities. These
declarations do not create physical attachments; see [public YAML examples](planning-payloads.md).

[English](robot-configuration.md) | [简体中文](robot-configuration.zh-CN.md)

## Mission uses one complete robot model

Mission authoring declares `robots.<alias>` once and selects `{robot, solver, motion}`.
All tools and independent joints remain resident; motion locks and limits are numeric.
Targets select their own EE. See [configuration](configuration.md) and
[fixed models](../interfaces/fixed-model.md). The asset compilation APIs documented
below remain available to standalone callers and offline tooling; their layout
profiles are not accepted as Mission `config.solvers` declarations.

## Composed profiles and one instance per backend (v3)

The three owners are robot facts and shared joint preferences, backend adaptation,
and runtime selections. `fastsim-solve-profiles/3` separates `layouts` from
`speed_modes` in **one file**. A named profile contains only `layout`, `speed_mode`
and optional navigation `stationary_tolerance`. It cannot override weights or
joint lists. Example for a robot with three independent coordinates:

```yaml
schema: fastsim-solve-profiles/3
layouts:
  arm: {joints: [shoulder, elbow], lock_joints: [base_x], base_link: base, ee: tool}
  mobile: {joints: [base_x, shoulder, elbow], lock_joints: [], base_link: root, ee: tool}
speed_modes:
  precise:
    velocity: {base_x: 0.1, shoulder: 0.2, elbow: 0.2}
    acceleration: {base_x: 0.2, shoulder: 0.4, elbow: 0.4}
    jerk: {base_x: 0.8, shoulder: 1.6, elbow: 1.6}
  fast:
    velocity: {base_x: 0.2, shoulder: 0.4, elbow: 0.4}
    acceleration: {base_x: 0.4, shoulder: 0.8, elbow: 0.8}
    jerk: {base_x: 1.6, shoulder: 3.2, elbow: 3.2}
profiles:
  right_precise: {layout: arm, speed_mode: precise}
  right_fast: {layout: arm, speed_mode: fast}
  mobile_precise: {layout: mobile, speed_mode: precise}
```

Select `profiles.yaml#right_precise`. Each speed map can cover other known robot
joints; compilation selects the active layout and requires every active limit.
Unknown joints, incomplete limits and incompatible solver capabilities fail.
QP modes contain velocity only: acceleration/jerk requirements are rejected.
The `/1` and `/2` formats remain readable; existing SVN files are not rewritten
by loading or preparing a session.

Within one Task session, `(robot_key, backend_id)` owns exactly one backend and
one resident native planner. `robot_key` comes from the robot ID and verified
URDF digest. Each robot identity must identify one robot within that session.
Legacy declarations without identity share one unnamed robot scope per backend.
Different robots or different backend types retain separate instances.
This is session ownership, not a process-wide singleton.

Deploy the matching solver-library revisions together: runtime profiles use the
cuRobo fork's `update_joint_limits`, Kinematics' `configure(..., weights=...)`, and
WholeBodyQP's `configure_motion` / `fixed_workspace` APIs. Older library revisions
without these APIs cannot supply this lifecycle; no instance-pool fallback exists.

cuRobo allocates the union of admitted coordinates and tools once, using a
common ancestor root. Each selection publishes its active joint layout and
captured held coordinates. Position-bound equality fixes inactive native joints;
results are checked and projected to the requested layout. Speed changes update
native bounds, cost copies, samplers and optimizer buffers in place. IK reuses
the planner's IK component. Shared geometry and attachment topology must match;
device/algorithm construction changes and runtime-profile MPC are rejected.
Collision capacities are admitted before allocation. These checks never create
a second planner to accommodate an incompatible selection.

cuRobo v2 world synchronization requires the matching fork's public
`SceneCollision.update_obstacle_poses(names, poses, env_idx=0)` API. Mission sends
changed obstacle poses as one ordered `Pose` batch, retaining unchanged geometry,
the loaded-scene readback checks, and one roadmap reset after an actual update.
Missing batch support raises `ConfigurationError` before incremental world writes;
an execution error discards the failed planner instead of retrying scalar updates.
Legacy MotionGen keeps its existing independent world-update path. The native
batch API, like its scalar counterpart, updates live collision storage; its CPU
`scene_model` remains a geometry reference and is not the live-pose readback source.

Loaded-scene validation owns a readback cache for each backend's native motion
planner. Every read compares all current device mesh points and indices exactly
against independent frozen copies. Only identical contents reuse validated CPU
geometry; poses, dimensions, enable flags, names, slots and mesh identities are
validated again. In-place mesh edits therefore remain observable. This trades
additional device and CPU memory for fewer geometry downloads and conversions.
Releasing, replacing or rejecting the motion planner clears this cache.

`CuroboConfig.trajopt_optimizer_configs` optionally selects a nonempty sequence
of cuRobo optimizer YAML names or paths, for example
`["trajopt/lbfgs_bspline_trajopt.yml"]`. Entries must be unpadded `.yml`/`.yaml`
strings; dictionaries and typed native config objects are not accepted. Mission
freezes the sequence and passes a separate list to the existing public
`MotionPlannerCfg.create` parameter. Relative names resolve under cuRobo's task
config directory; absolute paths select external YAML files. Native YAML loading,
inheritance and optimizer validation remain authoritative. The default `null`/`None`
omits the argument entirely, retaining native defaults. Explicit configuration on
an unsupported native factory or legacy MotionGen raises `ConfigurationError`;
invalid native YAML never falls back to default settings. Changing optimizer
iterations can change planning success and requires task-level validation; it
does not disable trajectory, collision or execution checks.

When warmup is enabled, Mission prepares each cuRobo v2 planner with one native
warmup iteration over the configured full goalset capacity. This avoids repeated
synthetic solves without reducing goalset or collision capacities. The graph-planner
warmup option is preserved; CUDA Graph capture, when enabled separately, still runs
its own internal warmup. Legacy cuRobo keeps its existing warmup arguments. Explicit
warmup failure or exceptions still reject preparation and release the failed planner;
real requests retain their planning and validation checks. Other request shapes may
still initialize lazily, so compare first-request latency as well as preparation time.

`CuroboConfig.trajopt_finetune_attempts` optionally selects the resident cuRobo v2
planner's trajectory fine-tuning attempt budget. The default `null`/`None` omits the
argument and retains the native defaults for each planning entry point. An explicit
non-negative integer, including `0`, is passed once to `MotionPlannerCfg.create`;
`0` disables additional fine-tuning attempts while retaining initial trajectory
optimization and its feasibility/validity checks. This is a quality/latency tradeoff,
not a change to physical limits or collision checking. Boolean, negative, and
non-integer values are rejected. Explicit configuration requires the corresponding
public native API; an older v2 API or legacy MotionGen raises `ConfigurationError`
instead of ignoring the setting. Author it in the cuRobo solver asset's `config`.

Lula retains one parsed kinematic model and one native trajectory generator over
the union of coordinates. Captured IK selects active columns; inactive trajectory
coordinates remain fixed and are verified before projection. QP retains one
full robot model and a fixed OSQP workspace in Mission. Navigation retains its
planner and takes algorithm settings per request; Mission owns speed retiming.

Joint weights are authored once in the robot inventory. Higher weights prefer
less motion. Captured Lula IK and QP apply these preferences independently of
speed caps; QP no longer divides weights by the selected velocity limit squared.
Existing QP tuning therefore needs reevaluation for the chosen task. The shared
preference does not guarantee identical trajectories from different algorithms.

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


Mission 0.1.21 accepts three inputs for each named solver selection:

```yaml
solvers:
  right:
    robot: /path/to/svn-working-copy/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/robot.yaml
    solver: /path/to/svn-working-copy/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/solvers/curobo.yaml
    profile: /path/to/svn-working-copy/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/profiles.yaml#mobile_manipulation_right
  button:
    robot: /path/to/svn-working-copy/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/robot.yaml
    solver: /path/to/svn-working-copy/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/solvers/lula.yaml#button
    profile: /path/to/svn-working-copy/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/profiles.yaml#right_arm_button
```

Motions select these names with `solver_profile: right` or `button`. Mission
loads these local files through its own solver decoder during plugin preparation;
`fastsim run` needs no Demo preprocessing. Top-level references must be absolute
local paths (replace the example working-copy root). The URDF path inside a robot
file may be relative to that file, independently of the launch directory. Solver
and profile fragments select a variant and a named profile respectively.

File inputs and inline objects use the same decoder. Each decoded selection is
detached from later YAML edits, but a new preparation reads the files again: Core
Plan locks do not freeze these externally referenced YAML contents. Preserve the
asset snapshot with reproducibility evidence. The decoder verifies `urdf_sha256`
and does not fetch assets or modify the URDF. Unresolved `svn://` and `demo://`
references are rejected. Callers that need an inline snapshot can use the public
`load_solver_assets()` and `compile_solver_assets()` functions from
`fastsim_plugin_mission.robot_configuration`.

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
| Lula | Shared weights in captured FK/IK profiles | Per-joint velocity/acceleration/jerk | Generated description fixes excluded coordinates and their mimic followers; reference-base pose is converted to the native URDF root |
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
loading detaches them without mutating the execution Plan. Each robot/backend
warms once in an empty world before loading and attesting the captured task world.
Profiles retain configuration data only. Switching parameters invalidates the
shared instance's prior contexts, including when switching back to an earlier
profile. A fresh capture is required before planning. A running solve or QP
execution prevents switching. Preparation and shutdown visit each instance once.
Prepared v2 planners reject collision-capacity overflow. GPU memory covers one
union model and one admitted set of solver buffers per robot/backend.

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

A planned mobile-base C0 capture must still satisfy the 0.02 SI/s
stationary threshold. A stationary G2 release diagnostic reported 0.00232 SI/s
while base positions varied by less than 0.00000048 SI over 2.2 seconds.
The threshold admits this velocity residual; independent C0/C1 position and geometry
checks still reject actual drift. After a controller terminal receipt, residual settling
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


For physical wholebody QP execution, declare `reference_link` in the robot asset (v1 or v2). Mission retains it for capture/model alignment and the 1 m obstacle window. It is distinct from the profile chain base and never enters the QP backend config. Missing or unknown links are rejected.


cuRobo also reads the optional `robot.reference_link` through Mission. Mission
resolves its measured physical pose and supplies only `world_filter_root` to the
planning context; neither `CuroboConfig` nor `ArmPlanningContext` accepts a physical
link name. Move any old `solver.config.world_filter_link` into the robot asset as
`reference_link`. The existing numerical radius and root-centred behavior when
no reference is declared remain unchanged. A declared reference with no measured
physical pose is rejected; a reconstructed virtual root cannot substitute for it.

### Captured attachment anchors

When a solver declares multiple named payload collision slots, an attachment Motion
without `link` uses the robot model's sole declared `tool_frames` entry if that
frame has a declared payload slot. Multiple robot tool frames or a tool without a
payload slot require an explicit `link`; slot order never selects a hand. Existing
single-slot default anchors remain unchanged.

An attachment EE can be a physical link or a declared robot TCP frame. Mission uses the anchor world pose from the same planning capture, preserving the TCP offset and orientation when converting payload geometry and checking solver alignment. Missing or ambiguous frames, foreign link ownership, and missing world transforms are rejected. Physical attachment and cuRobo payload selection remain separate operations.

Target transform chains such as `from_object: mug, to_link: right_gripper_center` also include the captured physical-parent-to-TCP transform. The physical attachment relation alone maps to its rigid parent, not to an offset TCP.

## Captured stationary base holds

A frozen base holds its captured physical x/y/yaw pose, represented as zero in the
rebased solver frame. Its measured velocity may be up to 0.02 SI/s, the same
stationary bound used for a planned base. Revalidation rejects more than 0.001 SI
of base position drift from that capture. Other locked-joint bounds and collision
checks are unchanged. No base motion is added to satisfy these checks.

## Optional trajectory time-step ceiling

`CuroboConfig.maximum_trajectory_dt` optionally changes the upper bound, in seconds,
of the cuRobo v2 trajectory optimizer's time step. The default `null`/`None` leaves
the native configuration and buffer capacity unchanged. An explicit value must be
a finite positive number, excluding booleans, and at least the native
`minimum_trajectory_dt`. Mission replaces the public nested `TrajOptSolverCfg`
before constructing `MotionPlanner`; it does not mutate an existing solver or put
this setting into optimizer YAML. Explicit use requires that public dataclass
configuration and is rejected on legacy MotionGen or an unsupported native API.

Mission derives dense interpolation capacity from the actual native rollout
horizon, the requested ceiling and the existing interpolation interval. It keeps
at least the original capacity and rejects requirements beyond 10000 waypoints.
This can increase GPU memory; it does not coarsen interpolation. All profiles on
one resident planner must share the same construction setting. Author it once in
the cuRobo solver asset's `config`, for example `maximum_trajectory_dt: 0.4`.

A larger ceiling allows longer trajectories but does not require a particular
duration or guarantee planning success. Joint positions, velocity, acceleration,
jerk, endpoint, axis, self-collision, scene-collision and dense validation remain
unchanged. Position overshoot cannot be repaired by time stretching. Replan and
validate complete sampled tasks with the requested speed limits.


For capture-local cuRobo base coordinates, explicit physical X/Y velocity,
acceleration and jerk caps retain their physical joint-axis meaning. Mission
derives conservative binary32 local caps from the actual captured rotation,
then checks returned derivatives after restoring physical coordinates before
control. A rebased result missing a capped derivative is rejected. Other axes,
positions, yaw holds, collision rules and time-step settings are unchanged.
The authored profile stays immutable; each new capture reinstalls its original
configuration before deriving its own local caps. No-rebase and uncapped
derivative fields retain their optional behavior.

Uniform joint-transition retiming keeps its positions and timing rule. Existing
returned velocity, acceleration and jerk arrays are analytically rescaled by
the time ratio to orders one, two and three; missing native arrays remain absent.
These are time-scaled returned derivatives, not estimates from positions.
