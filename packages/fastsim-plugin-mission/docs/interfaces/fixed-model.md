# Fixed robot models and numeric motion requests

[English](fixed-model.md) | [简体中文](fixed-model.zh-CN.md)

The numerical API separates a robot's construction model from each motion's
limits, captured joint holds and named end-effector goals. Mission configuration
uses this boundary directly: one robot model, numeric solver selections, and
robot/solver/EE selectors on Actions and Motions.

## Mission configuration

`plugins.mission.config.robots.<alias>` declares `model` (`fastsim-robot/2`),
`tool_frames` (native URDF frames), and construction `limits.acceleration` / `jerk`.
URDF velocity ceilings, independent joints, seeds and weights remain robot facts.
Each solver entry is `{robot, solver, motion}`: an alias, a `fastsim-solver/1` asset,
and numeric per-motion settings. `motion.lock_joints` is a name list or
`{except: [unlocked, ...]}`; `motion.limits` accepts scalars or partial maps using
model defaults. Bounds cannot exceed construction ceilings. QP accepts velocity
only. Navigation locks every non-planar coordinate and may specify `stationary_tolerance`.

For cuRobo and Lula, `motion.position_bounds` is an optional map from exact joint
names to `[lower, upper]` SI intervals. Intervals must be finite, ordered and within
the shared construction model; unknown joints and unsupported backends fail.
Omitting the map restores construction bounds. A held coordinate outside its
effective interval fails at capture/configuration; it is never clipped. Distinct
solver aliases may select different position envelopes while retaining the same
robot and backend instance. To use 85% for ordinary manipulation and 90% for
recovery, the shared model must admit 90%, and ordinary aliases must explicitly
select the narrower intervals. Percentages are an asset-generation convention,
not a runtime field. Arm intervals survive physical-yaw and speed-limit adaptation.

Lula additionally permits both planar X/Y coordinates to move while yaw remains
captured and held. This mode translates the numerical X/Y origin to the captured
position without rotating the axes. Held yaw is represented modulo whole turns
inside the numerical model; the same winding offset shifts physical yaw bounds
and is restored before control submission. For example, captured yaw -5.296 rad
is solved at an equivalent angle inside [-pi, pi], without commanding a turn or
changing physical limits. Construction
and authored X/Y bounds apply about that translated origin and intersect the
translated physical bounds. Physical speed caps remain unchanged. Model-root FK
alignment retains the observed world rotation, and one control path submits base
and arm together. Partial X/Y release or free yaw is rejected by this Lula path.
The existing fully held base path remains unchanged. Lula remains collision-unaware;
enabling mobile coordinates does not add obstacle avoidance.

Actions and Motions select `robot` / `solver_profile`; Cartesian goals select
`ee`, including QP's primary/secondary position and axial targets. A custom Action
can forward robot and solver defaults. No actor, arm, layout or model variant is
a task parameter. Same-robot/backend aliases must have identical construction
settings. Runtime selection applies captured numerical holds and limits to one
resident model; all joint branches and tools remain present. Controller groups
are derived from granted joint coverage. See [configuration](../reference/configuration.md).

## Construction and ownership

`CuroboBackend.from_model(config)`, `LulaBackend.from_model(config)` and
`WholeBodyQPBackend.from_model(config)` consume one complete robot model. Declare
the full ordered solver coordinates and all manipulation `tool_frames` once.
Include explicit mobile-base coordinates when manipulation may move the base.
The model root must precede those coordinates. URDF branches, collision geometry
and native allocation capacities do not change when an EE or hold is selected.

For managed ownership, use `UniSolverSession.create(specs, fixed_models=True)`.
Each `(robot_key, backend_id)` owns exactly one backend within that session.
Aliases must provide the same model configuration. Conflicting model definitions
and backends without a fixed-model factory are rejected. Separate robots and
separate backend types retain separate instances; this is not a process singleton.

The fixed-model factory does not assemble a model from a union of profiles.
`activate_profile()` is rejected on these backends. Profile factories remain
available to standalone numerical clients; Mission uses fixed-model factories.

For Lula, supply a generated SI `robot_description`, complete `joint_weights`,
the full `cspace`, and `tool_frames` including `end_effector_frame`. Fixed-model
IK uses FastSim Kinematics; one native Lula generator owns time parameterization.
For QP, supply `tool_frames` including the default `tool_frame`; capture holds
through the motion API instead of construction `held_joints`.

Captured Lula stops at an interior Cartesian waypoint when a moving coordinate
touches its effective position bound. A single cubic spline can otherwise overshoot
when that coordinate reaches its bound and then remains there. Each section uses
the same resident native Lula generator and unchanged position, velocity,
acceleration and jerk limits. Joins must preserve position and have zero velocity
and acceleration. If native timing fails, the section is bisected at an existing
waypoint and both halves are timed with stationary joins. This also handles
overshoot before arrival at a bound. Two-point failures and nonstationary joins
remain failures. For N consecutive distinct waypoints there are at most 2N-3
native calls; waypoints and limits are unchanged. An originally successful
unsplit trajectory is returned unchanged. Section durations are rounded
up to whole command intervals by slowing native time, so every join is retained
in the sampled controls. `boundary_stop_count` reports all stops, including subdivision joins; time optimality
is per section. No alternate interpolator, joint clipping or relaxed limit is used.
Coordinates held throughout the path do not introduce stops. Sampled positions
are also checked strictly against the effective bounds.

Fixed Lula supports `MotionConfiguration.position_bounds`: each interval is
intersected with the construction bounds and applied to both captured IK and
native Lula timing. Empty bounds restore construction limits. Mission supplies
the public capture's physical SI limits, avoiding URDF-radian versus USD-float32-
degree rounding mismatches. Invalid intervals or incompatible holds are rejected
atomically. The solver never clips its supplied starts or output waypoints.
Mission's bounded captured-hold numerical adaptation is described in
[physical joint holds](joint-holds.md#captured-hold-boundary-roundoff); it retains
the original observations and records the derived start separately.
Rebased planar carriers must be held at local zero; their observed physical
positions are checked in the physical frame. A moving rebased carrier is rejected
because a rotated world X/Y box needs coupled constraints, not local scalar bounds.

Lula world alignment uses the observed physical `reference_link` and FK of that
link at the complete captured joint state. The model root is
`world_T_reference * inverse(model_T_reference(q))`; base coordinates are never
added twice or equated with world coordinates. `session.solve_fk(key, request)`
reuses the prepared backend before the planning context is bound. Missing or
ambiguous physical references are rejected.

Except for the translation-only mobile Lula path above, complete arm models use capture-local X/Y/yaw even when those coordinates
are held. Numerical holds use the local start values; physical hold evidence
retains the observed values. Trajectories and derivatives are restored before
control projection. QP freezes the same planar mapping for the whole Motion,
then refreshes it at the next Motion. This keeps navigation positions outside a
local URDF planning window from becoming invalid held model coordinates.

## Motion configuration

```python
from fastsim_plugin_mission.task.unisolver import MotionConfiguration

motion = MotionConfiguration(
    velocity_limits={name: 0.1 for name in backend.joint_names},
    held_positions={"base_x": captured_base_x, "left_joint": captured_left_joint},
)
backend.configure_motion(motion)
```

Names and values must match the model and the caller's coherent state capture.
`held_positions` captures the desired constant positions once at the motion
boundary. It does not refresh on each control cycle. Holds remain coordinates
in all states and trajectories; selecting or releasing a hold never changes
the public joint order or reconstructs the complete public model. The private
cuRobo numerical planner may be rebuilt as described in
[fixed-model numerical holds](../components/unisolver.md#fixed-model-numerical-holds).

Nonempty `velocity_limits`, `acceleration_limits` and `jerk_limits` maps must
cover every solver coordinate. Limits are positive SI magnitudes no greater
than the construction limits. Empty maps restore construction limits. Empty
`held_positions` releases motion holds. Shared joint weights stay in the model;
speed changes do not redefine that preference metric.

Managed callers use `session.configure_motion(key, motion)` after `prepare()`.
The session rejects updates during a shared arm solve, and QP rejects them during
an active numerical execution. Successful updates invalidate prior planning
captures; bind fresh context before the next managed plan. Native mutation
failures invalidate the affected backend; validation rejection preserves its
previous configuration. Calls made directly to native libraries must be serialized
by their owner.

QP accepts hard position holds and velocity limits. It explicitly rejects hard
acceleration or jerk requests. Its acceleration smoothing remains a preference.

## Named EE goals

```python
from fastsim_plugin_mission.task.unisolver.arm import EndEffectorGoal, IkRequest, PosePlanRequest

# Both poses must be satisfied together in one joint configuration.
goal = EndEffectorGoal({"left_ee": left_pose, "right_ee": right_pose})
ik = backend.solve_ik(IkRequest((goal,), current_state))
plan = backend.plan_to_pose(PosePlanRequest(current_state, (goal,)))
```

Each mapping is one simultaneous goal bundle. The outer `goals` sequence contains
alternative bundles; every alternative names the same EEs. A solver may not combine
the left target from one alternative with the right target from another. The
selected goal index identifies the complete accepted bundle. `BatchIkRequest`
solves each bundle independently.

All target poses use the state/request reference frame. Unknown EEs, mismatched
reference frames and empty bundles are rejected. An omitted EE is unconstrained,
but its collision geometry remains present. Holding its arm joints does not hold
its world pose when the base or torso moves; use an explicit EE pose for that.
Existing unnamed `Pose` goals still address the default EE. A cuRobo model with
multiple EEs requires named goals. Use `FkRequest.link_names` / `FkResult.link_poses`
to request and identify multiple FK outputs.

QP uses `WholeBodyProblem(q=..., frame_targets={frame: target, ...}, obstacles=...)`.
Targets are native `SE3`, `PoseTarget` or `AxialGraspTarget` values. In WholeBodyQP
0.2.2, `PoseTarget.twist` supplies linear/angular reference velocity in the same
model chart as its pose, with linear velocity evaluated at the target pose origin.
`AxialGraspTarget.point_velocity` separately differentiates its contact point;
`axis_rate` remains the derivative of its unit direction. All default to zero.
`point_tasks` supplies
orientation-free point targets on other admitted frames. No primary target is
required. All objectives enter the same QP and collision constraints. Pull/push
roles, completion criteria and force-control semantics are not part of this API.

## Capabilities and limits

| Backend | Fixed-model behavior |
| --- | --- |
| cuRobo | Named single/multiple EE IK and endpoint pose planning; fixed native tool slots, in-place limits, collision checking and CUDA graph reuse |
| Captured Lula | Joint multi-EE IK and synchronized Cartesian waypoint interpolation; native Lula timing; no collision checking |
| Native Lula without captured kinematics | Single EE only; simultaneous requests explicitly rejected |
| WholeBodyQP | Simultaneous pose, axial and point objectives; fixed OSQP workspace; latched joint holds and hard velocity bounds |
| Navigation | Separate SE(2) model and existing navigation parameter API; no hand EE contract |

Capabilities expose `arm.multi_ee_ik`, `arm.multi_ee_motion_planning` and
`model.motion_configuration` where supported. Fixed cuRobo models do not expose
MPC. Its current axis-hold request requires one controlled EE. Payload attachment
supports independent payloads through distinct predeclared anchors and collision slots;
single-arm plans keep both objects. See [planning payloads](../reference/planning-payloads.md).
Attachment parents remain fixed model topology.

Verification uses a branched mobile dual-slider URDF, native cuRobo with CUDA
graphs, native Lula timing and native QP. It covers EE switching, simultaneous
goals, held-coordinate preservation, speed updates, collision retention, invalid
requests and instance identity. This is numerical evidence, not a physical task
acceptance run.

Mission PoseMotion has one explicit EE and submits all its candidates in one
native cuRobo goalset. `CuroboConfig.max_goalset` reserves 256 candidates by
default (valid range 1–256). Standalone multi-EE alternative bundles retain
ordered bundle attempts because native cuRobo chooses candidates independently
per tool; mixing targets from different bundles would change that API contract.
Native `move` Actions additionally accept a `targets` mapping, compiled to one
`MultiPoseMotion` with one candidate per tool. It uses the same simultaneous
bundle API and one sealed trajectory. See [Action authoring](../reference/actions.md#simultaneous-end-effector-targets)
for supported target frames, completion checks and the retained Task-port limits.

Captured Lula distinguishes a measured start from future command targets. A movable
coordinate at most `1e-5` SI units outside its effective interval may recover to
an in-range solution of the same tool poses (10 micrometres / 0.1 milliradians
IK tolerance). The measured first state is preserved exactly. A separate native
Lula connector must fit one command interval, with stationary endpoints and the
unchanged velocity, acceleration and jerk limits. Only that connector's native
endpoint range includes the measurement; normal bounds are restored immediately.
Its internal minimum knot span may decrease to one quarter of the command period;
the configured knot floor is restored for the remaining path. No trajectory is
clipped. Larger errors, held-coordinate violations or slower recovery fail.

Mission admits this connector only when both solver and submitted periods equal
one physics tick under the `exact` clock policy. Every subsequent physical command
must satisfy the original physical limits. Recovery is never skipped as an
approximately unchanged pose, and postprocessing reports
`captured_start_recovery_intervals`. The connector remains collision-unaware,
like the normal Lula path; it does not certify contact or task success.
