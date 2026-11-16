# FastSim Mission

Optional same-anchor compound planning payloads are
described in [compliant connections](docs/compliant-connections.md).

`preserve_direct_joint_reference` defaults to `false`. When enabled, ordinary
unprofiled `joints` motions with `completion: all_frames_applied` start explicitly
commanded axes at this session's previous fully acknowledged drive targets.
This avoids abruptly unloading a contact-compressed gripper. Captured positions,
held axes and physical bounds remain authoritative; incomplete, invalid or
ambiguously applied references are rejected. First commands use their measured
start. Arm planning, navigation and specialized physical-release admissions
retain their existing paths. This is a position-reference option, not a grasp
attachment or a force override.

Optional [Action withdrawal](docs/reference/actions.md#action-completion-with-withdrawal)
requires collision planning and measured exit completion before the Action succeeds.
It supports explicit payload attach/detach and tool-frame or joint exit candidates.

Optional [joint transition routes](docs/reference/actions.md#joint-transition-routes)
validate both legs of a candidate withdrawal/posture bridge before execution,
then recapture and replan after intermediate completion. Existing motions retain their defaults.

Single-hand incremental push motions can opt into a measured retreat with
`push_retreat_distance_m` (default `0`). See the [door motion contract](docs/reference/revolute-door-motion.md#optional-retreat-after-a-completed-push).

Ordinary pose motions can opt into an [explicit QP contact exit](docs/reference/contact-exit-motion.md).
Optional `additional_contacts` declares separate geometry/frame pairs on the same
object while retaining the fixed 2 mm penetration ceiling and all other collision checks.
Optional `max_measured_replans` (default `0`, maximum `3`) permits complete measured-state
replanning with persistent contact history and checked entry derivatives; insufficient
entry evidence still rejects execution. See the same contact-exit contract.

## Evaluate production scenes from OSS

Start with the [unified RPL model entry guide](src/fastsim_plugin_mission/evaluation/RPL_SINGLE_ENTRY.zh-CN.md)
and the [portable four-task examples](examples/cloud/four-tasks/). Mission reads one model entry and
manages the inference services. The [native-paused CLI guide](docs/native-paused-model-evaluation.md)
remains available for integrations that configure the lower-level SDK and Host manually.
Models are served through `fastsim-model serve`; Mission batches launch the public
`fastsim run` CLI, collect read-only physical scores and retain Record evidence,
live camera views, statistics, images and videos in one results directory.
Simulation asset discovery, availability checks and loading belong to FastSim, not Mission.
Use a normal FastSim `project` and, when needed, its native `asset_library` or `data_service` binding.
Mission does not scan/download scene libraries, generate registries or accept the removed
`asset_source` preparation configuration. It retains source-task semantics, model-resource
staging, scoring and result export; native binding receipts identify the exact Core snapshot.
This opt-in path selects `plugin://fastsim/model-paused@0.1.0` with Core's public
`physics.pause@1` service. It does not require the legacy private physics-hold build
or change the ordinary Model Host defaults. The [earlier generic OSS guide](docs/oss-model-evaluation.zh-CN.md)
remains available for existing integrations; use the unified entry and four-task examples for new deployments.

## Evaluate generated Action YAMLs

Inference-aligned frozen physics requires a compatible Model Host and Core service;
see the version requirements in the native-paused CLI guide. The read-only evaluator remains required.

For manually configured graph evaluation, keep the upstream task graph and model configuration,
then add a read-only `plugins.mission_evaluation` instance and `scenario.evaluation`.
See the [Action evaluation contract](docs/action-evaluation.zh-CN.md).
Do not nest `action_evaluation` in a control-producing Mission instance while the model controls the robot.

When the input task YAML enables a task-executing `plugins.mission`, remove it
for model evaluation, configure the actual model connection and set
`control.precedence: [model]`. Retain the defined scene, initial poses and full
Action graph. The [integration guide](docs/oss-model-evaluation.zh-CN.md)
covers prerequisites, model interfaces, YAML merging, startup, reports and
troubleshooting.

Navigation projection supports an explicit work budget through
`plugins.mission.config.navigation_projection.max_polygons` (default `500000`,
integer range `1..5000000`). Raising it preserves collision geometry and the
independent cell-work, resource, mesh and timeout limits, but may increase latency.
See [configuration](docs/reference/configuration.md#navigation-projection-budget).

## Solver version contract

Mission 0.1.29 requires these minimum installed distribution versions (`>=`):

| Solver / provider | Distribution | Minimum version |
| --- | --- | --- |
| Navigation | `fastsim-navigation` | `0.1.7` |
| Captured Lula kinematics and point-closure release prediction | `fastsim-kinematics` | `0.1.3` |
| Whole-body QP (CPU/GPU) | `fastsim-wholebody-qp` | `0.2.2` |
| cuRobo project fork | `nvidia-curobo` | `0.8.0.post1.dev58` |
| Native Lula host | `isaacsim` | `6.0.1.0` |

The release mapping lives in `task/unisolver/solver_versions.py`. Native loaders
check installed distribution metadata before constructing the selected solver.
Missing packages, invalid versions and versions below the minimum fail explicitly
with the Mission, required and installed versions. Equal and newer versions pass.
Comparison follows PEP 440 using `packaging`, including development versions and
local suffixes; versions are never compared as strings. Unused providers
are not checked or imported. Captured Lula checks both its native host and its
kinematics provider. This is a distribution-version contract, not a checksum of
an editable source tree or proof that a cuRobo installation came from our fork.

The `navigation`, `kinematics`, `wholebody`, `wholebody-gpu` and `curobo` extras
also declare their solver minimum with `>=`. Install only the extras you use,
for example `python -m pip install 'fastsim-plugin-mission[navigation]==0.1.29'`.
Install the cuRobo project fork and Isaac Sim through their documented setup;
Mission does not install Isaac Sim automatically. The cuRobo development version
is derived from the project fork's Git history and may require a local build.

When raising a solver minimum, publish a new Mission version, update this
mapping and its matching extra, update both language tables, and run the solver
version and native integration tests. Preserve previous catalog manifests and
refresh the new release's manifest hashes. Solver libraries remain independent
of Mission. Each Mission release declares a minimum per provider; newer installed
versions do not require changing Mission. Passing this version gate does not
replace native API and integration validation.

Physical joint timing reads the frozen `physics_hz` and `rate_policy` from the
public `run.info` service (Core >=0.1.0a44). Missing clock metadata fails explicitly.
Under `exact`, the velocity-limited interval is rounded upward to a whole physics
tick; under `accumulate`, Core maps the continuous authored times upward. Both
paths enforce at least one physics tick and the target maximum command rate.
The mapped total duration must leave completion time within `motion_timeout_s`.
Every recapture recomputes timing from the actual start. The timing event reports
`requested_duration_s`, `velocity_limited_duration_s`, final authored `duration_s`,
`scheduled_duration_s`, `physics_hz` and `rate_policy`. Missing velocity limits
retain the authored lower bound, subject to these clock and rate constraints.

Settling uses Core's public scene-state query. See the [backend contracts](../../docs/backend-performance-contract.md) for integration requirements, including the separate Record geometry extension.

Action settling is opt-in with `settling: {window_s: 0.2, linear_m: 0.0001, angular_rad: 0.0002, timeout_s: 60.0}`. Sequential Action Blueprints wait before the first Action and before reporting each Action complete. Committed entity and link world poses, including passive links and released objects, must remain within the displacement limits for the simulation-time window and at least three distinct samples. Existing observation tick notifications wake the wait; no scene delta stream is created. Cancellation closes the subscription; identity changes and wall-time timeout fail explicitly. All capability-visible scene poses participate. Concurrent/nonlinear Blueprints are rejected when enabled. Planning revalidation remains unchanged.

Action settling uses the public `SceneQueryService.state()` contract. It compares
entity and link poses from committed scene snapshots, including passive links.
This state read can refresh the scoped scene publication. Movement progress events identify up to five largest
entity/link displacements and the total moving-pose count; completion reports
pose reads, window resets and observed simulation duration. The same whole-scene
coverage, three distinct samples and displacement thresholds remain required.

Direct physical joint trajectories use the catalog's effective `max_velocity`
limits for every joint type. Each linear segment keeps the authored duration as
a lower bound and is stretched when needed. Missing limits preserve that authored
duration and are explicitly listed in `mission.motion.time_parameterized`; no
physical speed is guessed. This timing does not replace collision planning,
controller completion or Action settling.

cuRobo collision readback retains owned device copies of mesh points and indices
and reuses validated CPU geometry only after exact comparison with all current
device contents. In-place mesh edits still trigger a full read and validation;
names, IDs, dimensions, enable flags and poses are checked on every snapshot.
The cache is released with its solver. It trades additional device memory for
fewer repeated downloads and Python geometry conversions.

Loaded-mesh validation also reuses its result for the same deeply immutable CPU
tuple trees after their first full validation. It keeps strong source references;
fresh trees are fully checked, even when their values compare equal. This bounded
CPU cache is cleared with the solver and does not replace live device comparison,
metadata, pose or surface attestation. Eviction only causes validation to run again.


Captured control failures retain the terminal control diagnostic message, when available,
alongside the original failure code so rejected commands can be diagnosed.

Mission 0.1.22 requires FastSim >=0.1.0a44. Unprofiled joint and navigation targets
use `motion_contract="physical-joints"` through the existing captured-control
transaction. Solver trajectories retain the default `tree-planned` contract and
its closure locks. Selection depends on motion semantics, never joint names or
robot types. Revalidation, limits, cancellation, convergence and postprocessing
remain active; physical execution does not imply collision planning.

Motion joint freedom and captured holds follow the [shared policy](docs/reference/motion-joint-policy.md).

cuRobo payload attach/detach synchronization uses the same captured planar-base
coordinate conversion as arm planning. The numerical carrier starts at zero while
its captured translation and yaw remain in the solver root pose, including for
profiles that hold the base. Collision geometry and strict FK alignment checks
are preserved; invalid coordinate ordering or a missing root fact is rejected.

Physical joint holds are independent of reduced numerical coordinates; see the [joint hold interface](docs/interfaces/joint-holds.md).

Navigation yaw requests use the same existing `1e-6` SI precision rule as the
physical path check. A captured start within that rule remains the exact measured
state; only the request endpoint needed to include it is adjusted. Larger start
violations fail before planning. Bounds are mapped relative to the measured raw
yaw to avoid cancellation at an exact winding boundary. Physical catalog limits,
subsequent path validation and task acceptance remain unchanged.

The [fixed-model numerical API](docs/interfaces/fixed-model.md) supports named
single/dual EE goals, full-coordinate joint holds and speed updates on one solver
instance. Native `move` Actions also accept simultaneous `targets` for multiple
tools; see [the Action contract](docs/reference/actions.md#simultaneous-end-effector-targets)
and [dual-EE example](examples/blueprint/dual-ee-move.yaml). Independent payloads in both hands use separate predeclared planning collision
slots; single-arm plans retain both objects. See [planning payloads](docs/reference/planning-payloads.md).

See [robot configuration assets](docs/reference/robot-configuration.md) for three-layer inputs and the shared cuRobo lifecycle.

Profiles using captured Lula locks require the sibling `FastSim-Kinematics`
repository. Install it first with `conda run -n isaac6 python -m pip install -e
../FastSim-Kinematics`, then install `./packages/fastsim-plugin-mission[kinematics]`
from the Plugins repository root. It supplies persistent FK/IK and Cartesian
waypoints; the native Lula c-space trajectory generator remains resident.

When a Lula path follows cuRobo in the same Mission, its fully applied,
converged endpoint replaces that session's previous drive targets. A following
door QP therefore starts from the contact command rather than an older approach
command. Partial or ambiguous application invalidates only the affected owned
references; a same-state plan that submits no command leaves references intact.
Lula-only tasks do not need a separate QP session. This does not relax limits,
collision checks, or controller convergence.

Standard Actions accept minimal goals; custom Actions contain ordered Motion lists. Actions or Motions specify `robot` and `solver_profile`; Cartesian targets also specify `ee`. See [Action configuration](docs/reference/actions.md).

`PoseMotion` and `JointMotion` support an optional [per-motion `hold_axis` parameter](docs/reference/axis-hold.md) to preserve a captured direction with free twist.

[English](README.md) | [简体中文](README.zh-CN.md)

Mission Blueprint includes a versioned YAML compiler, structured scheduler,
metric evaluation, a public-service execution adapter and a separately built
[graphical editor](editor/README.md). The editor supports authoring, offline
validation, conditional saves, debugging an existing Mission execution and local
historical report inspection;
it does not launch a new Run or restore a checkpoint.
[V2 integration and native acceptance](docs/design/blueprint-v2-acceptance.md)
records verified cases and their limits. See the [design and current schema](docs/design/blueprint.md)
and [authoring examples](examples/blueprint/README.md).

Physical execution follows **Mission → Action → Motion**. Blueprint rejects direct
`motion` and `coordinated_motion` nodes with `ACTION_REQUIRED`; use a standard
Action or compose Motions inside a custom Action. `RevoluteDoorMotion` is called by `revolute` or custom Actions and a
`wholebody_qp` solver. It preserves single-hand opening and optionally adds a
second EE position target to the same collision-constrained QP. Completion uses
the measured door angle. Optional `handoff` adds geometry-only pull/release/push
with robot tip presets and a dynamically transformed door-relative Pose target;
force feedback is not required. See the [door motion contract](docs/reference/revolute-door-motion.md).

For single-hand opening, the experimental `wholebody_qp` profile option
`pipelined_execution: true` prepares one fresh observation and QP command while
the current command plays. The next command is submitted only after the previous
command has fully applied and its endpoint is acknowledged. This overlaps host
work without changing `dt`, interpolation, collision checks or freshness limits;
it does not guarantee gap-free playback when preparation takes longer than the
current segment. The option defaults to `false` and excludes secondary-hand or
handoff motions. `velocity_smoothing_scale` remains independent (default `1.0`).

For an experimental finite continuation, also set `continuation_horizon_s: 0.1`
(default `0`, maximum `0.1`). The command includes a checked constant-velocity
tail and three control intervals of braking; geometry, goal proximity or joint
limits may shorten or suppress that progression. The next proposal integrates
from the preceding trajectory's future position and incoming velocity. It uses
a fresh measured observation and the unchanged QP `dt` and smoothing weight.
The SDK must support `ControlChunk.continuation_of`: at the exact scheduled cut
it checks the named active predecessor, resource ownership, position and first
interval velocity before transferring control without an intermediate HOLD.
This guarantees continuity of the commanded reference at the cut, not zero
physical tracking error or continuous acceleration. A late or rejected proposal
does not replace the active trajectory: it finishes its checked brake and plans
again from rest. Collision checking samples the assembled path at the existing
joint-space resolution, predicts moving obstacles with their captured twist,
and retains the existing contact permissions and clearance threshold. This is
sampled validation, not a continuous collision certificate. The option requires
the exact physical clock, grid-aligned `dt`/horizon and single-hand retained grasp.

Whole-body scene preparation resolves mesh resources through the public batch
lease API and reads bounded byte groups. Every mesh still passes identity,
byte-count and SHA-256 checks, and triangle meshes retain their cavities.
Resources close on success, validation failure or cancellation; batching does
not remove obstacles or grant additional contact permissions.
The existing conservative one-metre base window is also evaluated before
native obstacle construction, using every current geometry pose and the measured
base position. Large shapes intersecting the window remain included. Static
geometry skips zero-twist arithmetic; moving parts retain their point velocities.
If capture preparation or revalidation reports `CAPTURE_STALE`, a door step
closes that attempt and recaptures within the existing bounded stale-retry
budget. It advances neither the numerical solver nor control until a fresh
observation is validated. Reset, revocation and resource-close errors still fail.
An unapplied first command rejected for staleness also closes its numerical
session and restarts from a new capture, with a distinct command identity and
the same bounded retry budget. After control has started, serial handoff can retain
an exactly rejected, unapplied candidate and validate it under a fresh seal,
without another solver step or different actuator targets. Tracking, complete
geometry, original world holds and deadlines must still pass. Other stale
submissions stop the motion; executed numerical history is never silently reset.

Door control preserves the last fully applied position references from its own
control session when taking over from a planned reach. Grasp geometry still
comes from the measured capture. This retains the servo offset supporting the
robot under load instead of resetting drive targets to measured joint positions.
References are scoped by run, generation, session, entity and joint; partial
commands invalidate affected axes, and cancellation or session closure clears
them. Collision, tracking and capture-admission checks remain active.
Zero-effort passive joints must remain locked to planning actuation. Their
coordinates are refreshed from each measured capture and held for that solve,
so contact-driven linkage motion never creates a fictitious return command.
Actuated joint holds retain their original reference.

`scenario.behavior.task` accepts only `mission-blueprint/3`. Nodes live directly
under `task`; each node declares `next: {outlet: [target, ...]}`. There is no
`nodes` wrapper or authored `edges` table. An activated outlet dispatches all its
targets concurrently. Logic nodes select named outlets, combine branch outcomes,
or explicitly save/restore checkpoints. Repetition uses return edges. `switch` supports ordered first-match or all-match
conditions, with any declared outlet names. Explicit AND/OR joins own the
branches they combine. See the [authoring contract](docs/design/blueprint.md).

Task `limits.timeout_s` defaults to 3600 wall-clock seconds and accepts an explicit
finite positive total budget up to 86400 seconds. Long sequential tasks must budget
for all motion and settling stages; individual motion, settling and explicit node
timeouts remain independently enforced.

`scenario.evaluation` independently declares the metric catalog. Evaluation
nodes select `measure`, `check`, `await` or `maintain`; a final report is optional.
Action completion does not imply a passing assessment. `ready_after` waits for
monitor subscription readiness; `stop_when` ends monitoring at a peer's logical
completion. Exact physical completion boundaries remain unavailable.
Old Action lists and Blueprint versions 1/2 are rejected. Existing metric
catalog schemas are independent of the Blueprint schema.

For a graph containing only Evaluation and control flow, use
`plugin://fastsim/mission-evaluation`. This entry shares the Mission runtime but
has the `data_consumer` role and requires no control services, robot binding or
control group. Its config accepts only `blueprint`; physical nodes are rejected
before admission. The standard `plugin://fastsim/mission` entry remains the
control producer for mixed graphs.

Blueprint runtime settings live at `plugins.mission.config.blueprint`:

```yaml
blueprint:
  inputs: {}
  require_evaluation_pass: false
  control_enabled: true
```

An optional `artifact_directory` selects an absolute, trusted output directory;
otherwise Mission uses the system temporary directory. Each execution owns a
new subdirectory, a local control socket and a final JSON report. The report event
provides its path, digest and size. Socket requests carry the run, plugin, Plan,
Blueprint and execution identities. Dispatch pause, stepping and cancellation
do not rewrite the frozen YAML. Runtime data and editor layout are separate from
the authoring document. Large values use digest-addressed references and bounded
pages; terminal reports retain their value directory for offline inspection.

Physical Blueprint nodes resolve resource conflicts using real entity/joint
identities. Direct control reads current public scene state before each Motion,
including after cancellation. Disjoint branches can execute concurrently;
Each branch executes its own Action recipe; concurrent Actions do not guarantee
a shared control chunk or synchronized start. Independent planned motion retains strict
world revalidation and may fail with stale evidence in a changing world.
Configured particle emitters remain single-use until an explicit checkpoint
restore rewinds their state; a return edge alone does not reset emission counters. Unknown control/effect settlement ends the execution.
`checkpoint.before_node` accepts a node ID only when the compiler proves one
sequential path of fixed Action nodes for startup resume. With the default-off
`checkpoint.allow_simulation_wait: true`, that same static path may also contain
`simulation_wait` nodes. Checkpoints still save and resume only immediately before
an Action: prefix waits are skipped on resume, while suffix waits retain their
original simulation durations and wall-clock timeouts. Waits do not count as
Actions or Motions. Branches, concurrency, cycles, subgraphs and dynamic workflow
state remain rejected. Resume requires the original Plan, backend and world; a
checkpoint suffix is a diagnostic replay, not a complete run from initialization. In-run recovery uses
`kind: checkpoint` nodes with `operation: save/restore`; only restore nodes declare
`max_restores` and an `exhausted` outlet. See the
[complete example](examples/blueprint/checkpoint-recovery.yaml).

Validate the authoring contract without opening a simulator:

```bash
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/single-robot-parts.yaml --json
```

This command validates graph and metric semantics; it does not verify physical
capabilities, assets, collision safety or the surrounding FastSim Run.

FastSim Mission is an independently installable FastSim control-producer plugin.
It discovers an immutable Scenario through FastSim's public `scenario.read`
service, admits `scenario.behavior.task`, and submits bounded control through
public scoped services. Coherent live world capture is opt-in, so the default
direct-joint path does not pay for planning or collision-geometry capture. Any
Motion with `solver_profile`, however, forces a collision-aware planning
capture. Profiled navigation uses FastSim's standard strict revalidation before
its control track is admitted. Profiled cuRobo `JointMotion` and `PoseMotion`
use the same public revalidation seal before any non-stationary arm trajectory
is admitted.

The distribution identity is `fastsim-plugin-mission`; the component identity is
`plugin://fastsim/mission`. The wheel publishes exactly the two FastSim entry
point groups required by Core: `fastsim.components` and `fastsim.plugins`.

Task-owned solver declarations live under the Mission plugin's private
`plugins.mission.config.solvers` mapping. For example, the native navigation
backend needs no routine tuning because reverse motion and in-place rotation
are enabled by default:

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    config:
      solvers:
        navigation:
          robot: g2
          solver: /path/to/solvers/fastsim_navigation.yaml
          motion:
            lock_joints: []
      robots:
        g2:
          model: /path/to/robot.yaml
          tool_frames:
          - tool
          limits:
            acceleration: 4.0
            jerk: 60.0
```

The Motion selects that declaration by key. The goal is an absolute pose in the
captured world frame:

```yaml
scenario:
  behavior:
    task:
      schema: mission-blueprint/3
      name: mission
      entry: navigate
      navigate:
        kind: action
        action:
          type: custom
          motions:
          - name: navigate
            kind: navigation
            solver_profile: navigation
            pose:
              x: 4.85
              y: 2.3
              yaw: 0.0
            robot: mobile_robot
          robot: mobile_robot
```

There is no navigation-world authoring block. Mission derives the robot's
vertical collision interval, costmap dimensions, rasterization, footprint,
time parameterization, and debug output from the captured world through fixed
runtime policy; there is no floor, costmap, or footprint YAML.

For direct-Motion diagnostics or public-contract acceptance, the optional
world-capture path can still be enabled explicitly:

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    config:
      world_capture:
        enabled: true
        geometry: true
```

Each direct Motion then uses FastSim's public `PluginClient` to capture live joint,
entity, link, articulation, and frame state. With `geometry: true`, it also
captures geometry transforms and batch-resolves digest-pinned resources as
bounded bytes. The same one-shot capture is revalidated immediately before the
direct Motion is submitted. Reset or world change therefore fails closed.
After controller convergence, a second static capture verifies the final
joints and becomes the next Motion's committed state. This opt-in setting does
not select a solver and cannot disable the capture required by a profiled
Motion.
The presence of profiled navigation, cuRobo, or attachment Motions never upgrades
an unrelated direct Motion to a collision-aware capture; only
`world_capture.geometry` controls geometry on the direct path.

Checkpointing is opt-in: omitted config defaults to `{enabled: false}`.
Explicit `enabled: true` requires the public checkpoint service. `before_node`
selects the idle boundary before an Action node on a compiler-proven serial
success path. Parallel, conditional and data-dependent graphs are rejected for
checkpoint resume. Rebuild Plans and checkpoints after migrating configuration.

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    config:
      checkpoint:
        enabled: true
        before_node: place-object
        path: /trusted/run-artifacts/before-place.fsc
        additional:
          - before_node: detach-object
            path: /trusted/run-artifacts/before-detach.fsc
```

Mission saves every configured boundary at its idle point. When the same Plan is
opened with any of those `.fsc` files, Mission matches its restored identity to
the configured path, skips the completed Action prefix, preserves the original
motion ordinals, and reconstructs its explicit cuRobo payload selection from
that prefix. Boundary names and paths must be unique and follow Action order. A
changed Plan remains incompatible with the checkpoint by Core policy.

## Profiled native navigation

Before each profiled Navigation Motion, Mission requests a coherent
collision-aware planning capture (`C0`). It selects actual `collision` geometry
that can interact with the moving robot, removes the target robot and its
attached payloads from the obstacle set, and derives a world-Z query interval
from their complete captured collision assembly. A 0.1 mm lower contact epsilon
omits a supporting floor, while a 5 cm upper allowance retains near-overhead
clearance. Only obstacles with strict positive vertical overlap are projected
and rasterized into a bounded 2D `NavigationCostmap`. The target robot's actual
colliders, plus attached payload colliders, are transformed into the robot-local
`MultiPolygonFootprint`. After projection, every polygon from this actual moving
`COLLISION` set receives the exact Minkowski sum with a 5 mm axis-aligned square,
forming a fixed 5 mm L∞ safety envelope. This is Mission runtime policy,
not a configuration field.

Digest-pinned mesh resources are obtained through FastSim `0.1.0a20`'s public
batch geometry resolve/read contract. The catalog supplies identity,
provenance, schema, byte-size, and digest evidence; it does not supply a
Mission-specific `local_bounds` field. Mission verifies the canonical resource
bytes, parses the supported mesh schema, and privately computes the local
bounds used for projection and conservative selection. Verified raw payloads
are held in a bounded digest-keyed LRU. FastSim `0.1.0a20` still publishes a
complete coherent catalog, transforms, references, and dynamic state on every
capture. The separate `scene.geometry@2` API supports ID-scoped transform reads
and bounded deltas, but this navigation path does not subscribe to it today.
Mission consumes captured facts by ID, while an unchanged rigid mesh payload is
resolved/read only once per cached `resolution_key`. A cold selected obstacle
computes metadata and rasterizes in the same decode; decoded
Python meshes are never retained. The public planning catalog already describes
effective physical geometry: provider-applied entity-root scale is present in
its collider scale, local/compound offsets, and captured world pose. Mission
therefore forwards those validated facts unchanged and never multiplies the
locked Scenario scale a second time. Locked uniform scale facts remain an
admission consistency check; no navigation scale or bounds field is added.
These policies do not change the FastSim, UniRoboSim, solver, or YAML contracts.

Mission pushes those immutable values into the selected `fastsim_navigation`
session and calls its Hybrid A* planner. Identical cells, frame, resolution and
origin reuse the existing native map and planner; a new capture revision still
becomes the request's current map revision. Any content or coordinate change
rebuilds the native map. The returned `NavigationPath` becomes a
time-parameterized, multi-frame `ControlTrack`; it is not collapsed into one
base-joint target. Authors must supply `trajectory_limits[solver_profile]` with
per-joint velocity, acceleration, jerk, and stationary-start velocity tolerances;
there are no default physical limits. The reusable local Ruckig parameterizer
preserves the planner's analytic straight, circular-arc, Bezier and rotation
segments, including geometry derivatives in acceleration and jerk. Navigation
>=0.1.7 prefers collision-checked smooth transitions and reports retained stops
when geometry, clearance or the optional refinement budget prevents them. Mission
shares nonzero boundary velocities across C2 joins, accelerates locally along
straights, and stops at remaining discontinuities or direction switches. Samples
use the public target's `max_command_rate_hz`. `motion_duration_s` is a minimum duration and
`motion_timeout_s` remains the end-to-end budget. See the
[trajectory API and configuration](docs/interfaces/trajectory.md) for units,
position bounds, failure semantics, and the limits of position-only playback.

Mission retains and heartbeats the original collision-aware planning lease (`C0`)
through planning, debug generation, and control handoff. After computation it
revalidates that same lease through the public planning authority. The authority
confirms unchanged planning dependencies and supplies a fresh validated capture
and one-shot `PlanningSubmissionHandle`. Mission checks the measured base position
and wrapped heading against the solver start (1e-6 m/rad tolerance), preserves all
solver path geometry, and only lifts yaw to the current raw joint winding.

Mission does not re-anchor the first pose or repeat full-path collision checking,
mesh rasterization, or focused delta-map validation after the final seal. The
solver's collision guarantee remains tied to its unchanged planning dependencies.
Dependency changes or start drift trigger a bounded whole-plan rebuild; only an
officially unexecuted freshness rejection retries sealing the same plan. Other
capture, solver, authority, or control failures fail closed. All leases close on
success, failure, or cancellation. Planning, debug generation, retries, and
controller settlement share one end-to-end `motion_timeout_s`. Existing timing
events retain `focused_revalidation_ms=0` for this path.

FastSim `0.1.0a20` strict revalidation compares the complete planning
publication; `expected_motion_entities` does not scope that comparison. A world
with unrelated facts changing beyond tolerance on every handoff therefore
fails closed after the bounded retries and submits no control. Selective
geometry reads cannot replace the one-shot authority seal.

Every complete planning attempt atomically writes a distinct PNG before the
final authority seal and immediately publishes `mission.navigation.debug.attempt`
with `final: false`, so stale or rejected attempts retain addressable evidence.
After a successful submission, `mission.navigation.debug` publishes final
evidence for the same file with `final: true`. Both events report the absolute
path, SHA-256, byte size, image dimensions, and map/path revisions. Black is
lethal obstacle occupancy; cyan outlines are footprint samples along the path,
not obstacle ghosts or a motion-history trail. Embedded PNG metadata includes
the costmap origin, resolution, width, and height, together with lossless
zlib/base64 row-major uint8 cells and the exact circle or polygon footprint for
offline navigation replay. These are bounded by the existing image-size limit.
The path is
`<tempdir>/fastsim-navigation-debug/<sha256(run_id)[:16]>/mission-navigation-ordinal-<ordinal:08d>-attempt-<attempt:04d>.png`
(`/tmp/fastsim-navigation-debug/...` on a typical Linux host). Debug completes
before the final authority seal, outside the final submission freshness window, and remains a
mandatory atomic evidence step with no configuration switch.

Navigation attempt timings separate `world_build_ms`, `solver_plan_ms`, and
`debug_write_ms` on both success and failure. `solver_plan_ms` measures wall time
around the retained solver job (including costmap application, planner invocation,
and thread handoff), stopping before debug serialization; it is not pure CPU/GPU
compute time. The navigation adapter preserves native `PlannerDiagnostics` in
`NavigationPath.diagnostics` or `NavigationError.diagnostics`: `total_time_ms`,
`search_time_ms`, `obstacle_heuristic_time_ms`, `kinematic_heuristic_time_ms`,
`collision_check_time_ms`, `analytic_expansion_time_ms`, `smoothing_time_ms`,
cache-hit status, and node/collision/path counters. Native phase timings retain
their millisecond units and may overlap; do not add them to Mission wall-time
totals. Missing native fields are omitted, not reported as zero. These native
fields are solver-result diagnostics, not additional Mission event fields.

## Profiled cuRobo arm alignment

Arm planning and explicit cuRobo attachment changes apply the solver context and
capture alignment facts in a retained worker thread, allowing event-loop heartbeats
to continue. Cancellation requests solver cancellation and drains that worker
before closing the planning lease. Attachment selection and the settled event
are committed only after both synchronization steps succeed.

Mission shares a bounded, in-memory cache of verified **local resource meshes**
across cuRobo planning attempts and attachment Motions. Every capture still
resolves a new public resource batch and verifies its open state, descriptor,
catalog identity, digest and interpretation before looking up cached content.
The cache is isolated by Run, Plan, generation, plugin, control session,
authorization digest and environment; the content key includes the SHA-256,
representation, mesh schema and axis convention. Matching references in one
batch share a single read/decode. A warm hit skips resource-byte reads and mesh
decoding, not permission checks. No live lease is retained in the cache.

The LRU retains at most 4096 entries with a conservative 256 MiB Python-object
accounting budget. Oversized meshes are processed without being cached. Solver
cleanup clears retained meshes, including failure and cancellation cleanup.
An additional per-geometry LRU (1 GiB accounting budget, 4096 entries) retains
local shapes, OBJ materialization and world-space alignment meshes. Its larger
budget accounts for decoded, scaled and projected copies of the same geometry.
Each capture resolves all retained hits before admitting misses, so a scene
larger than the cache cannot evict its own later hits during a sequential scan.
Unchanged content reuses shapes; unchanged world poses reuse projected vertices
and their content digests. Moving
one obstacle reprojects that obstacle, not the static room. Current robot/link
poses, attachment selection, collision filtering and revision metadata are still
derived from each fresh capture. Externally accessible OBJ files retain streaming
byte-digest checks: warm hits skip serialization/parsing, not file integrity.
Both caches are cleared at solver cleanup and retain no live capture leases.

Loaded-geometry surface comparisons have a separate 256 MiB, 4096-entry LRU.
Every attempt still reads the current checker and validates native IDs, storage,
dimensions and poses. Only an exact match of all freshly read vertices, triangle
indices, expected geometry and comparison tolerance skips repeated surface
normalization. The cache stores immutable comparison inputs, not live readback
or alignment approval, and is cleared when the backend closes. Vertex projection
also avoids constructing a rigid transform and an unused orientation for every
point; it retains the same position arithmetic.

The cuRobo adapter also keeps a bounded local mesh-materialization LRU (256 MiB,
4096 entries) and one detailed input scene within a 256 MiB accounting budget.
The last-loaded scene uses the same budget and shares objects when identical.
Exactly identical environment content does not reload the native world merely
because capture clocks advance. When admitted IDs, shapes and mesh identities
stay unchanged, cuRobo v2's public `update_obstacle_pose` updates only changed
robot-root-relative poses, preserving native mesh slots and resetting the graph
planner's world-dependent buffer. A moved robot root may require updating all
admitted poses, but does not require re-reading or decoding resource meshes.
Changed topology, shapes, admission sets or unavailable pose-update capabilities
use the existing full-sync path; a failed partial update fails closed and discards
the solver instead of silently retrying a different update strategy.

Unchanged attachment geometry and joint state retain the fitted/uploaded sphere
set without detach/refit/re-upload. Current native local-sphere and FK readback
still produce a fresh attestation. Numerical alignment, loaded-checker readback
and sealed submission checks remain mandatory. Artifacts/visualization are not
disabled or made asynchronous, and backend capture is not replaced by guessed
deltas. The budgets above are conservative retained-object accounting, not an
RSS limit; large geometry is processed uncached.

For a planned mobile carrier, Mission checks the captured C0 joint state before
binding locked joints or projecting collision geometry. If a finite reported
velocity exceeds 0.02 SI/s (m/s for x/y, rad/s for yaw), admission requires an
independent committed-position window ending at that exact C0 or C1 capture.
The window spans at least 0.2 simulation seconds, has at least three samples and
no gap above 1/30 second, bounds every observed segment speed by 0.02 SI/s, and
bounds total x/y/yaw excursion by 0.0001 m/0.0001 m/0.0002 rad. Missing coverage,
identity changes and real movement cannot admit a capture. Reported velocities
remain unchanged in diagnostics; measured evidence includes its sample digest.
Each motion owns and closes a bounded observation-tick subscription and reads
committed scene states when woken; it does not create a scene-delta stream. Captured C0 evidence
survives long planning only for that exact captured state; it cannot substitute
for the independent C1 check. Invalid C0 closes its lease before the existing
bounded retry. Physical drives, collision checks and sealed revalidation remain
unchanged. This is observed rest evidence, not a continuous-motion certificate.

The FastSim cuRobo adapter accepts `JointMotion` and `PoseMotion` values that
name an arm-role solver profile. The solver declaration belongs at
`plugins.mission.config.solvers`; the Scenario Motion contains only the
`solver_profile` key that selects it. Every `PoseMotion` contains one `target`:
a named root `pose` followed by a finite `trans` list. The
root freezes its named candidate set at admission and resolves `world`,
`robot`, `object`, `object_link`, or `ee` against the coherent planning capture.
Names state the transform direction: `world_to_place`, `place_to_cup`, then
`cup_to_ee`. Adjacent names must close, and Mission composes each forward
relation as `world_T_next = world_T_current * current_T_next`. An empty list is
a direct pose target. A transform may be constant, sample free yaw around its Z
axis, or resolve `from_object` to `to_link` from the live attachment in the same
capture. The last form does not read the object's current world pose. The target
calculation does not select a solver or a controlled link; the PoseMotion adapter
passes its final pose candidates to the selected solver.

Each profiled arm Motion takes one complete collision-aware capture and derives
the world collision set, captured joints, and solver root from it. The root is
the captured world pose of the solver model's physical root link—for the G2
split models, `mobile_base_link`; for whole-body models, `base_link`—not an
assumed Scenario or entity-root pose. cuRobo receives the world in robot-root
coordinates, so its internal base origin is `(0, 0, 0)`. That origin is a frame
normalization, not a command: base axes are excluded from the solver trajectory
and never submitted.

The robot YAML and public `CuroboConfig.locked_joints` overlay declare the
immutable set of joints that are fixed in cuRobo and therefore excluded from
optimization. Their numeric entries are startup/fallback values, not the
required simulator pose. The overlay wins over same-name file entries and may
add an outside-cspace name only when the resolved URDF proves that it is an
independent non-fixed/non-mimic joint reachable from the configured root. The
resulting name set cannot be added to or removed from at runtime. For the G2
whole-body profiles, that set includes mobile x/y/yaw and the selected gripper
leader, producing a native twelve-axis upper-body layout (five body joints plus
the selected seven-arm chain). The acceptance layout is this backend-resolved
post-overlay descriptor, not the length of a raw cspace declaration in the
source YAML.

Every profiled arm planning attempt starts from one coherent full-articulation
simulator capture (`C1`). Mission consumes every axis declared by the resolved
cuRobo model: active axes become the planner start state, while each
non-carrier locked-joint position is bound into cuRobo's fixed transforms.
If effective locked positions changed, Mission rebuilds the native robot model
and solver caches before geometry materialization; exactly identical effective
positions retain that model. No tolerance is introduced to ignore real joint
motion. This is an in-memory FastSim adapter operation and requires no
change to third-party cuRobo. Independent simulator joints intentionally absent
from the cuRobo model remain capture-only and are not silently promoted to
locks. In the current G2 profiles, the eight wheel steering/rolling joints are
such model-excluded axes; four fixed `mobile_base_link` collision-sphere proxies
represent the wheels. Embedded carrier x/y/yaw are the other exception: their
solver values are `0.0` in the rebased capture frame. Physical positions are held
at the capture value, with at most `0.001` SI drift at revalidation; measured
velocity must remain within `0.02` SI/s.
Other captured locked-joint velocities must be finite but are diagnostic only
because PhysX/TGS can report non-zero instantaneous velocity for a
position-stable joint. Mission then publishes
`mission.curobo.locked_state.verified` for the `C1`-bound effective lock map.
The sealed `C2` capture never refreshes that map or rebuilds the model; it only
checks every locked joint against its `C1` value within the fixed `5e-4` SI
position envelope and projects the observed `C1`-to-`C2` secant drift over one
minimum target command interval into that same envelope. This proves the
handoff envelope, not a trajectory-long physical hold contract. An
uncertified periodic carrier lift remains unsupported by
this production path. This Mission arm path does not call the generic
projection/restoration periodic-lift or turn code, so its unit tests are not
production `+/-pi` or multi-turn evidence.

If a later sealed capture finds a non-carrier locked position outside the
captured model's envelope, Mission discards the unsubmitted plan and uses its
existing bounded stale-capture retry to bind and plan from fresh physical state.
The fixed tolerance, carrier checks, same-time contradictions and malformed-state
rejections remain unchanged; exhausting the retry budget fails without submitting
the stale trajectory. Canonical collision-surface checks quantize each referenced
vertex once per call, preserving float32 semantics, winding and existing digests.

Capture does not pre-apply the configured radius. It closes the complete set of
eligible `COLLISION` geometry exposed by FastSim's public composed-Stage
collision capture after collision-filter and moving robot/payload exclusions;
this path is not a legacy `UsdHelper` Stage scan. The cuRobo materializer alone
applies the required `world_filter_radius: 3.0`: a collider is admitted when
its conservative shape bound intersects the closed 3D ball of radius 3 m
centered at the simulation-captured world pose of `world_filter_link` when
configured, otherwise at the captured cuRobo solver root. A change in that link pose invalidates the
loaded-world key and rebuilds the selected obstacle set. It then omits a whole collider
when that collider's verified highest point relative to the captured native
robot-entity root is at or below `+0.15 m`. This fixed 15 cm support-floor
cutoff is not configurable; a collider that crosses the plane is retained in
full. Only this maximum-Z test uses the native root; obstacle poses, kinematics,
and goals remain solver-root-relative, while only radius admission may use the
configured link. The materializer's
admitted and excluded ID sets are disjoint and their union must exactly equal
the captured expected set; there is no silent drop or second radius filter.

cuRobo v2 does not load analytic primitive buckets into this Scene path.
Cuboids therefore remain native cuboids, while spheres, cylinders, and capsules
are submitted as deterministic conservative outer triangle meshes rather than
inscribed approximations. A native-mesh signature binds each `collision_id` to
its shape content, scale, and source identity: changing any of those rebuilds
cuRobo's name-keyed Warp mesh cache, while a pose-only update can reuse it.
Mission synchronizes and attests that materialization, then uses a
Mission-private, version-pinned checker-data adapter to freeze the same
solver's active collision slots and Warp BVH into Mission-owned
`WorldMeshProjection` values. No cuRobo snapshot type crosses the backend
boundary, and `CollisionWorld` remains the central planning representation.

The same central `CollisionWorld` and `RobotAttachmentState` facts drive
payload collision. For each independently registered payload, Mission preserves its complete
captured collision geometry, excludes it from the environment obstacle set,
and invokes cuRobo's public `fit_spheres_to_mesh` and attachment-manager APIs.
`attached_object_sphere_budget` is a positive explicit fit budget and native
slot allocation; it defaults to 16 when the robot file declares the
`attached_object` or `attached_object_*` extra links (one budget per slot). CuRobo may return fewer active spheres than the
budget. Mission validates the exact returned count, finite positive radii,
link-local readback, public FK, and sphere-set digest. It records coverage,
surface-gap, protrusion, and volume metrics as evidence but does not impose a
full-coverage threshold. A fit that exceeds the available capacity is rejected
rather than truncated.

`attached_object_sphere_fit_type` defaults to `fast`. Select `bounded` with
`attached_object_max_protrusion_m` to require a complete-volume cover and a
verified outward-distance bound from cuRobo's public fitting API. Both this
bound and `attached_object_max_bottom_protrusion_m` must exceed `1e-5` metres;
the tighter bound applies. The bottom bound accepts finite numeric values in
[0, 0.015] m and still defaults to 0.002 m. An explicit larger value permits
more mesh-local bottom protrusion without changing contact tolerances or
collision checks. Mission rejects missing or inconsistent certificates
instead of accepting sampled quality metrics as coverage proof. This opt-in
mode needs a cuRobo version exposing `SphereFitType.BOUNDED` and can require a
larger explicit sphere budget. Unsupported geometry and exhausted capacities
fail explicitly. Existing `fast` profiles retain their behavior.

The local experimental `attached_object_max_protrusion_overrides` maps exact
object IDs to tighter bounded-fit precision in metres. Each value must be above
`1e-5` and no larger than either global protrusion bound; it tightens both bounds
and participates in fit-cache identity. It cannot relax collision admission.

Local experimental pose motions may declare `stationary_contact_links` as a
list of exact robot links. This requires the corresponding native CuRobo API:
only captured existing contacts are retained, with a 2 mm initial overlap limit
and fixed sphere geometry throughout IK and the trajectory (1e-5 numerical
tolerance). All other collision pairs remain checked. The default empty list
preserves existing behavior. Disjoint start departures are supported; end/both
boundary policies, withdrawal, joint motions and unsupported backends reject
this policy. This feature is
under phone-insertion validation and is not an end-to-end success guarantee.

`attached_object_sphere_budget_overrides` maps exact object IDs to fitting
budgets no larger than `attached_object_sphere_budget`, which remains the
native capacity allocated for each payload slot. Unlisted objects use that
capacity as their fitting budget. For example, a small connector can use a
512-sphere bounded-fit budget while a phone uses a 40-sphere rim budget.
Every rim policy still requires 4--50 spheres; other fitting attestations and
collision tolerances are unchanged. Fit-cache identity includes the effective
budget, and unused native spheres retain the existing disabled-slot behavior.

Captured authored collision filters remain attached to payload geometries.
With solver `config.preserve_authored_payload_collision_filters: true`, Mission
forwards only the declared payload-sphere/world-obstacle exclusions
through cuRobo's public `MotionPlanner.set_collision_pair_filters` interface.
Other robot spheres still collide with the same world obstacle. World and
payload digests include the filter metadata; release and rollback clear the
pair declaration. A combined payload fit with incompatible per-geometry
filters is rejected rather than broadening an exclusion to the whole payload.
This option defaults to `false`, preserving the existing collision policy even
for assets with authored filters. The new cuRobo interface is required only when
this option is enabled and captured payload filters exclude a loaded obstacle.

Before every planning call, Mission fail-closes on a fixed alignment gate. It
compares exact model/layout and joint-state digests, native FK link poses, all
configured collision spheres, and every admitted mesh in world coordinates.
Quaternion angle comparisons use a stable `atan2` difference/sum formula, so
identical rotations and their sign-equivalent quaternions have zero error even
when normalization leaves a rounded norm. The attachment transform identity
limits remain 1e-9 m and 1e-9 rad; real differences above those limits still fail.
The non-configurable limits are 1 µm/1 µrad for the root, 2 mm/0.5 degrees for
links, 2 mm/1 µm for sphere center/radius, and 1 mm for obstacle vertices;
obstacle IDs and source-asset digests must match exactly, and collision geometry
must first close between the materializer and loaded checker as an oriented
float32 surface within 1 µm per coordinate. Loaded pose translation uses an
L-infinity bound computed independently for every obstacle as
`32 * float32_ulp(max(1 m, max(abs(expected_position))))`; orientation remains
bounded at 1 µrad. The alignment event records every sample's p50/p95/p99/max
translation errors, axis/L2/angle maxima, bound range, and the worst object's
delta, position scale, float32 ULP, multiplier, and resulting bound.
Vertex IDs, face order, same-winding duplicate faces, and CuRobo `process=True`
vertex merging do not affect that identity; reversed winding remains distinct.
World-space comparison then uses a symmetric 1 mm nearest-surface gate. The
loaded world content digest is evidence; an unequal source-world digest and raw
indexed-topology differences are diagnostics only. The G2 left and right
acceptance profiles each expose 154 base-robot collision spheres and eight planned
axes (seven arm joints plus the corresponding inner-gripper joint). Mission
also includes the actual active attached-payload spheres in the alignment
sample. Mission publishes every sample and its overlay through the public visualization API,
plus a transition-only alarm: rejection is immediate and recovery requires
three consecutive accepted samples.

FastSim's public composed-Stage collision capture and the world materialized for
cuRobo both retain complete indexed triangle surfaces; solver input is not
converted to line geometry. Final evidence comes from the actual loaded
collision checker, not from reconstruction of the materializer input. The public
overlay renders admitted collision bodies as resource-backed mesh instances and
instances one shared unit-sphere resource for the actual robot and attached-payload
collision spheres. It no longer draws mesh/sphere wireframes, root frames, or
link-error segments. The closed `world_filter_radius` region retains an object
whenever it overlaps the object's conservative bound; objects fully outside that
bound enter neither the loaded checker, numeric validation, nor the entity overlay.
Alignment uses the in-memory loaded-checker facts and fixed numeric gates.
Mission retains the sample events, content digests, metrics, alarms, and live
entity overlay. It does not export offline collision PLY files, object manifests,
or preview PNGs, and no longer emits `mission.curobo.alignment.artifact`.
Planning proceeds after the alignment observation without an offline export stage.

An accepted same-state request still invokes the real cuRobo v2 planner;
Mission verifies that every returned waypoint remains at the captured state and
records success without submitting control. For a non-same-state cspace or pose
plan, Mission strictly revalidates the planning capture, binds the exact
multi-frame arm `ControlChunk` to the resulting one-shot
`PlanningSubmissionHandle`, submits through the scoped control session, and
requires controller convergence. Frozen profiles submit no physical base
control. When the backend's effective model itself includes the complete
manifest-declared `(x, y, yaw)` carrier as its ordered prefix, those axes are
active without a separate Mission permission switch. Mission rebases the
cuRobo request so the captured physical base is `(0, 0, 0)`, restores returned
SE(2) samples to physical joint coordinates, and submits the carrier and the
remaining model axes in one atomic `ControlTrack`. Stale handoff evidence retries within the fixed
bound; other authority, alignment, trajectory, or control failures fail closed.
Overlapping mobile-manipulation and navigation groups are supported serially
inside one Mission execution; a Run must not grant those aliased physical axes
to another concurrent control producer.

The companion G2 acceptance matrix contains exactly four configurations:
`split_left.yml`, `split_right.yml`, `whole_body_left.yml`, and
`whole_body_right.yml`. The split profiles use native eight-axis groups; the
whole-body profiles use the effective native twelve-axis upper-body groups
described above. The whole-body solver profiles lock mobile x/y/yaw at zero and
the selected inner-gripper leader at `-0.7`; the Mission resource group matches
the resulting native descriptor exactly. All four acceptance profiles keep the
carrier frozen and submit no physical base control.
The G2 asset matrix additionally loads `base_navigation.yml` and
`mobile_manipulation_left.yml` / `mobile_manipulation_right.yml`. They expose
active carrier layouts of three axes and carrier-plus-arm layouts of ten axes,
respectively. Mission accepts either layout only when the selected resource
group exactly matches the backend's effective descriptor. Partial, reordered,
locked, non-SI, or non-prefix carrier layouts fail
closed. The current production path also rejects unauthenticated yaw branch
crossings and complete turns; it does not claim generic periodic projection.
The existing `run.yaml` remains the navigation demo and is intentionally
unchanged. The checked-out third-party cuRobo dependency has been updated at
the Warp 1.13 compatibility boundary: legacy
`wp.torch.device_from_torch` calls now use the public
`wp.device_from_torch` API, and CPU plus real-CUDA mesh-cache regressions pass.
This removes that specific dependency blocker in the current checkout; it does
not by itself claim that all fourteen G2 matrix cases pass end to end. Converting
the Scene to OBBs, disabling mesh collision, or silently dropping meshes
remains an unacceptable fallback because each would weaken the collision and
alignment contract.

Planar coordinate math is shared by navigation, CuRobo rebasing, and the generic
projection through the immutable, solver-independent `task.planar.PlanarMapping`.
The map preserves trailing joint columns and rotates position derivatives with
its fixed anchor. Heading policy remains explicit: navigation lifts wrapped
samples continuously; the CuRobo product path requires **every** waypoint to
remain within pi (plus validation tolerance) of the captured heading and rejects
branch jumps between samples. An out-and-back full turn is rejected even when
its final yaw equals its start. Generic projection retains its explicit periodic
turn-intent contract; this does not enable full turns in the CuRobo product path.
Rebasing preserves `simulator_alignment` as the original physical observations;
`projected_alignment` stores the derived comparison view, selected explicitly by
`planning_alignment`. A previously rebased capture cannot be rebased again.
The captured origin uses exact positive zero for x/y/yaw, so heading-dependent
signed zeros cannot change model identity when captured holds are reapplied.
Other joint values and transformed derivatives remain unchanged.

## Canonical Scenario shape

For an individually verified payload fit, a cuRobo profile may set
`config.attached_object_sphere_clip_planes` to a mapping from exact collision-object
IDs (for example, `objects.mug_a`) to `[[nx, ny, nz], offset]`. The normal must be
unit length; coordinates are in the assembled payload mesh's local frame, in meters.
This requires the default MorphIt fit and cannot be combined with a fixed sphere radius.
Only the named payload receives cuRobo's public `clip_plane` fitting argument;
unlisted payloads keep the default fit. This option changes the approximation,
not world collision checks or attachment contact permissions. Validate both mesh
coverage and clearance before using a clipped fit. The pinned native fitter adds
its own 0.02 m inward clip buffer to the offset; the configured value is passed
through unchanged, so it is not itself the final sphere boundary.

`behavior` contains exactly `task`, a flat `mission-blueprint/3` graph.
The original Action payload remains inside each `kind: action` node.

```yaml
scenario:
  behavior:
    task:
      schema: mission-blueprint/3
      name: mission
      entry: close
      close:
        kind: action
        action:
          type: custom
          motions:
          - name: close
            kind: joints
            joints:
              joint1: 0.0
              joint2: 0.0
            robot: arm
          robot: arm
```

FastSim keeps `behavior` as a mapping and locks it into the ExecutionPlan. The
Mission plugin rejects unknown `behavior` fields and empty Task lists.

Physical and cuRobo attachment changes are independent Actions. They execute at
their authored positions in the Task; Mission does not force the two states to
stay synchronized:

```yaml
scenario:
  behavior:
    task:
      schema: mission-blueprint/3
      name: mission
      entry: physically-attach-dish
      physically-attach-dish:
        kind: action
        action:
          type: custom
          motions:
          - name: change
            kind: physical_attachment
            operation: attach
            object: dish
            link: ee
            robot: g2
          robot: g2
        next:
          success:
          - add-dish-to-curobo
      add-dish-to-curobo:
        kind: action
        action:
          type: custom
          motions:
          - name: change
            kind: curobo_attachment
            solver_profile: left_curobo
            operation: attach
            object: dish
            robot: g2
          robot: g2
```

The object name is resolved only through the locked Scenario alias map. A
physical `link` accepts either a declared semantic frame or a direct authored
link name. Mission derives deterministic command and attachment IDs, calls the granted public
`scene.command` service, then verifies the settled scene and geometry
attachment records in a newer coherent capture; physical detach omits `link`.
The cuRobo Motion has no `arm` or `link`: its solver configuration owns the
native attachment link. Kinematic and Fluid Motions reject `attachment`.

A visual cup-fill is a separate `fill` Action. Its exact recipe is
`pose:pre_fill? -> pose:fill -> fluid:dispense -> pose:retreat?`. The required
`fill` Pose performs positioning; the required `dispense` FluidMotion then runs
as its own ordered step before an authored `retreat`:

```yaml
- name: fill-cup
  type: fill
  robot: mobile_manipulator
  motions:
    pre_fill: null
    fill:
      kind: pose
      robot: mobile_manipulator
      ee: left_tool
      solver_profile: left_curobo
      target:
        name: world_to_ee
        pose: {source: inline, frame: world, data: [...]}
        trans: []
    dispense:
      kind: fluid
      verification: visual_only
      renderer: visualization_overlay
      source:
        kind: entity
        entity: faucet
        position_m: [0.0, 0.0, 0.8]
        direction: [0.0, 0.0, -1.0]
        inherit_velocity: false
      fluid: water
      rate_ml_s: 40.0
      volume_ml: 24.0
      seed: 23
    retreat: null
```

For a physical `particle_emitter`, the outlet and all physical parameters belong
to FastSim Core's locked Scene declaration. The Mission `dispense` FluidMotion
carries only the exact fluid/emitter reference in addition to the common
`verification` and `renderer` fields:

```yaml
scenario:
  scene:
    fluids:
      water:
        use: fluid://water
        emitters:
          fill_cup:
            bind:
              entity: faucet
            position_m:
            - 0.0
            - 0.0
            - 0.8
            direction:
            - 0.0
            - 0.0
            - -1.0
            flow:
              rate_ml_s: 40.0
              speed_m_s: 0.35
              spread_radius_m: 0.006
              spray_half_angle_deg: 6.0
            limit:
              volume_ml: 24.0
            trigger:
              mode: manual
            enabled: false
            seed: 23
  behavior:
    task:
      schema: mission-blueprint/3
      name: mission
      entry: fill-cup
      fill-cup:
        kind: action
        action:
          type: custom
          motions:
          - name: fill
            kind: pose
            solver_profile: left_curobo
            target:
              name: world_to_ee
              pose:
                source: inline
                frame: world
                data:
                - '...'
              trans: []
            robot: mobile_manipulator
            ee: left_curobo
          - name: dispense
            kind: fluid
            verification: visual_only
            renderer: particle_emitter
            fluid: water
            emitter: fill_cup
            robot: mobile_manipulator
          robot: mobile_manipulator
```

The FluidMotion effect fields are flat siblings of `kind`; there is no `effect`
wrapper and `special.liquid` is not accepted. A FluidMotion has no `arm`,
`solver_profile`, or `attachment`; the closed codec rejects all three because
emission neither submits a kinematic target nor changes attachment state. In
the `fill` recipe, the adapter derives its internal capture target from the
required preceding `fill` Pose, whose `arm` remains a normal PoseMotion field.
The old `receiver` field is not part of either renderer's closed schema and is
rejected. `renderer` is required and has no implicit fallback. Select
`visualization_overlay` for a visual-only water stream through FastSim's public
`visualization` service, or `particle_emitter` for the public
`fluid.emitters` path. The overlay renderer accepts `volume_ml` or `duration_s`
(not `particle_count`); volume is converted to display time as
`volume_ml / rate_ml_s`. Mission compiles and budget-checks that plan during
prepare, rejecting a display duration greater than or equal to
`motion_timeout_s` before any control or effect-service side effect. Its
`fluid: water` value is a semantic label, not a Scenario fluid alias. Only an
optional entity/link source is resolved from the locked Scenario. Because the
overlay is a static point layer,
entity/link sources must explicitly set `inherit_velocity: false`; the authored
`spray_half_angle_deg` expands the stream laterally within a fixed bound.

The overlay publishes one bounded, digest-keyed point stream in the freshly
captured static source frame, requires a complete no-loss publish receipt,
holds it on a bounded clock, and clears that exact primitive with a strict clear receipt.
It never requests `fluid.emitters`, creates particles, consumes a reservoir, or
claims where the emitted stream lands or how much any container receives.
Cancellation and failure drain any
in-flight public call and attempt the same exact clear before propagating the
original error.

For `particle_emitter`, Mission resolves `fluid + emitter` only from the locked
`scenario.scene.fluids` declaration during `prepare`; inline source, flow,
limit, trigger, and seed fields are rejected. The referenced emitter must be on
an enabled fluid, disabled, manual, reservoir-free, millilitre-rate based, and
have exactly one finite volume, duration, or particle limit. One Task may
reference a configured emitter once, and Mission instances in the same Run hold
an exclusive process-local claim. The stable Mission `operation_id` is separate
from the physical Core `emitter_id`, and its digest pins both Plan/Scenario
identities and the canonical declaration.

`emitter: fill_cup` is the declaration ID under
`scenario.scene.fluids.water.emitters`; it is not a trigger time. The configured
emitter stays `trigger.mode: manual` and `enabled: false` until Mission reaches
the ordered `dispense` Motion, where Mission calls `set_enabled(true)`. A
time-bounded emission uses `limit.duration_s` in that Scene declaration;
`limit.volume_ml` or a particle limit may be used instead, but exactly one
finite limit is required.

Core creates the configured emitter at generation start. Mission therefore uses
`status`, then a fresh static source identity/frame capture using the internal
target derived from the required `fill` Pose, then
`set_enabled(true)` and status polling; it never calls `start` for this path. First
adoption requires a zero-counter,
non-flowing `PAUSED` result. The fresh capture proves only that the configured
outlet's entity/link source has one authored identity and a stable source frame;
the Core emitter `bind` is that outlet source, never a receiver. Its lease
remains open while Mission publishes
`mission.liquid.requested` and synchronously activates the same physical
emitter. A Core reset may be adopted only as a new zero-counter `PAUSED`
generation; any other unowned or mismatched state is rejected without mutation.

Requested, started, settled, failed, and settlement-unknown events retain the
Action identity/ordinal, FluidMotion identity/global ordinal, renderer/evidence
mode, request digest, capture identity, generation/tick, and source identity;
they carry no receiver or attachment identity. Every particle-emitter event
explicitly sets `claims_particle_state: true` because its public emitter status
and counters are particle-state evidence, while keeping
`claims_reservoir_state: false` and `claims_received_volume: false`. Overlay
started/settled events also retain the
complete publish receipt, and settled events retain the clear receipt; overlay
events set all three claim flags to false. For the particle renderer,
cancellation and failure first reconcile the configured identity and call
`set_enabled(..., false)`. A verified `PAUSED`, non-flowing result preserves
counters and allows the same generation to retry. `stop` is only a secondary
containment action when the same verified emitter remains flowing after pause;
unknown identity or generation evidence is never mutated. The failure event
contains the physical `emitter_id` and the best trusted counters. Failure-event
publication is best effort and never replaces the original cancellation or
execution exception.

The current public capture and fluid-emitter services do not share an authority
token that can be passed to `set_enabled`. Keeping the fresh capture lease open
and making activation synchronous closes Mission's await-level TOCTOU window,
but it cannot formally exclude an independent concurrent source-identity writer
between capture validation and activation. Such cross-service atomicity needs a
future Core authority-token extension. The process-local Mission claim also
does not replace a Core claim/lease when non-Mission consumers may control the
same emitter.

`visual_only` is deliberate: an overlay proves only accepted-and-cleared
developer visualization, while emitter counters prove only bounded visual
emission. Neither proves a landing point, container association, or received
volume; those are outside the FluidMotion contract.
`pour` remains a pose recipe and is not an alias for FluidMotion.

## Implemented FastSim path

- static `fastsim-component/2` catalog and digest-checked component index;
- installed `PluginFactory` with `fastsim-plugin-runtime/1` descriptor;
- managed `prepare/start/stop/close` lifecycle;
- exact locked Scenario identity and `scene`/`behavior` reads;
- compile-derived dynamic robot/articulation bindings and scoped control grants;
- required `control`, `control.targets`, `event.publish`, `run.lifecycle`, and
  `scenario.read` services, plus catalog-optional `fluid.emitters`,
  `planning.capture`, `scene.command`, and `visualization` dependencies that
  become mandatory for a selected FluidMotion renderer, solver, or attachment Motion as
  applicable (`particle_emitter` requires `fluid.emitters`, while
  `visualization_overlay` and profiled cuRobo arm alignment require
  `visualization`);
- deterministic direct-motion state seeded from the locked Scenario pose and
  initial joints, plus an authoritative control-session context for each
  `joint.position@1` submission;
- fail-closed controller convergence and postprocessing for every kinematic
  Motion, plus bounded renderer settlement for every FluidMotion, before
  explicit Motion/Action completion and terminal Mission finalization;
- public planning capture with live joints, scene/link/articulation state,
  frames, geometry transforms, bounded resource reads, SHA-256 verification,
  revalidation, and planning-authorized control submission: opt-in for direct
  Motions and forced collision-aware for profiled navigation or arm solving;
- live collision projection, native Hybrid A* planning, deterministic debug
  evidence, and multi-frame navigation control;
- profiled cuRobo `JointMotion` and `PoseMotion`, with native v2 cspace/pose
  planning, fixed world-alignment gating, public overlays, strict planning
  revalidation, and sealed multi-frame arm control for non-stationary results;
- standalone physical attach/detach Motions through public `scene.command`, followed by an
  authoritative collision-aware capture that verifies the complete attachment
  record before `mission.motion.completed`;
- a typed visual-only FluidMotion emission composed by `fill`, with an explicit
  public renderer: either a strict publish/hold/clear `visualization` overlay or
  a paused, static-source-capture-gated `fluid.emitters` operation, completed
  before optional retreat or Action completion;
- bounded progress, capture, and terminal events for public completion evidence;
- exactly one terminal `run.lifecycle` request: success after every Action and
  resource cleanup completes, or failed/cancelled when execution cannot finish;
- Host-owned background execution, bounded timeout, cancellation, and cleanup.

Direct joint and navigation Motions can reach control without a solver profile.
Direct navigation resolves a world `x/y/yaw` goal onto the one
manifest-declared holonomic embedded-base group and does not run
obstacle-aware planning. Profiled navigation instead follows the collision-aware
Hybrid A* path above. Only controller-converged segments advance Mission's
commanded state.
Unsupported Task content fails during `prepare`; it is never silently downgraded.

## Remaining Core interface gaps

The current FastSim public plugin surface still does not provide:

- planner discovery and a locked planner grant;
- a general Task/pose resource grant;
- object bindings for dynamic plugins.

Mission reports the remaining cases as explicit admission failures. Inline
profiled pose planning, sealed cuRobo arm submission, and attachment mutation
do not depend on those gaps: Mission owns its declared UniSolver session, uses
Core's standard planning submission handle, and executes physical attachment Motions only
through the granted `scene.command` service. Native profiled navigation remains
unchanged and does not depend on a Core planner grant.

## Install and verify

Use Python 3.11 or 3.12 with FastSim `>=0.1.0a27,<0.2` and Producer Kit
`>=0.2.8,<0.3`:

```bash
python -m pip install .

# Include fastsim-navigation and local Ruckig for profiled navigation.
python -m pip install '.[navigation]'

fastsim plugins list examples/scenario.yaml \
  --registry examples/robot-index.yaml --offline --json
fastsim plugins diagnose examples/scenario.yaml \
  --registry examples/robot-index.yaml --offline --json
```

For source validation:

```bash
python -m pip install -e '.[dev,navigation]'
python -m pytest -q
python -m ruff check src tests
python -m mypy --config-file pyproject.toml src/fastsim_plugin_mission
python -m build
```

The metadata-only robot in `examples/` makes discovery and compilation
reproducible; it is not a backend-loadable physical asset.

## Blueprint editor

The independent frontend in [`editor/`](editor/README.md) uses React Flow for
the canvas, a YAML document layer for authoring edits, and the package's local
HTTP bridge for validation, conditional saves and existing-execution debugging.
Build it with Node/npm in `isaac6`, then serve `editor/dist` through the bridge's
`--assets` option. The [editor guide](editor/README.md) covers workspace/run roots,
the session URL, document/layout conflicts, public Mission control and local
historical report files.

The editor connects to an already launched Run. It does not launch a new Run,
restore a checkpoint, or apply a changed draft to a running frozen definition.

See [Mission cache lifecycle](docs/reference/cache-lifecycle.md) for resident solvers and incremental world updates.

Optional CUDA collision math uses `wholebody-gpu` and the `wholebody_qp` profile option
`config.geometry_backend: cuda`. Mission supplies the same captured numerical inputs;
CPU remains the default. See the [GPU geometry option](docs/reference/revolute-door-motion.md#gpu-geometry-option).

Set `plugins.mission.config.debug_draw: false` to disable cuRobo alignment debug geometry publication and cleanup (default: true). Alignment checks, rejection and alarm events remain active; the visualization service is still required. Fluid overlays and scene rendering are unaffected.

Partial terminal joint goals, explicit free joints, and bounded joint sampling are documented in [Joint and navigation GoalSets](docs/reference/goalsets.md).

## Closed-loop grippers with tree-only arm planners

Requires FastSim >=0.1.0a44. Profiled arm planning reads `scene_catalog.point_closures`, selects the target entity, and unions each closure's `coupled_joint_ids`; it rejects independent motion of those axes. The cuRobo capture path also requires every coupled axis in its captured locked-joint overlay before model binding. Keep closed-loop grippers passive except for their physical actuator; use a separate direct gripper action to change aperture. This admits arm planning with a held gripper, not simultaneous nonlinear gripper planning.

The native cuRobo MotionPlanner adapter forwards `MotionPlanOptions.timeout_s`
for pose, joint, and posture planning. Alternative pose bundles consume one
shared request budget. A native `TimeoutError` becomes `PlanStatus.TIMEOUT`
without a trajectory; it is not reported as geometric infeasibility. This
requires the budget-capable cuRobo planning API. Checks occur between native
work chunks and cannot preempt an in-flight CUDA operation.

Cancellation still discards late arm trajectories. Its error message retains the drained backend status, planning time, timeout reason or backend exception so cancellation cannot erase the failure diagnosis.

Navigation reference timing reserves endpoint-hold frames before planning. If only
the frame budget is exhausted, Mission recomputes the analytic time law at bounded
integer divisors of the maximum command rate. Geometry, swept-step bounds, velocity,
acceleration, jerk, duration and control frame limits remain enforced; duration or
other planning failures are not retried with relaxed constraints.

## Online atomic evaluation and batch delivery (0.1.26)

Mission's existing read-only evaluation plugin now accepts YAML-derived atomic tasks.
It preserves completed-task checkpoints on controller failure, publishes per-atom and
whole-episode scores/success rates, captures configured RGB observation channels,
and exports a live dashboard, JSON/CSV, result images and audited full-run videos.
All implementation lives in `fastsim_plugin_mission.evaluation`; no separate package is required.

Install the `evaluation-video,evaluation-dashboard` extras and run
`fastsim-mission-evaluate run evaluation-batch.yaml`. The live dashboard starts
automatically at `http://127.0.0.1:8766/` and remains available after the batch.
Every episode exports `dashboard.png` and a self-contained `dashboard.html` using
the same template as the live page; the batch root also retains the final view.
See the [configuration and artifact guide](docs/atomic-online-evaluation.zh-CN.md)
and [example batch](examples/evaluation-batch.example.yaml).

Optional `position_tolerance` (metres) and `orientation_tolerance` (radians)
are passed unchanged to the public `MotionPlannerCfg.create` interface. Omit
both to retain native defaults and existing behavior. Explicit values must be
finite and positive; a backend without declared support is rejected rather
than silently ignoring a precision requirement. These are planning endpoint
tolerances, not a guarantee of physical tracking or successful insertion.

`arm_capture_stale_retries` optionally caps recaptures for a profiled arm planning
attempt (integer 0–16). A value of 2 allows the initial attempt plus two retries;
exhaustion still fails without submitting an obsolete trajectory. Omission keeps
the existing retry policy. This is separate from CuRobo's internal planning
attempts and does not change navigation retry policy or freshness tolerances.

## Experimental local paused arm planning

`pause_during_arm_planning: true` opts into Core's public `physics.pause@1` service. It requires the sole control producer grant. Only sequential fixed-carrier CuRobo arm motions and logical payload transitions are covered. The native lease freezes physics before capture/planning/revalidation, executes the admitted sealed chunk through the public native boundary, then releases on success, error, or cancellation. Missing service support fails preparation; other task defaults are unchanged. No collision tolerance or physical attachment is altered.

This is not a settling test: an existing `settling` policy still runs with live physics outside the lease. Tasks with intentionally moving flexible bodies may omit that optional global-static precondition, but must separately validate grasp, collisions, insertion and retained connection from actual executed physics. The phone candidate is not yet production-accepted.

## Experimental whole-trajectory door opening

The optional `wholebody_qp.config.full_trajectory_posture_weights` mapping adds
a soft reference to the measured joint posture at the start of opening. Its
trapezoidal weights sum to one along the door arc, so the posture cost does not
grow with the number of path knots. The default is an empty mapping. The tested
G2 configuration sets `idx01_body_joint1` through `idx05_body_joint5` to `700.0`;
base joints are omitted. This is a separate posture cost, not a change to the
existing base/body/arm motion weights, and does not lock the waist or change
grasp, collision, or one-degree acceptance checks.

Posture tuning used two development examples (storagefurniture088 and
refrigerator025). The subsequent 20-asset floor-scene paired evaluation froze
both controllers and all physical inputs before its 40 runs: the pinned GitHub
`51a07aec` baseline with acceptance-only one-degree changes passed 8/20; the
posture-enabled controller passed 19/20; there were no baseline-only successes.
No controller tuning occurred within that evaluation. These are descriptive
results for those scenes and grasp poses, not a guarantee for new poses/assets.
Earlier successful cases were additionally replanned from captured inputs;
that check was not a repeat of their native simulations.

Keep the existing Mission Blueprint and `revolute_door` API. In the existing
`wholebody_qp` profile, set `full_trajectory_duration_s: 20.0` and
`full_trajectory_knots: 61`; keep `pipelined_execution: false`,
`continuation_horizon_s: 0.0`, and `velocity_smoothing_scale: 1.0`.
The duration defaults to `0.0`, so existing configurations retain their execution
mode. This mode requires a single retained grasp without handoff or secondary EE.

Dense playback validation prepares one context per captured scene. Frozen obstacle
objects, bounds, collision pairs and contact permissions are reused; each sample
updates only the exact hinge poses of door parts. All playback samples, native
distance checks and rejection thresholds remain in force. The context is
discarded after planning and is never reused across captures.

During continuous execution, the retained-grasp monitor projects each fresh
coherent capture to a distinct `SingleGraspObservation`, materializing only the
selected contact geometry. Catalogue, robot alignment, scene pose/twist and
grasp-state checks remain active; planning and terminal control still use
the complete `WholeBodyState` scene. Monitoring frequency is unchanged.

All path knots are optimized together. Native distance inequalities and
horizontal base/door support envelopes guide avoidance; dense native 3-D sampled
validation remains mandatory. The main trajectory is submitted continuously.
The endpoint is held first, with up to two additional seconds of measured dwell
when the angle is in band. If needed, bounded terminal QP feedback follows,
within a ten-second additional terminal budget. Online grasp failures cancel and
drain the active submission. This is a global path with optional terminal feedback.

Measured completion uses a **one-degree angle tolerance**, unchanged grasp/contact
checks, and the original narrow stationary window of at least `max(0.5, 5*dt)`
seconds with three fresh samples. The same angle band is used by the single-grasp
comparison controller. A numerical iteration-budget plateau may proceed to the
unchanged final trajectory checks; it is not evidence of physical infeasibility.

The public Motion API is unchanged, but enabling this mode requires the profile
settings above. Default `velocity_smoothing_scale: 1.0` omits the extension keyword
and works with standard WholeBodyQP 0.2.2. Non-default values require a QP build
supporting that parameter and are rejected by standard builds. The experimental
pose-validation cache is not required for correctness; wall-clock performance
may differ. Single-grasp tracking uses the one-degree acceptance band; other door
modes retain their 0.005-radian detector tolerance. Sampled checks do not certify
continuous collision freedom or planning completeness.

Explicit short QP contact exits on custom PoseMotion are described in
[contact-exit motion](docs/reference/contact-exit-motion.md).
