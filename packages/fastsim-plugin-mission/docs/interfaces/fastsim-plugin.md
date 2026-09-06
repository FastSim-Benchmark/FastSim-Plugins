# FastSim Mission public interface

This document is the authoritative integration contract for version `0.1.17`.
Older ADRs and internal runtime documents describe imported implementation
history; they do not add public FastSim fields or compatibility paths.

## Identity and discovery

| Contract | Value |
| --- | --- |
| Distribution | `fastsim-plugin-mission==0.1.17` |
| Component | `plugin://fastsim/mission@0.1.17` |
| Component schema | `fastsim-component/2` |
| Runtime API | `fastsim-plugin-runtime/1` |
| Component entry point | `fastsim.mission -> fastsim_plugin_mission.catalog:component_index` |
| Factory entry point | `fastsim.mission -> fastsim_plugin_mission.factory:plugin_factory` |
| Lifecycle | `prepare/start/stop/close` |

The catalog requires `scene` and `behavior`, rejects `evaluation`, accepts
dynamic robot/articulation bindings, and requires these public services:
`control`, `control.targets`, `event.publish`, `run.lifecycle`, and
`scenario.read`. It declares `fluid.emitters`, `planning.capture`,
`scene.command`, and `visualization` as optional at the static catalog boundary. The runtime
requests planning capture when `config.world_capture.enabled` is true, when an
admitted Motion names `solver_profile`, or when the Task has an attachment or
FluidMotion. Profiled navigation and cuRobo arm captures, plus attachment
verification, are collision-aware. A profiled Lula PoseMotion and a FluidMotion
require only a fresh static identity/frame capture; FluidMotion uses
the internal target derived from the required preceding `fill` Pose rather than
an authored FluidMotion arm.
`scene.command` is required only for Tasks with attach/detach tails, while
profiled cuRobo arm motions require `visualization`; a missing conditional
service fails `prepare`. A FluidMotion always requires a static planning
capture for its source identity and frame, without receiver or geometry
validation. Its required explicit renderer conditionally selects
`fluid.emitters` for `particle_emitter` or `visualization` for
`visualization_overlay`; no fallback renderer is inferred during `prepare`.

Mission publishes bounded `mission.motion.*`, `mission.capture.completed`,
`mission.navigation.*`, and terminal Mission events. It submits exactly one idempotent
`RunCompletionRequest` through `run.lifecycle`: `succeeded / MISSION_COMPLETED`
after all Actions and cleanup succeed, `failed / MISSION_FAILED` after an
execution or cleanup failure, or `cancelled / MISSION_CANCELLED` after managed
cancellation. The Core receipt decides whether Mission won the Run completion
race.

## Scenario input

The only accepted `behavior` value is:

```yaml
behavior:
  task:
    schema: mission-blueprint/3
    name: mission
    entry: action_name
    action_name:
      kind: action
      action:
        name: action_name
        type: grasp
        robot: binding_role
        motions:
          close:
            kind: joints
            arm: resource_group
            joints:
              joint1: 0.0
```

`task` is a flat `mission-blueprint/3` graph. There is no `actions` property at this
FastSim boundary. The adapter assigns the local plugin instance as the internal
execution name and supplies fixed safe policy defaults; user-authored legacy
Task envelope fields are not accepted.

## Runtime path

During `prepare`, Mission validates the exact `PluginBinding`, Scenario
identity, locked `scene` and `behavior`, target grant, command-space identity,
authored joint names, a unique convergent hold-capable controller,
direct-navigation embedded-base declaration, and—on the default direct
path—complete initial positions for each used target group. A profiled
Navigation Motion must select an existing `config.solvers` declaration with
role `navigation` and backend `fastsim_navigation`. A profiled Joint/Pose Motion
must select role `arm`; cuRobo accepts Joint and Pose Motion, while Lula accepts
Pose Motion only. The selected arm's granted control-joint tuple must exactly
match the backend's active-joint layout. cuRobo additionally closes its model
axes and frozen carrier contract. Pose Motion uses an admitted frozen pose
candidate set. Attachment object aliases are resolved against the locked
Scenario during this phase. Mission prepares one Task-owned `UniSolverSession`; it still
captures no live state during `prepare`. When world capture is enabled, a
solver is selected, or attachment verification is required, locked initial
joint positions are not required because execution starts from captured live
physical state.

During `start`, one Host-owned task executes Action and Motion recipe order.
Mission seeds each used target from the locked Scenario pose and
`initial_state.joints`; only postprocessed segments advance that state.
Joint Motion fills omitted joints from that state. Navigation Motion maps its
absolute world `x/y/yaw` goal from the locked entity SE(2) origin to the
`(m, m, rad)` embedded-base joints; this is a direct segment, not
obstacle-aware planning, when it omits `solver_profile`. Mission then obtains an
authoritative committed `ControlContext` from `ScopedControlSession.observe`
and submits a bounded two-frame
`joint.position@1` chunk through that same scoped session. The session context,
dependency, and observation reference provide control admission authority.
Every chunk uses `CONTROLLER_DONE`; a non-convergent controller is rejected at
prepare and a non-success or non-convergence terminal result fails the plugin.
The final observation is retained as postprocess evidence before
`mission.motion.completed` is published. FluidMotion submits no control chunk;
it completes only after fresh source identity/frame capture and bounded renderer
settlement succeed. Once every Motion succeeds, Mission
closes its control resources, publishes `mission.completed`, and only then
requests successful Run completion. Failure and cancellation likewise publish
their terminal event before requesting the matching Run outcome. `stop` and
`close` cancel outstanding work, coordinate solver cancellation, and close the
scoped control and solver sessions idempotently.

With `world_capture.enabled: true`, each direct Motion instead acquires one coherent
public planning capture through `fastsim.plugins.easy.PluginClient`. Mission
reads live target joints, entity/link/articulation state, and frame transforms.
`world_capture.geometry: true` selects a collision-aware capture, reads geometry
transforms, batch-resolves advertised resources through the capture lease, and
verifies bounded canonical bytes against their schema, size, and SHA-256.
`PluginClient` revalidates the same
capture and supplies the planning submission handle to control. After
controller convergence, Mission acquires a second static capture, verifies the
observed positions against `postprocess.position_tolerance_m` and
`postprocess.position_tolerance_rad`, and commits those observed positions as
the next Motion's state. A reset or
world change returns a typed failure and no stale result is retried. Motions
remain direct joint Motions; this path is acceptance wiring, not a mock solver.

For every Navigation Motion with `solver_profile`, Mission forces the same
public capture with `geometry: true`, independently of `world_capture` config.
The capture is one coherent authority for live joints, scene state, frames,
collision catalog, world transforms, attachment state, and digest-pinned mesh
resources. Mission uses FastSim `0.1.0a20`'s public batch resolve/read contract,
then privately derives mesh bounds from the verified canonical bytes; the
catalog and YAML carry no `local_bounds` field. Mission selects
actual `collision` entries whose collision filters
interact with the moving geometry. The target robot and transitively attached
payload entities are excluded from obstacles and projected from their actual
primitive or mesh colliders into a conservative robot-local
`MultiPolygonFootprint`. Mission derives the moving assembly's world-Z interval,
adds the fixed 0.1 mm lower contact epsilon and 5 cm upper allowance, and
rasterizes only obstacles with strict positive vertical overlap into a bounded
world-frame `NavigationCostmap`. Unsupported, incomplete, stale, or
digest-invalid geometry fails closed.

Verified rigid mesh bytes are retained only in a fixed-size, digest-keyed raw
payload LRU; expanded Python meshes are attempt-local. FastSim a20 still
publishes the complete coherent catalog, transforms, references, and dynamic
state on every capture. The separate public `scene.geometry@2` service supports
ID-scoped transform reads and bounded deltas, but this navigation path does not
request it. Mission consumes captured facts by ID, and a cache hit reuses immutable
shape bytes instead of resolving the provider resource again. Planning catalog
geometry is already effective physical geometry, including provider-applied
entity-root scale in collider scale, local translation, and compound offsets;
Mission forwards it unchanged instead of applying the locked scale twice. This
contract and the cache are internal runtime policy, not additional plugin or
solver configuration.

Mission applies that immutable context to the selected UniSolver backend and
calls the native FastSim-Navigation Hybrid A* implementation. The resulting
world-frame `NavigationPath` is converted back to the manifest-declared
embedded-base joint coordinates and time-parameterized as a bounded multi-frame
`ControlTrack`. Full FastSim transforms use `quat_xyzw`; yaw conversion is
normalized in SE(2). Before requesting fresh `C1`, Mission atomically writes
each attempt's debug PNG to
`<tempdir>/fastsim-navigation-debug/<sha256(run_id)[:16]>/mission-navigation-ordinal-<ordinal:08d>-attempt-<attempt:04d>.png`
and publishes `mission.navigation.debug.attempt` with `final: false`. Successful
submission publishes `mission.navigation.debug` for the same file with
`final: true`; stale attempt files remain addressable rather than being
overwritten. Black cells are lethal obstacles, while cyan outlines are sampled
robot footprints along the path. Embedded PNG metadata records the costmap
origin, resolution, width, and height.

After the plan is built, Mission closes `C0`, captures a fresh collision-aware
handoff source (`C1`), and immediately calls the public standard strict
revalidation operation. Its public revalidation lease supplies the validated
`C2` capture and one-shot `PlanningSubmissionHandle`. Mission re-anchors from
`C2`, validates the path against the original `C0` costmap, and uses its cache
plus the `C2` public batch lease for a focused `C0`-to-`C2` delta check. Current
evidence is sealed into an exact `ControlChunk` bound to the revalidation
dependency/observation and submitted directly through the public scoped control
session with the one-shot handle. Navigation uses no private Easy method.
Strict or authority freshness reacquires `C1`/`C2` within a bounded same-plan
retry; only focused stale evidence rebuilds from a new `C0`. Other failures fail
closed.

For a profiled cuRobo `JointMotion` or `PoseMotion`, Mission applies the same
central capture to its Task-owned `CollisionWorld`, `RobotRootState`, and
`RobotAttachmentState`. A PoseMotion target resolves its frozen root candidate's
`world`, `robot`, `object`, `object_link`, or `ee` frame from live facts, then
evaluates every named `trans` relation in order. Attachment relations use only
the captured `parent_T_child`; the calculation does not read the object's current
world pose. After fixed alignment acceptance, a
stationary result is recorded without control. A non-stationary trajectory is
strictly revalidated and lowered to an exact multi-frame arm `ControlChunk`
bound to the one-shot planning submission handle; control must converge before
postprocessing succeeds. Solver carrier axes stay frozen and are never placed
in the physical control chunk.

For a profiled Lula `PoseMotion`, Mission takes one coherent static capture,
resolves the configured entity or live-link robot root and the selected pose
candidate into that root frame, and calls
`LulaTaskSpaceTrajectoryGenerator`. The backend produces a time-parameterized
linear task-space path from the exact captured arm state under its configured
c-space velocity, acceleration, and jerk limits. Mission uniformly samples
that native trajectory, validates its joint layout, start state, endpoint, and
command rate, then submits the samples through public bounded joint control.
This path neither captures collision geometry nor claims collision checking;
collision exclusions are rejected rather than ignored.

An authored attachment is a post-Motion success condition. Mission resolves
its object through the locked Scenario alias map, invokes the granted public
`scene.command` attach/detach operation with deterministic IDs, then requires a
newer coherent capture whose scene and collision-geometry attachment records
close exactly. This physical record becomes the sole input to the next solver
capture. For cuRobo, one attached payload is removed from environment obstacles
and represented through the public sphere fitter and attachment manager. The
default explicit budget/capacity is 16; the fitter may return fewer spheres.
Fit metrics are preserved as evidence without a full-coverage gate, while an
invalid set or actual count above capacity fails closed without truncation.

A `fill` Action owns the exact
`pose:pre_fill? -> pose:fill -> fluid:dispense -> pose:retreat?` recipe. The
required `fill` Pose remains the positioning command. The required `dispense`
FluidMotion carries flat `verification`, `renderer`, and
renderer-specific fields alongside `kind: fluid`; it has no `arm`,
`solver_profile`, or `attachment`, and the closed codec rejects all three
fields. The adapter derives its internal capture target from the arm-bearing
required `fill` Pose.
When `dispense` is reached after the `fill` Pose settles, Mission obtains a
fresh static capture that validates only the authored source identity and
frame. FluidMotion declares emission; it does not identify a receiver or
guarantee a landing point, container association, or received volume. The old
`receiver` field is outside the closed schema and is rejected.

For `particle_emitter`, the FluidMotion contains only `fluid` and `emitter`
effect references after the common `verification` and `renderer` fields.
Mission resolves the outlet source and physical parameters from the locked
`scenario.scene.fluids.<fluid>.emitters.<emitter>` declaration during
`prepare`. It admits only a disabled manual emitter without a reservoir, using
the millilitre-rate representation and exactly one finite volume, duration, or
particle limit. The declaration's `bind` identifies the emitter outlet source,
not a receiver. The FluidMotion `emitter` value is this declaration's ID, not a
trigger time. The declaration remains `trigger.mode: manual` and disabled;
reaching `dispense` causes Mission to call `set_enabled(true)`. A time-bounded
emission uses the declaration's `limit.duration_s`; volume and particle limits
are the other admitted mutually exclusive bounds. Core creates that emitter at
generation start; Mission uses the
public `fluid.emitters` status/set-enabled operations, never `start`, and
requires zero-counter `PAUSED` state on first adoption. Failure first pauses
the verified emitter for retry; stop is only secondary containment if it
remains flowing. In contrast, `visualization_overlay` accepts only volume or
duration, retains its inline source parameters, treats `fluid` as a semantic
label, and does not resolve a Scenario fluid alias or call
`fluid.emitters`. It rejects source velocity inheritance, incorporates the
authored spray half-angle into a bounded lateral spread, and publishes one
bounded point stream through the public
`visualization` service, requires a complete publish receipt, holds it for the
requested duration (or `volume / rate`), and strictly clears the same
digest-keyed primitive. Cancellation and failures drain in-flight calls and
attempt clear without replacing the original exception.

`mission.liquid.requested`, `mission.liquid.started`, and
`mission.liquid.settled` cross-bind renderer/evidence mode, Mission operation
ID, Action identity/ordinal, FluidMotion identity/global ordinal, physical
emitter ID, request digest, capture generation/tick, source identity, and the
renderer-specific public receipts. They carry no receiver or attachment
identity. Overlay events state that they make no particle, reservoir, or
received-volume claim; particle-emitter events may likewise retain
`claims_received_volume: false` to state the boundary explicitly. This evidence
proves only completed emission; it never represents a landing point or measured
liquid received by a container.

## Fail-closed capability table

| Mission feature | FastSim public contract | Status |
| --- | --- | --- |
| Direct joint target | locked initial state + scoped control context + `joint.position@1` | Implemented |
| Direct navigation target | locked entity pose + manifest-declared holonomic embedded base + `joint.position@1` | Implemented |
| Live coherent state for direct Motion | optional `planning.capture` + public `PluginClient` revalidation | Implemented, opt-in |
| Motion completion | `CONTROLLER_DONE` + final observation + bounded postprocess | Implemented, required |
| Collision publication/resource integrity | collision-aware capture + bounded resource lease reads + SHA-256 | Implemented; opt-in for direct Motion, required for profiled navigation, cuRobo, and attachment-aware Motion |
| Profiled pose/EE target | frozen pose candidates + coherent frame closure + cuRobo v2 collision-aware plan or Lula task-space trajectory + sealed arm submission | Implemented |
| Profiled native navigation path | forced collision-aware `planning.capture` + Mission projection + `fastsim_navigation` + multi-frame `ControlTrack` + revalidation | Implemented |
| Mission-owned arm trajectory | standard strict revalidation + one-shot planning submission handle + scoped `ControlChunk` | Implemented |
| Attachment mutation | optional public `scene.command` + authoritative post-command capture | Implemented |
| Visual-only FluidMotion emission | explicit `fluid.emitters` or `visualization` renderer + fresh static source identity/frame capture + bounded terminal receipts | Implemented |
| General external planned trajectory | no public planner discovery/locked planner grant | Rejected |
| Snapshot retry/rollback | no public plugin checkpoint/restore service | Rejected |
| Core-granted external Task/pose resource | no general resource grant for this plugin | Not accepted |
| Object binding | dynamic plugin bindings allow only robot/articulation | Not accepted |

No internal Core object, backend SDK, repository path, manual factory
registration, or source patch is used to bypass a missing contract.
