# System boundary

This document is the top-level contract for adapting FastSim Mission to the
FastSim Plugin runtime. The project-owned runtime boundary is implemented; the
official FastSim SDK binding, target manifest, and target lifecycle wrapper are
not yet claimed as complete.

## Supported entry points

- The current compatibility manifest is
  [`fastsim-plugin.yaml`](../../fastsim-plugin.yaml), whose entry point is
  `scenario.plugin:ScenarioPlugin`.
- `ScenarioPlugin.compile/prepare/run/stop` is a single-use internal execution
  lifecycle retained behind the future SDK adapter. It is not the target
  `prepare/start/stop/close` lifecycle.
- Plugin-private configuration is validated by
  [`schemas/config.schema.json`](../../schemas/config.schema.json).
- `ruletask` is the complete Task implementation. `ruletask.unisolver` is its
  private solver submodule; no root-level `unisolver` or `agent` package exists.

## Fixed dependency direction

```text
FastSim SDK objects and capabilities
              |
              v
scenario.adapters  ->  project-owned AdapterPorts
              |
              v
ScenarioRuntimeStore  ->  AsyncTaskRuntime  ->  ruletask
                                      |
                                      +---- PlannerPort
```

Only `scenario.adapters` may import FastSim or retain SDK contexts, service
wrappers, sessions, submissions, subscriptions, and leases. Adapter results
are converted to project-owned frozen values and typed `Result` branches before
they cross inward. `AsyncTaskRuntime` accepts only `ScenarioRuntimeStore` plus
`PlannerPort`; it does not receive Observation, Geometry, Control, recovery, or
pose clients.

## Compile and Lock contract

`ScenarioPlugin.compile(config, context)` uses the project-owned
`CompileStorage` protocol to decode private configuration, load and admit one
Task, resolve project identities, lock Planner dependencies, check current
capability gates, and return `Result[FrozenPluginPlan, PluginCompileError]`.
`PluginCompileContext` remains a legacy alias for `CompileStorage`; neither name
is a FastSim SDK context.

The current gates cover snapshot/restore, attachment commands, absolute
end-effector pose commands, direct navigation goals, and planned navigation
paths. They protect the compatibility execution path but do not replace
FastSim's future feature negotiation or resource grants.

`plugin_plan_to_dict` materializes local and remote pose candidates into the
private lock. `plugin_plan_from_dict` strictly authenticates the plan without
re-reading mutable resources. `FrozenPluginPlan` is a Scenario-private plan,
not a FastSim `ExecutionPlan`, `PluginBinding`, or run lock. The future adapter
must cross-check it against platform authority before acquiring live resources.

## Prepare and adapter contract

The current compatibility `prepare` authenticates the private plan and checks
granted command groups and Observation channels. It receives a `PlannerPort`
and a `PoseResolutionAdapterPort` but sends no control. At `run`, the legacy
runtime context is immediately quarantined by `scenario.adapters` and converted
to one episode-scoped `ServiceBackedRuntimeStore`.

`ObservationAdapterPort`, `GeometryAdapterPort`, `ControlAdapterPort`,
`RecoveryAdapterPort`, and `PoseResolutionAdapterPort` are storage-driver seams.
They are not FastSim wire protocols and must not be injected into
`AsyncTaskRuntime`. Session authorization, target descriptors, resource grants,
and backend capabilities remain FastSim-owned and cannot be granted by private
Plugin configuration.

## Runtime storage contract

`ScenarioRuntimeStore` is the internal runtime's only live-world boundary. It:

- returns a validated `ObservationSnapshot` and optional exact-revision
  `GeometryPlanningSnapshot` together through `RuntimeCaptureRequest`;
- resolves dynamic poses against that same `RuntimeCapture`;
- accepts project-owned `ScenarioMotionIntent` values and returns
  `ExecutionReceipt` and terminal `MotionExecutionOutcome` values;
- owns the immutable static Geometry cache, active receipt, in-flight
  submission state, and cancellation reconciliation state; and
- creates and restores project-owned `ScenarioCheckpoint` values.

The store validates Observation identity, reset generation, world revision,
Geometry model/state completeness, and footprint projection before a profiled
Motion reaches control submission. Direct Motions do not request Geometry. A
generation change terminates the episode-scoped store and clears derived cache
state; transparent continuation across Reset is not implemented.

The store rejects `accepted`, `queued`, and `running` as non-terminal wait
outcomes. A legacy cancel acknowledgement does not prove terminal execution
state, because the legacy control port has no authoritative query operation.
The receipt remains unresolved and stop returns a typed error with
`reconcile_required=True`. A submit/stop race is likewise reported as
unresolved rather than as successful cleanup.

## Physical facts and Planning View contract

The simulator side publishes only concrete physical facts. Its immutable
`PhysicalRobotModel` identifies the model by revision and digest and describes
the native root link, link tree, and scalar joints: stable identity,
parent/child links, kind, axis and origin, limits, neutral value, and whether a
periodic coordinate is wrapped or unbounded. An atomic
`PhysicalRobotSnapshot` identifies the Observation, generation, world and
simulation revisions, and timestamp. Each `PhysicalRobotState` then carries
the robot instance and model token, state revision, controller epoch, native
root world pose, complete movable-joint observation, and requested link world
poses.

These values do not contain a virtual root, solver-normalized joints, a yaw
branch, or a solver model. The minimum authored planning semantic is one stable
`reference_link` for the robot/solver binding. `carrier_mode` is a separate
planning and execution policy (`frozen` or `planned`), not a simulator fact.
The middle layer derives the unique native-root-to-reference-link carrier path
from the locked model. It does not infer semantics from robot or joint names,
and an unknown link, ambiguous or unsupported topology, digest mismatch, or
unattested carrier-prefix/collision preservation is a typed rejection, never
an identity fallback. Attachment state is authenticated separately in the
planning-environment digest.

The solver binding separately provides an expected
`TaskSolverModelDescriptor` lock with solver model ID/digest, compatible
physical digest, solver root, joint layout, and neutral reference-link
transforms. The loaded backend publishes the authoritative
`ArmSolverModelDescriptor`; prepare requires the lock to match its actual
identity, root, layout, links, and transforms. These are solver facts, not
additional fields in the minimal `ProjectionDefinition`.

The physical native root and solver root may differ because the selected
backend-published neutral reference transform defines their relationship.
Every solver layout name must still be the same stable physical joint ID;
joint-name remapping is not supported. Planned-carrier bindings remain rejected
by the Task integration.

For each request, the Task-owned Planning View uses the exact physical
snapshot to construct an ordinary solver state. With reference link `L`, solver
root `S`, observed `T_WL`, and neutral solver transform `T_SL(qn)`, the supplied
root is:

```text
T_WS* = T_WL * inverse(T_SL(qn))
```

Carrier coordinates are neutralized to `qn`; non-carrier coordinates, goals,
and collision objects preserve their existing semantics and world frame. The
solver receives only its normal `JointState`, `RobotRootState`, world, goal,
and constraints. It does not receive `reference_link`, projection kind, SE(2)
encoding, or a restoration token.

Projection also returns an immutable, request-local context containing the
robot/model/spec identities, exact revision and epoch basis, physical and
solver layouts, captured and neutral carrier coordinates, virtual root, yaw
branch, and projected-input digest. Restoration pairs only the matching solver
result with that context. A stale revision, reset/respawn/model change, layout
change, partial carrier group, or digest mismatch fails before control; the
middle layer never repairs an old result with a new observation.

The restored command trajectory carries `PhysicalTrajectoryProvenance` with
that exact observation/generation/world/simulation/controller basis, timestamp,
planning sequence and environment digest, physical/solver model digests,
projection/input/context digests, reference link, carrier-joint IDs, captured
carrier position, world frame, and captured native root. The atomic
`ProjectedMotionAdmissionPort` must revalidate all of those values against the
current basis, acquire and retain the frozen carrier hold through terminal
result or cancellation, and submit the restored motion. A missing port or
typed admission error fails closed. The Scenario intent codec does not
implement this gate and explicitly rejects physical provenance.

Multiple robot constructions share this one surface. Binding selection is
explicit in robot instance, physical-model token/digest, solver-model digest,
and solver profile; it never branches on a robot name. An immutable compiled
spec may be cached by those model identities, but every request gets a separate
context and a stateful solver session remains isolated to its bound robot/model
combination. Selecting the native root yields identity; selecting a validated
planar downstream link yields SE(2).

The repository provides the validated physical DTOs and the pure
compile/project/restore core. The legacy `TaskPlanningSnapshot` route, in which
an adapter already supplies a solver-ready `ArmPlanningContext`, remains a
migration seam. A binding that opts into Planning View projection must use the
physical-snapshot route and must not fall back to the legacy route.

Two integration checks intentionally remain outside that pure core. First, for
a non-identity binding a separately supplied
`TaskProjectionSafetyEvidenceProvider` must return a fully matching,
digest-bound attestation whose `carrier_prefix_preserved` and
`collision_geometry_preserved` fields are both strictly true. Neither proof can
come from `TaskProjectionBinding`; an author cannot enable projection with a
boolean. Every projected binding, including identity, also requires the
simulator's atomic admission port. cuRobo publishes an actual root-only
descriptor only with `CuroboConfig.publish_model_descriptor=True`; its default
publishes none, and Lula has no provider. No product evidence/admission
implementation is wired, so the projected product path remains closed. Second,
the Planner bridge must
project carrier-target intent through the same anchor before planned execution
can open. The current core accepts a request-local periodic lift and verifies
returned winding, but it does not by itself rewrite a Task pose or joint goal.
These are explicit fail-closed integration requirements, not solver
workarounds.

The first implementation slice supports identity and `frozen` projection.
World-frame pose goals and the collision world stay unchanged; a joint target
that names a frozen carrier coordinate is rejected because that carrier is not
part of the executable command layout. The solver locks or excludes the
complete carrier group, restoration holds the captured physical carrier
coordinates with zero derivatives. Projection requires every carrier velocity and
acceleration to be explicitly observed at zero; missing derivatives fail with
`CARRIER_NOT_SETTLED`. At submission the admission port atomically revalidates
the current basis, owns the hold, and submits; configuration does not stand in
for that operation. The projection core can represent and test `planned` SE(2)
restoration, but Task always rejects planned execution before solving because
synchronized timestamps, atomic base/arm acquisition and submission, and
all-or-nothing cancellation are not yet implemented.

Continuous yaw stays on one request-local real-valued lift. Ordinary pose goals
must choose the shortest signed angular difference with a deterministic
half-turn tie-break when the Planner bridge admits them; full turns require
explicit winding intent. Solver points are unwrapped sequentially against the
preceding point and are never independently
wrapped to `[-pi, pi)`. Ambiguous wrapped input, unexpected near-`2*pi` jumps,
or physical position/derivative limit violations fail closed.

## Legacy names and compatibility status

`ControlChunk`, `ControlTicket`, `ControlResult`, `ControlClient`,
`GeometryClient`, and `PluginRuntimeContext` are aliases retained for
`scenario-internal/0.1` consumers. They are explicitly legacy,
non-wire-compatible, and not substitutable for same-named FastSim SDK types.
Preferred project names are `ScenarioMotionIntent`, `ExecutionReceipt`,
`MotionExecutionOutcome`, the `*AdapterPort` protocols, and
`ScenarioRuntimeStore`. `build_motion_intent` is the preferred pure encoder;
`encode_control_chunk` is the legacy alias.

`ACTIVE_COMPATIBILITY` centrally records the remaining target-contract work.
Official SDK binding; control target/admission/query semantics; attachment and
recovery ownership; service version negotiation; reset/revoke handling;
`behavior`/`behaviour` boundary spelling; the `fastsim-component/2` manifest;
and the target `prepare/start/stop/close` lifecycle remain pending. An
unresolved, stale, lossy, or ambiguous mapping fails before control submission;
a marker never grants authority or makes an internal value wire-compatible.

## Internal RuleTask and UniSolver boundary

Task configuration, Action recipes, Motion order, pose admission, candidate
selection, retry, rollback, traces, and solver ownership remain under
`ruletask`. UniSolver receives only immutable planning values at an explicit
world revision. It never receives a FastSim context, SDK service, runtime store,
`SimulatorPort`, callback, scene handle, or implicit world-read capability.

The synchronous `SimulatorPort`, `TaskExecution`, and `TaskExecutionEngine`
APIs remain deterministic internal/test seams. They are not the FastSim
deployment contract.

## Error boundary

Every expected failure is `Ok` or a typed `Err`. Compile, plan codec, lifecycle,
runtime-store, geometry, planning, and control errors retain relevant origin,
code, operation, revision, generation, ticket, retry, and reconciliation
context. Foreign SDK or transport exceptions must be translated only inside
the future concrete adapter and must not enter Scenario runtime, RuleTask, or
UniSolver code.

## Authoritative details

- [FastSim Plugin contract](fastsim-plugin.md)
- [ADR 0007: FastSim adapter and storage boundary](../architecture/adr/0007-fastsim-adapter-storage-boundary.md)
- [ADR 0008: Physical facts and request-local Planning View projection](../architecture/adr/0008-physical-planning-view-projection.md)
- [Task symbol index](public-api.md)
- [Internal Task integration reference](integration-guide.md)
- [Nested UniSolver interface](unisolver.md)
- [Navigation interface](navigation.md)
- [Collision-world interface](collision-world.md)
