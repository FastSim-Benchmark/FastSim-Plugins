# Public API

For an end-to-end integration contract with complete configuration, port DTO
tables, adapter requirements, state/retry semantics, and troubleshooting, see
[the integration interface guide](integration-guide.md). This page is only a
compact symbol index.

The current compatibility integration starts from `scenario.ScenarioPlugin`.
The package exports the frozen private-plan compiler/codec, the project-owned
`ScenarioRuntimeStore` boundary, and frozen Observation, Geometry, intent, and
execution values. These are internal Python contracts rather than FastSim wire
DTOs. The official SDK adapter and target lifecycle remain pending. `ruletask`
exposes the stable Task domain and retained synchronous internal/test seams.
UniSolver is private at `ruletask.unisolver`; no sibling `unisolver` package or
separately supported solver-extension API exists.

## Scenario compatibility lifecycle and runtime storage

- `ScenarioPlugin.compile(config, context)` returns
  `Result[FrozenPluginPlan, PluginCompileError]`; `context` implements the
  project-owned `CompileStorage` protocol.
- `plugin_plan_to_dict` and `plugin_plan_from_dict` serialize and authenticate a
  reproducible Scenario-private plan without re-reading pose resources. That
  plan is not a FastSim `ExecutionPlan` or run lock.
- `ScenarioPlugin.prepare_with_storage(storage, plan)` is the preferred core
  preparation path. Its `ScenarioPrepareStorage` supplies only project-owned
  launch, grant, dependency, and Planner values.
- `ScenarioPlugin.prepare(context, plan)` is the legacy wrapper. After core
  preparation it retains the legacy pose adapter solely so the matching
  `run(context)` wrapper can construct a store.
- `ScenarioPlugin.run(context)` quarantines the legacy context behind one
  `ServiceBackedRuntimeStore`, then returns
  `Result[TaskExecutionResult, PluginLifecycleError]` and is single-use.
- `ScenarioPlugin.run_with_store(storage)` is the preferred project-owned core
  path used after an adapter has constructed `ScenarioRuntimeStore`.
- `ScenarioPlugin.stop(reason)` is asynchronous and idempotent.

`AsyncTaskRuntime.run(storage)` accepts only `ScenarioRuntimeStore`; the
constructor separately accepts `PlannerPort`. Its runtime must not receive any
`*AdapterPort` or legacy context. The store surface consists of:

- `RuntimeCaptureRequest`, optional `PlanningGeometryRequest`, and
  `RuntimeCapture` for validated Observation/Geometry capture;
- `resolve_pose(request, capture)` for same-capture dynamic pose resolution;
- `submit_control`, `wait_control`, and `cancel_active_control` for
  project-owned intent and reconciliation state; and
- `create_recovery_snapshot` and `restore_recovery_snapshot` for typed
  `ScenarioCheckpoint` recovery.

Preferred execution DTOs are `ScenarioMotionIntent`, the closed control command
variants, `ExecutionReceipt`, `MotionExecutionOutcome`, and
`MotionExecutionStatus`. `build_motion_intent` is the pure Motion-to-intent
mapping. See the
[Plugin contract](fastsim-plugin.md) for the complete behavior.

## Adapter and Geometry values

- `GeometryAdapterPort.snapshot(GeometrySnapshotRequest)` returns
  `Result[GeometryServiceSnapshot, RuntimeServiceError]`.
- `ObservationAdapterPort`, `GeometryAdapterPort`, `ControlAdapterPort`,
  `RecoveryAdapterPort`, and `PoseResolutionAdapterPort` are low-level driver
  seams used only under `ScenarioRuntimeStore`. Only the future
  `scenario.adapters` SDK implementation may hold FastSim capability objects.
- `GeometryEntityModel`, `GeometryLinkModel`, and `GeometryModelToken` represent
  immutable static collision geometry and cache identity.
- `GeometryEntityState` and `GeometryLinkState` represent complete live poses at
  one Observation revision.
- `GeometryModelCache` and `materialize_geometry_snapshot` strictly combine
  model deltas with live state into an immutable `GeometryPlanningSnapshot` and
  normalized `CollisionWorld`.
- `GeometryAttachment` marks an object selected by a successful attachment
  Motion as moving with the planning robot.
- `project_navigation_footprint` adds a conservative robot-local
  `MultiPolygonFootprint` for the robot plus its selected attachments. Projection
  failures are `FootprintProjectionError` values.

The planning protocol is `PlannerPort.solve_joint(request, geometry)`,
`PlannerPort.solve_ee_pose(request, geometry)`, and `PlannerPort.cancel()`.
Only project-owned frozen planning values cross into a Planner. The runtime
store, Geometry adapter, and FastSim SDK objects do not. All Geometry DTOs are
project-owned compatibility values rather than a second wire protocol.

## Physical robot and Planning View values

The root `ruletask` facade exports the physical-facts contract used by a
projected profile:

- model DTOs: `PhysicalModelToken`, `PhysicalRobotModel`,
  `PhysicalJointModel`, `PhysicalJointKind`, `PhysicalJointLimits`,
  `PhysicalJointPeriodicity`, `PhysicalJointRange`, and
  `PhysicalJointPositionReporting`;
- state DTOs: `PhysicalRobotSnapshot`, `PhysicalRobotState`,
  `PhysicalJointState`, and `PhysicalLinkPose`;
- validation results: `PhysicalKinematicsError`,
  `PhysicalKinematicsErrorCode`, `validate_physical_model_token`,
  `validate_physical_robot_model`, `validate_physical_robot_state`, and
  `validate_physical_robot_snapshot`;
- exact capture values: `TaskPhysicalPlanningSnapshotRequest`,
  `TaskPhysicalPlanningSnapshot`, and
  `TaskPhysicalPlanningSnapshotProvider`; and
- restored execution audit: `PhysicalTrajectoryProvenance`,
  `PhysicalTrajectoryProvenanceError`,
  `PhysicalTrajectoryProvenanceErrorCode`, and
  `validate_physical_trajectory_provenance`; valid provenance is carried on
  `TimedTrajectory.provenance`.

`TaskPhysicalPlanningSnapshotProvider` supplies
`physical_robot_model(robot_instance_id)` and
`physical_planning_snapshot(request)`. The latter binds one source revision to
an atomic `PhysicalRobotSnapshot`, `CollisionWorld`, attachment state, and
monotonic planning sequence. It publishes physical facts only—never a virtual
root, normalized carrier, solver layout, or yaw branch.

The public Planning View values are:

- `CarrierMode` with `FROZEN` and `PLANNED` variants;
- `ProjectionDefinition`: `reference_link` and `carrier_mode`;
- `TaskSolverReferenceLink`: `link_id` and
  `solver_root_to_link_neutral`;
- `TaskSolverModelDescriptor`: `solver_model_id`, `solver_model_sha256`,
  `physical_model_sha256`, `solver_root_link`, `joint_names`, and
  `reference_links`;
- `TaskProjectionBinding`: only `profile`, `robot`, `arm`, and `definition`;
- `TaskProjectionSafetyEvidenceRequest`, `TaskProjectionSafetyAttestation`,
  `TaskProjectionSafetyEvidenceProvider`, `TaskProjectionSafetyEvidenceError`,
  and `TaskProjectionSafetyEvidenceErrorCode` for middle-owned static proof.

`TaskProjectionBinding` is a Task composition value, not a field in the
serialized Task authoring schema. In particular, an author cannot assert a
safety capability in a binding. `ProjectionCapabilities` remains a public
low-level projection-core value with `carrier_prefix_preserved`,
`frozen_carrier_hold`, and `planned_carrier_execution`; Task derives the first
from a matching static attestation for non-identity projection and the second
from the required runtime admission authority. It never reads them from author
configuration.

The loaded arm backend is authoritative for its solver model. The
`ruletask.unisolver` package exposes:

- `ArmSolverReferenceLink`: only `link_id` and
  `solver_root_to_link_neutral`;
- `ArmSolverModelDescriptor`: `model_id`, `model_sha256`, `root_link`, ordered
  `joint_names`, `reference_links`, and `multi_robot_isolation`; and
- `ArmSolverModelDescriptorProvider.arm_model_descriptor`, queried through
  `UniSolverSession.arm_model_descriptor(key)`.

For a projected profile, `TaskSolverBackend.model` is an expected
`TaskSolverModelDescriptor` lock. Preparation requires its solver identity,
digest, root, stable joint layout, ordered reference-link list, and neutral transforms
to match the descriptor published by the loaded backend. Missing or malformed
backend descriptors fail with `arm_model_descriptor_required` or
`arm_model_descriptor_invalid`. The physical model digest must also match the
lock. Physical `native_root_link` and solver `root_link` may differ: the
backend-published neutral reference transform defines that relationship. Joint
renaming is not supported, so every solver joint-layout name must be the same
stable physical joint ID. One stateful solver key may serve multiple robot
instances only when its actual descriptor declares
`multi_robot_isolation=True`.

Static projection safety belongs to a separately supplied
`TaskProjectionSafetyEvidenceProvider`, not the solver backend or simulator.
`TaskProjectionSafetyEvidenceRequest` contains `profile`, `robot_instance_id`,
`arm`, `physical_model_sha256`, `solver_model_id`, `solver_model_sha256`,
`reference_link`, `carrier_joint_ids`, and `projection_spec_digest`.
`TaskProjectionSafetyAttestation` repeats that exact identity and adds strict
`carrier_prefix_preserved=True` and
`collision_geometry_preserved=True`. For a non-identity binding,
`projection_safety_evidence(request)` must return a fully matching attestation.
The provider's typed error codes are
`not_available`, `invalid_request`, and `evidence_generation_failed`. Identity
skips this static attestation.

Every projected binding, including identity, requires the simulator to
implement `ProjectedMotionAdmissionPort`. A frozen carrier's physical velocity
and acceleration must both be explicitly observed at zero before solving. At
submission, `submit_projected_motion(command)` atomically validates provenance against the
current observation, generation, world/simulation/model/controller and
planning-environment basis (including attachments), acquires and retains the
carrier hold through terminal result or cancellation, and submits the motion.
Rejections return `ProjectedMotionAdmissionError` with a
`ProjectedMotionAdmissionErrorCode`: `invalid_provenance`, `stale_basis`,
`model_changed`, `world_changed`, `attachments_changed`,
`controller_changed`, `hold_unavailable`, or `authority_revoked`. Normal
binding preparation rejects a missing port before solving; the Engine's
defensive submission guard reports `PROJECTED_MOTION_ADMISSION_REQUIRED` if a
provenance-bearing trajectory nevertheless reaches it without the port.
`PLANNED` is always rejected during binding preparation until coordinated
atomic base-and-arm control is implemented.

cuRobo implements `ArmSolverModelDescriptorProvider` only when
`CuroboConfig.publish_model_descriptor=True`. That explicit opt-in loads the
actual native model at construction, freezes a deterministic digest, actual
base root, and active-joint layout, publishes only the root as an identity
reference, and reuses the same native configuration for later Motion/IK/MPC
construction. Its ID is `curobo:<actual-base-link>:<sha-prefix>`; the digest
binds resolved configuration plus native kinematic maps/transforms, limits,
cspace/locked state, and link spheres, and `multi_robot_isolation=False`. The
default `False` preserves lazy loading and exposes no descriptor. Lula has no
provider. A cuRobo selected reference must equal its actual solver root;
downstream neutral-FK references are not published. No product safety-evidence
or projected-admission implementation is wired yet, so the projected product
path still fails closed. Identity/frozen execution is available only to
integrations that provide the applicable descriptor, evidence, and admission
contracts.

A projected profile never falls back to `TaskPlanningSnapshotProvider`.
Successful restoration adds `PhysicalTrajectoryProvenance` to
`TimedTrajectory.provenance`. It records the request/robot and exact
Observation, generation, world/simulation/controller basis; planning sequence
and planning-environment digest; physical and solver model identities;
projection/input/context digests; reference link, carrier-joint IDs, and
captured carrier position; world frame; and captured native-root pose. This is
immutable audit and downstream-validation data, not by itself proof that the
world or control authority is still current.
The Scenario intent codec does not implement the atomic gate and returns
`PHYSICAL_PROVENANCE_UNSUPPORTED` for such a trajectory.

## Result and error handling

Every fallible API returns the project-owned `Result[T, E] = Ok[T] | Err[E]`.
Callers must handle both variants with pattern matching or explicit
`isinstance` branches. The API intentionally provides no `unwrap`, `expect`,
or defaulting escape hatch.

## Configuration lifecycle

- `TaskCodec`, `load_task`, `loads_task`, `task_from_dict`: return
  `Result[TaskConfig, ConfigurationError]` while decoding JSON/YAML or
  mappings with strict unknown-field and type checks. External `motions` name
  mappings are compiled into the ActionDefinition's ordered execution tuple.
- `task_to_dict`, `dumps_task`: return `Result` containing canonical
  format-version-1 data or a typed configuration error.
- `validate_action`, `validate_task`: apply the closed Action recipe registry;
  pass `DefinitionValidationContext` for arm-joint capability checks.
- `admit_task`, `load_and_admit_task`: return
  `Result[AdmittedTask, AdmissionError | ConfigurationError]` after loading and
  freezing Task-scoped pose sources and computing binding intersections.
- `AdmittedTask.candidates_for`: returns an explicit `Result` rather than
  raising when an Action/Motion key is absent.

## Domain DTOs

- Task/Action: `TaskConfig`, `TaskPolicy`, `RetryPolicy`, `SnapshotPolicy`,
  `ActionConfig`, `ActionType`, `ActionDefinition`.
- Pose: `PoseConfig`, `PoseEntry`, `PoseSource`, `PoseFrame`, `PoseBinding`,
  `ActionSpecial`.
- Motion: `PoseMotion`, `JointMotion`, `NavigationMotion`, `NavigationPose`,
  `MotionKind`, `AttachmentConfig`,
  `AttachmentOperation`.

All canonical DTOs are frozen dataclasses. Ordered collections are tuples and
absolute joint maps are read-only mappings.

The serialized authoring form does not expose that tuple: it uses recipe-shaped
`motions` mappings, omits nested Motion `name`, and emits unused optional slots
as `null`. Every Motion body has a `kind` discriminator whose closed values are
`pose`, `joints`, and `navigation`; Motion `type` is not a supported alias. A
Motion optionally names one `solver_profile`; omission means direct Simulator
submission after any required pose resolution.

## Retained synchronous Task aggregate

`TaskExecution.create(task, simulator, solver_configuration, *,
projection_safety_evidence_provider=None)` is retained for
simulator-independent Task tests and existing internal adapters. It returns
`Result[TaskExecution, TaskExecutionError]` and establishes these ownership
rules:

- one `TaskExecution` creates and exclusively owns one `UniSolverSession`;
- the session creates exactly the configured backends and closes them in
  reverse order;
- neither callers nor Simulator adapters receive the session or a backend;
- UniSolver receives immutable planning values only and never a
  `SimulatorPort`;
- `run()` is single-use and closes the session on success, Task failure,
  cancellation, or an Engine error; `close()` is idempotent.

Its optional fourth argument, `projection_safety_evidence_provider`, is the
explicit middle-composition authority used only for non-identity static
attestations. It is never detected from `simulator`.

`TaskSolverConfiguration` contains `TaskSolverBackend` declarations,
`TaskSolverProfile` routing, and optional `TaskProjectionBinding` values. A
projected backend declaration carries the expected `TaskSolverModelDescriptor`
lock, while the loaded backend publishes the authoritative
`ArmSolverModelDescriptor`. These Task-layer composition values do not make
UniSolver a second caller-visible subsystem.

For a profiled arm Motion, the Simulator adapter also structurally implements
`TaskPlanningSnapshotProvider.planning_snapshot(revision)`. Task requires a
`TaskPlanningSnapshot` whose `source_revision` exactly equals the
`SimulatorState.revision` used by the Engine. It applies the selected immutable
`ArmPlanningContext` before every solve. A missing or mismatched snapshot fails
before command submission. This is the legacy solver-ready route. A profile
with `TaskProjectionBinding` instead requires
`TaskPhysicalPlanningSnapshotProvider`; that physical route is selected
exclusively and never falls back to the legacy provider.

Profiled navigation is currently rejected at aggregate creation rather than
encoded as virtual base joints. Non-empty attached-object planning contexts are
currently rejected by the cuRobo backend until native attachment
materialization is implemented.

## Internal synchronous Simulator boundary

`SimulatorPort` supplies state/frame resolution, submit/wait/cancel, and
create/restore snapshot operations. `MotionExecutionCommand` always contains
the original canonical Motion, its optional trajectory, and the exact state
revision used to plan it. Solver-free commands have no trajectory; a
solver-free `PoseMotion` command carries its resolved target explicitly.

The top-level facade also exports `SimulatorState`, `PoseResolutionRequest`,
`MotionHandle`, `MotionResult`, `SnapshotHandle`, `StateRevision`,
`TaskPlanningSnapshot`, `TaskPlanningSnapshotProvider`, the physical robot DTOs,
`TaskPhysicalPlanningSnapshot`, `TaskPhysicalPlanningSnapshotProvider`, and
`PhysicalTrajectoryProvenance` for downstream adapter implementations. The
facade also exports `ProjectedMotionAdmissionPort`,
`ProjectedMotionAdmissionError`, and `ProjectedMotionAdmissionErrorCode` for
atomic submission of restored physical trajectories.

Every UniSolver/Simulator exchange is mediated by Task:

```text
legacy:   Simulator -> TaskPlanningSnapshot -> Task -> UniSolverSession
projected: physical facts -> Task Planning View -> ordinary UniSolver request
           solver trajectory -> request-local restore + provenance
           -> ProjectedMotionAdmissionPort -> physical control
```

## Low-level migration API

`SolverPort` has exactly two synchronous operations:

- `solve_joint(JointSolveRequest) -> SolveResult`
- `solve_ee_pose(EEPoseSolveRequest) -> SolveResult`

Both successful operations return a `TimedTrajectory` with strictly increasing
timestamps.

`TaskExecutionEngine`, `SimulatorPort`, and direct `SolverPort` injection remain
available only for migration and focused Task testing. They are not the FastSim
deployment boundary. The asynchronous internal path uses
`ScenarioRuntimeStore`; the official deployment path will add the SDK adapter
outside that store.

## Execution

- `TaskExecution.run()` returns
  `Result[TaskExecutionResult, TaskExecutionError]`; an `Ok` may contain a
  failed or cancelled Task result, while construction, lifecycle, and cleanup
  faults use `Err`.
- Low-level `TaskExecutionEngine.run()` returns
  `Result[TaskExecutionResult, EngineError]`; Task-level execution failures
  remain explicit inside a successful `TaskExecutionResult`.
- `TaskExecutionHost.start()` and `wait()` return `Result` values with
  `HostError` lifecycle variants.
- `CancellationToken` cooperatively cancels before submission or forwards a
  cancel request to an active Simulator Motion.
- `TaskExecutionResult` contains typed Action/Motion records and ordered
  `TraceEvent` entries. `execution_result_to_dict` creates a JSON-ready trace.

## Compatibility

`scenario.compat.v0_1` exports the old `ControlChunk`, `ControlTicket`,
`ControlResult`, `ControlClient`, `GeometryClient`, `PluginRuntimeContext`, and
related names with `CONTRACT_ORIGIN = "scenario-internal/0.1"` and
`WIRE_COMPATIBLE = False`. The root imports remain temporary aliases for
existing consumers; new code uses the preferred names above.

`ACTIVE_COMPATIBILITY` exposes frozen `CompatibilityStatus` records. The
official SDK binding/manifest, target lifecycle, target/resource selection,
Geometry service mapping, control admission/query/reconciliation, attachment,
recovery, Reset/revoke, and spelling conversion are still pending. Markers are
diagnostic migration metadata, not permission to execute an ambiguous mapping;
unresolved mappings fail closed.

`ruletask.compat` contains offline materializers for relative joint
deltas, approach distances, click vectors, and twist/revolute geometry. They
produce canonical DTOs before admission. The runtime package never imports the
compatibility package.
