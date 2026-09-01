# Architecture overview

The FastSim Mission Plugin is the target deployment composition root.
Mission Task and its nested UniSolver are implementation layers behind that
boundary; the official SDK binding is still pending:

```text
FastSim Plugin Host
        |
        | target SDK services / sessions / lifecycle
        v
scenario.adapters  (the only SDK-facing layer)
        |
        | project-owned AdapterPorts and frozen values
        v
ScenarioRuntimeStore
        |
        | physical model + exact PhysicalRobotSnapshot
        |
        v
AsyncTaskRuntime ---- PlannerPort / Task-owned Planning View
        |                  | compile / project / restore
        v                  | (request-local physical context)
fastsim_plugin_mission.task                   v
Task / Action / Motion     fastsim_plugin_mission.task.unisolver ----> solver backends
retry / rollback / trace          ordinary root, joints, world,
        |                         goal, and constraints only
        |
        +---- restored physical trajectory ----> atomic admission / control
```

`ScenarioPlugin` compiles private configuration into an authenticated
`FrozenPluginPlan`, validates the granted command groups and Observation
channels during the current compatibility `prepare`, and runs one
`AsyncTaskRuntime`. The runtime's only live-world dependency is the
project-owned `ScenarioRuntimeStore`; `PlannerPort` is its separate planning
dependency. The store captures revisioned Observation and Geometry values,
resolves poses, owns the Geometry cache and active control receipt, and exposes
typed recovery operations. The runtime never receives an SDK client, owns a
simulator, or advances simulation.

For robot planning, the adapter/store boundary publishes physical facts rather
than a solver-normalized robot. The authored binding names a stable
`reference_link`; carrier joints and their ordering are derived from the locked
physical model. The Task-owned Planning View projects one exact physical
snapshot into an ordinary solver root and joint state, keeps its inverse basis
in an immutable request-local context, and restores the returned solver
trajectory before control submission. UniSolver and its backends never receive
the reference link, carrier kind, virtual-root convention, or restoration
context.

The first implemented carrier policy is `frozen`. The pure projection layer
also defines and verifies SE(2) restoration and continuous-yaw handling, but
`planned` carrier execution remains capability-gated until one control
operation can atomically acquire and submit synchronized base and arm tracks.
Product SE(2) bindings also remain disabled until binding admission can prove
that rebasing preserves the carrier prefix and collision geometry; this
metadata is intentionally not guessed by the pure topology compiler. The
middle-owned `TaskProjectionSafetyEvidenceProvider` must return a fully
digest-bound attestation; Task does not accept an author-provided proof. Every
projected binding, including identity, also requires
`ProjectedMotionAdmissionPort`, which atomically revalidates the current
provenance, holds the carrier, and submits the restored motion. cuRobo can
publish a verified root-only model descriptor when
`CuroboConfig.publish_model_descriptor=True`; the default publishes none, and
Lula has no provider. No product evidence/admission implementation is wired,
so this generic projected product path remains closed. The separate Mission
Lula profile path uses a coherent static capture and an exact live-link root;
it does not claim physical-model projection or collision-aware admission. The
current Scenario intent codec explicitly rejects physical trajectory provenance.

`ObservationAdapterPort`, `GeometryAdapterPort`, `ControlAdapterPort`,
`RecoveryAdapterPort`, and `PoseResolutionAdapterPort` belong at the adapter or
storage-driver boundary. A future official SDK adapter will implement those
translations. The old `ControlChunk`, `ControlTicket`, `ControlResult`, and
`PluginRuntimeContext` names remain only as `scenario-internal/0.1`,
non-wire-compatible aliases. Unresolved lifecycle, manifest, control-query,
attachment, and recovery mappings are recorded centrally and fail closed.

`fastsim_plugin_mission.task` remains simulator-independent and deterministic. Its synchronous
`SimulatorPort` path is retained as an internal adapter/test seam, not the
FastSim deployment contract. UniSolver is a private submodule at
`fastsim_plugin_mission.task.unisolver` and receives only frozen, revisioned planning values pushed
by Task.

See the [system boundary](../interfaces/system-boundary.md), the
[FastSim Plugin contract](../interfaces/fastsim-plugin.md),
[ADR 0004](adr/0004-fastsim-plugin-composition.md),
[ADR 0005](adr/0005-fastsim-geometry-snapshots.md),
[ADR 0007](adr/0007-fastsim-adapter-storage-boundary.md), and
[ADR 0008](adr/0008-physical-planning-view-projection.md).
