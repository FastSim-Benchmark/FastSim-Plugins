# FastSim Mission

FastSim Mission is a Python 3.11+ plugin that turns immutable FastSim Scenario
inputs into robot Tasks and, in the future, benchmark evaluation. Its internal
`behaviour` branch executes explicit, ordered Motions; `evaluation` is reserved
for benchmark scoring. A configuration may contain either or both branches,
but evaluation execution is intentionally not implemented. The official
FastSim SDK binding and target lifecycle wrapper are still pending, so the
current entry point is an internal compatibility path rather than proof of SDK
conformance.

FastSim owns Plugin hosting, Observation and
Geometry authorization, control arbitration, safety, and backend execution. This project
owns Task, Action, Motion, planning, retry, rollback, and semantic results.

The current compatibility entry point is `scenario.plugin:ScenarioPlugin` from
[`fastsim-plugin.yaml`](fastsim-plugin.yaml). `ruletask` is the complete internal
Task implementation. UniSolver is private to RuleTask at
`ruletask.unisolver`; there is no top-level `unisolver` package or compatibility
facade.

## Product boundaries

| Boundary | Surface | Responsibility |
| --- | --- | --- |
| Target FastSim Host | SDK adapter and target `prepare/start/stop/close` lifecycle | Own platform identity, grants, sessions, control authority, and cleanup. The concrete binding is pending. |
| Legacy Plugin entry point | `ScenarioPlugin.compile/prepare/run/stop` | Run the current single-use compatibility lifecycle behind the future adapter. |
| Scenario private Config and Lock | `schemas/config.schema.json`, `plugin_plan_to_dict`, `plugin_plan_from_dict` | Strictly validate private config, lock Task/resources/dependencies, and authenticate the frozen private plan. |
| SDK adapter boundary | `scenario.adapters` and `*AdapterPort` | Be the only layer allowed to hold FastSim SDK objects and translate them to typed project-owned values. |
| Runtime storage boundary | `ScenarioRuntimeStore` | Capture observations and geometry, resolve poses, own control reconciliation, and provide recovery to the internal runtime. |
| Physical robot facts | `PhysicalRobotModel`, `PhysicalRobotSnapshot`, `TaskPhysicalPlanningSnapshotProvider` | Publish immutable model topology and exact-revision physical state without a virtual root, normalized carrier, or solver-specific value. |
| Project-owned execution values | `ScenarioMotionIntent`, `ExecutionReceipt`, `MotionExecutionOutcome` | Represent internal intent and feedback; they are not FastSim wire values. |
| RuleTask implementation and Planning View | `ruletask`, `TaskProjectionBinding` | Own Task/Action/Motion ordering and project physical facts into ordinary solver inputs, then restore the matching solver result before control. |
| Solver subsystem | `ruletask.unisolver` | Privately own configured solver backends for one Task execution; receive only ordinary root/joints/world/goals and never observe the physical projection convention or read FastSim implicitly. |

The intended SDK path is `FastSim -> adapter -> ScenarioRuntimeStore ->
AsyncTaskRuntime`. The runtime depends only on that project-owned store and
`PlannerPort`; it does not receive Observation, Geometry, Control, recovery, or
pose service clients directly. The store validates reset generation and exact
revision, owns the immutable Geometry cache and active control receipt, and
fails closed when a target SDK mapping cannot yet be reconciled. See the
[system boundary](docs/interfaces/system-boundary.md) and the
[FastSim Plugin contract](docs/interfaces/fastsim-plugin.md).

The robot-planning path is:

```text
physical facts -> Task-owned Planning View -> ordinary UniSolver request
               -> request-local restore -> physical trajectory -> control
```

The solver remains unaware of `reference_link`, carrier joints, virtual-root
rebasing, yaw lifting, and restoration provenance. The current Task integration
accepts identity and frozen-carrier bindings only. Non-identity frozen bindings
additionally require a middle-owned, digest-bound safety attestation proving
carrier-prefix and collision-geometry preservation. Every projected binding,
including identity, requires the simulator to implement
`ProjectedMotionAdmissionPort`. A frozen carrier must be observed settled
before solving; at submission that port atomically revalidates the
provenance/current basis, acquires the carrier hold, and submits the motion.
Planned-carrier
bindings are rejected until the control boundary supplies coordinated, atomic
base-and-arm execution. The current Scenario intent codec has no such admission
gate and therefore explicitly rejects trajectories carrying physical
provenance. cuRobo publishes its actual, root-only model descriptor only when
`CuroboConfig.publish_model_descriptor=True`; the default stays lazy and
publishes none. Lula has no descriptor provider. No product safety-evidence or
projected-admission implementation is wired yet, so the projected product path
still fails closed.

## Repository layout

- `scenario/`: private-plan compiler, explicit SDK adapter seam, episode-scoped
  runtime storage, control-intent codec, compatibility lifecycle, and
  asynchronous Task runtime.
- `ruletask/`: simulator-independent Task implementation and public domain
  values retained for internal integration and testing.
- `ruletask/unisolver/`: private nested solver implementation and backends.
- `fastsim-plugin.yaml`: legacy compatibility identity, entry point, and session defaults.
- `schemas/` and `presets/`: strict Plugin config schema and default values.
- `docs/`: bilingual architecture, interface, and development documentation.
- `examples/`: executable Task configuration and integration examples.
- `tests/`: deterministic contract and behavior tests.

## Install and verify

```bash
python -m pip install -e '.[dev]'
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
python -m mypy
python -m compileall -q scenario ruletask
python -m build
```

Start with the [documentation index](docs/README.md), the
[FastSim Plugin contract](docs/interfaces/fastsim-plugin.md), and the
[Task API reference](docs/interfaces/public-api.md).
