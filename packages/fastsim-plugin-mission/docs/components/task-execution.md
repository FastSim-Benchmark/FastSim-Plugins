# Mission Task execution

FastSim Mission is deployed as a FastSim Plugin. Its
simulator-independent Task implementation lives under `fastsim_plugin_mission.task`, with the
private solver subsystem nested at `fastsim_plugin_mission.task.unisolver`. The current
`scenario.ScenarioPlugin` entry point is a compatibility lifecycle. The installed
`MissionPlugin` owns the FastSim SDK lifecycle and executes
`READY -> RUNNING -> POSTPROCESSING -> FINALIZING -> SUCCEEDED`; cancellation or
failure produces the corresponding terminal state instead. The synchronous Task
APIs in this document remain internal/test integration seams.

The core owns strict JSON/YAML decoding, Task admission, 22 closed Action
recipes, solver/simulator orchestration, retry/snapshot recovery, deterministic
traces, and a Task aggregate. `TaskExecution` is the retained synchronous
aggregate: it owns one UniSolver session and the session's backends for exactly
one run. In the asynchronous Plugin path, `AsyncTaskRuntime` receives only an
episode-scoped `ScenarioRuntimeStore` plus `PlannerPort`; it never receives an
SDK service or simulator object. The store captures validated Observation and
exact-revision Geometry values, owns static-model cache and control
reconciliation state, and accepts project-owned `ScenarioMotionIntent` values.
Those values are not FastSim `ControlChunk` wire DTOs. UniSolver never receives
the store or any service boundary.

The private ownership bridge is `fastsim_plugin_mission.task.solver`. Mission Task creates and retains
the session; `fastsim_plugin_mission.task.unisolver` receives only pushed immutable context.

## Canonical model

- An authored Action has exactly `name`, `type`, `robot`, `motions`, and optional
  typed `special.pose_bindings`. `motions` is a recipe-shaped name-to-Motion
  mapping; the key is the Motion name and is not repeated inside its body.
- Six Motion DTOs are independent classes: `PoseMotion`, `JointMotion`,
  `NavigationMotion`, `FluidMotion`, `PhysicalAttachmentMotion`, and
  `CuroboAttachmentMotion`.
- A Motion body uses `kind`. A `PoseMotion` carries `target`, a `JointMotion`
  carries `joints`, a `NavigationMotion` carries planar `pose`, and a
  `FluidMotion` carries its renderer-specific fields. The enclosing Action alone
  uses `type`.
- Pose, joint, and navigation Motions may name one `solver_profile`; omitting it
  bypasses planning. Profiles are resolved by the Task-owned solver
  configuration and are not backend objects stored in Action configuration.
- FluidMotion rejects `arm`, `solver_profile`, and `attachment`, and keeps its
  renderer-specific authoring fields flat beside `kind`. Its Python DTO
  contains the corresponding closed typed `effect` value. In the current
  `fill` recipe, the required positioning Pose supplies the adapter's internal
  source-capture target; that target is not part of fluid-emission authoring.
- Pose targets live only inside their Motion. A target has a named root `pose`
  and a finite `trans` tuple. Names encode each forward relation and adjacent
  names must close, such as `world_to_place`, `place_to_cup`, `cup_to_ee`.
  Relations may be constant, sampled around Z, or resolved live from an object
  to a robot link. Local and remote root candidates are frozen once by Task
  admission; dynamic root frames and attachment-backed transforms are resolved
  from one live planning capture on every attempt. The target evaluator only
  computes the final pose; solver and controlled-link selection remain caller
  responsibilities.
- Physical and cuRobo attachment changes are standalone Motions. The physical
  variant selects an arm and semantic-or-authored link; the cuRobo variant
  selects only its solver profile beyond operation/object and gets its native
  link from solver configuration. Their authored Action order controls timing,
  and their states may intentionally differ.
- In the FastSim adapter, a live `from_object` to `to_link` transform keeps the
  physical captured-relation path when present. Without a physical relation, an
  explicit matching Task cuRobo payload selection allows the adapter to derive
  the actual object-to-TCP relation from the same capture. Object, robot, anchor,
  frame and observation identities must match; missing or ambiguous relations
  fail closed. Static grasp alternatives are not substituted for the observed
  relation. Planned arm and navigation handoffs also check the selected logical
  payload and its observed relative pose before submitting control.
- Retry and snapshot policy belongs to the Task. A retryable Simulator failure
  restores the pre-Action snapshot and Task-observed attachment selection, then
  reruns from the first Motion.
- There are no Goal/Evaluator/Behavior objects, Action inheritance, child Action
  calls, or hidden runtime Motion generation.

Optional recipe slots are written explicitly as `null`. Loading compiles the
named slots into the ActionDefinition's deterministic execution order; this is
an internal representation step, not Action reuse or an Action-to-Action call.
The `fill` recipe is
`pose:pre_fill? -> pose:fill -> fluid:dispense -> pose:retreat?`; positioning
and visual dispensing therefore have separate completion/evidence boundaries.

The complete, tested Pick example is [examples/pick_task.yaml](../../examples/pick_task.yaml).
All Action recipes are listed in the [Action support matrix](../reference/action-support-matrix.md).
External modules should use the self-contained
[integration interface guide](../interfaces/integration-guide.md) as the primary contract;
it includes the full configuration schema, all port DTOs, adapter obligations,
runtime/recovery semantics, error codes, and acceptance checklist.

## Retained synchronous load, admit, and execute

```python
from fastsim_plugin_mission.task import (
    Err,
    Ok,
    TaskExecution,
    load_and_admit_task,
)

admission = load_and_admit_task("examples/pick_task.yaml")
match admission:
    case Err(error):
        handle_admission_error(error)
    case Ok(admitted):
        created = TaskExecution.create(
            admitted,
            simulator_port,
            solver_configuration,
        )

        match created:
            case Err(error):
                handle_execution_error(error)
            case Ok(execution):
                match execution.run():
                    case Err(error):
                        handle_execution_error(error)
                    case Ok(result):
                        assert result.succeeded
```

`TaskSolverConfiguration` and `TaskSolverProfile` are Task-layer composition
types. The caller never constructs or injects a UniSolver session. For each
profiled arm Motion, Task obtains an immutable `TaskPlanningSnapshot` at the
same Simulator revision used by the Engine, pushes its arm context into
UniSolver, plans, and then submits the resulting timed trajectory back through
the Simulator port. `TaskExecution.run()` and `close()` release all owned
backends idempotently; `cancel()` coordinates Task and solver cancellation.

`TaskExecutionEngine`, `SimulatorPort`, and `SolverPort` remain only as a
low-level migration and test surface. Target FastSim integration is defined by
the adapter/storage boundary in the
[Plugin contract](../interfaces/fastsim-plugin.md). The installed Plugin path
uses Core public services for control, optional/solver-required world capture,
sealed planned-trajectory submission, standalone attachment `scene.command`, events,
and Run completion. Its physical attachment settlement is captured back into
the central Task-owned collision/attachment facts rather than stored as a
second cuRobo-owned state.

The retained synchronous and asynchronous Task runtimes have no FluidMotion
adapter. They reject a Task containing FluidMotion before executing any Action;
the installed FastSim Mission adapter is the supported execution path for it.

`load_task()` returns `Result[TaskConfig, ConfigurationError]`. On success it
performs strict decoding and compiles named slots against the
closed Action recipe. `admit_task()` additionally validates cross-Motion
constraints and freezes all pose files/URLs. The Engine repeats capability-aware
validation after `read_state()` so a complete
`move_to_joint_state` target can be checked against the live arm joint set.

See the [public API](../interfaces/public-api.md) for the main APIs and
[configuration reference](../reference/configuration.md) for field rules. The
phased and release verification record is in [testing](../development/testing.md).

## Verification

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
python -m mypy
python -m compileall -q scenario fastsim_plugin_mission.task
python -m build
```

The pytest environment variable isolates this repository from an unrelated
globally installed ROS pytest plugin in the development host.

For logical payload continuity, arm planning and navigation consume the object's
explicit angular policy from FastSim's immutable
`PlanningCaptureView.object_angular_tolerances`. Unconfigured payloads keep
0.001 rad, and translation always retains the 1-mm Euclidean handoff bound.
A 0.5-degree object policy is `angular_rad: 0.008726646259971648`; this does not
create a physical attachment or certify grip/contact success.
