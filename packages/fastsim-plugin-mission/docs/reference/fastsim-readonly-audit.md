# FastSim read-only Action audit

The existing FastSim tree was reviewed without modification before this package
was implemented. The review covered the stereotype enumeration, shared Action
configuration/runtime, task executor, old action configuration guide, task
examples, and all 21 registered Action implementations.

## Existing Action inventory

| Category | Existing Action types |
| --- | --- |
| Low-level | `move`, `navigate`, `move_to_joint_state`, `retreat`, `grasp`, `release` |
| Composite/high-level | `safe_release`, `restore_joint_state`, `acquire`, `pick`, `place`, `insert`, `pull`, `push`, `click`, `twist`, `pour`, `pull_revolute`, `push_revolute`, `pull_and_push_revolute`, `pick_and_place` |

## Legacy characteristics relevant to migration

- The legacy shared Action configuration includes `stereotype`, `robot_name`,
  goal evaluation, visualization, wait-for-stop, per-Action snapshot/retry, and
  untyped extra parameters.
- Composite implementations instantiate and call other Action classes.
- Geometry-driven actions generate pre-grasp, retreat, click, twist, pour, and
  revolute waypoints inside runtime Action code.
- Move poses support legacy target/robot-base frames, end-effector convention
  conversion, pose preferences, planner overrides, collision-ignore lists, and
  grasp mapping.
- Grasp/release paths include implicit gripper ratios, stuck/jitter heuristics,
  and planner/physics attachment controls.
- Retry and snapshot behavior is split between Action and task execution code.

The new core intentionally does not reproduce those runtime semantics. Canonical
configuration uses explicit motions, a closed Action type, Task-level policy,
typed pose bindings, and solver/simulator ports. Any supported compact legacy
input is expanded before canonical admission and never causes the runtime to
construct an Action or hidden Motion.

