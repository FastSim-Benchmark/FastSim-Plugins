# UniSolver

UniSolver is the simulator-neutral solver subsystem embedded in the Task
product. Its built-in solver backends are cuRobo for arm solving and
`fastsim_navigation` for SE(2) Hybrid A* global navigation. Capabilities and
the registry preserve the internal extension boundary for additional solvers.

The FastSim deployment caller uses `scenario.ScenarioPlugin`; it does
not construct UniSolver independently. Internally, one Task execution owns one
`UniSolverSession`, and that session owns its backend instances until the Task
reaches a terminal state. This repository documents the subsystem for internal
backend implementers and maintainers, not as an application-facing composition
root or separately supported extension API.

See the [UniSolver interface](../interfaces/unisolver.md) for the internal
contract and the [navigation interface](../interfaces/navigation.md)
for the navigation path-planning contract. They
define:

- the nested package layout and internal multi-backend discovery;
- typed poses, joint states, worlds, arm solving, navigation, and MPC values;
- the explicit `build/rebuild/update_*` lifecycle;
- collision policies and robot-root conversion;
- Task/Plugin-pushed navigation context and upstream Geometry projection; and
- upstream/downstream responsibilities, errors, versions, and acceptance.

The implemented hierarchical collision model, pose-only object/link updates,
and cuRobo robot-origin conversion are specified in
[collision-world interface](../interfaces/collision-world.md). `CollisionWorld` and
`RobotRootState` are the only environment and robot-root inputs; the former
flat scene API has been removed.

A solver changes persistent state only after an explicit `build`, `rebuild`,
`update_*`, or collision-mutation operation. Solve and MPC-step
operations do not read a simulator scene or update the world implicitly.

## Task-owned session boundary

`UniSolverSession` accepts only frozen, revisioned values pushed by Task. It
never accepts a Simulator port, callback, USD handle, or scene query object.
For arm planning, Task atomically applies an `ArmPlanningContext` containing
the collision world, robot-root observation, and attachment observation before
calling `plan_to_pose` or `plan_to_joints`.

Session lifecycle is `created -> prepared -> closed`. Backend construction and
contract validation happen during `create`; navigation backends build during
`prepare`; `close` releases every owned backend in reverse configuration order
and is idempotent. Expected backend failures and boundary exceptions are
translated into `SolverSessionError`.

cuRobo currently accepts only empty attachment state and does not advertise
`world.attachment_control`; non-empty attachment contexts fail explicitly.
Task-integrated navigation execution is also held back until its command path
can preserve `NavigationPath` rather than pretending base poses are joints.

## Navigation backend

Install Mission with the native navigation solver, for either a regular or an
editable installation:

```bash
python -m pip install 'fastsim-plugin-mission[navigation]==0.1.2'
python -m pip install -e '.[navigation]'
```

The registry id is `fastsim_navigation`; it advertises
`navigation.path_planning`. A complete Result-based example is in
[navigation interface](../interfaces/navigation.md).

## Real cuRobo smoke test

From the repository root, install the project and use the Franka asset
configuration to call the registry outside the repository and verify FK, IK,
MotionGen, and final-pose FK:

```bash
python -m pip install -e . --no-deps
cd /tmp
python /path/to/repository/examples/real_user_smoke.py
```

The script emits staged JSON and exits nonzero if IK or planning fails, the
trajectory start is inconsistent, or the final position error exceeds 1 mm.
Override the robot configuration with `--robot-config` when needed.
Use `--root-x 10` to exercise the world-to-cuRobo origin conversion with a
non-identity robot root.
