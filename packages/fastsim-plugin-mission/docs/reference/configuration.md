# Mission Scenario configuration

The FastSim authoring boundary has exactly one Task field:

```yaml
scenario:
  behavior:
    task:
      - name: close
        type: grasp
        robot: arm
        motions:
          close:
            kind: joints
            arm: arm
            joints: {joint1: 0.0, joint2: 0.0}
```

`behavior` must be a mapping containing only `task`; `task` must be a non-empty
list. Each list item is an Action. `motions` remains the closed recipe mapping
inside an Action because it identifies the ordered robot operations belonging
to that Action.

Version `0.1.1` executes direct `kind: joints` and `kind: navigation` Motions.
Joint values are absolute. The Action `robot` selects a compiled FastSim binding
role; Motion `arm` selects a granted resource group. Every authored joint must
exist in the target's `joint.position@1` command space. Omitted joints retain
their latest successfully commanded Mission value, seeded from the locked
Scenario `initial_state.joints`. Every axis in a used group therefore needs an
authored initial position. A direct
navigation Motion contains an absolute world `x`, `y`, and `yaw` goal and must
omit `solver_profile`. Its bound entity must expose exactly one
Manifest-declared embedded-base group with `(m, m, rad)` physical joints and the
`holonomic` model. Mission uses the locked Scenario entity pose as the SE(2)
origin and maps each world goal directly to that base group. Successful
segments advance its internal commanded state. This direct segment does not
perform obstacle-aware planning or request collision geometry. Control
admission still uses a fresh authoritative context from the scoped FastSim
control session.

The following are rejected rather than downgraded: unknown `behavior` fields,
empty Task, legacy Task envelope fields, pose Motions, any `solver_profile`,
navigation without the exact embedded-base capability, attachments, snapshot
policy, external pose files, and evaluation input.

## Solver declarations

Solver backends and their backend-specific configuration belong to the Mission
plugin instance, not to `scenario.behavior.task`:

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    bindings:
      mobile_robot: mobile_robot
    config:
      solvers:
        navigation:
          backend: fastsim_navigation
          role: navigation
          config: {}
```

`fastsim_navigation` defaults to allowing both reverse motion and in-place
rotation. Most runs can therefore use an empty backend configuration. Common
overrides can remain small:

```yaml
config:
  max_planning_time_seconds: 2.0
  position_tolerance: 0.05
  yaw_tolerance: 0.05
```

Mission rejects unknown solver fields, unknown built-in backend IDs, and role
mismatches. Declaring a solver does not select it for a Motion. Version `0.1.1`
still rejects planned navigation and `solver_profile` execution at the public
FastSim boundary until the navigation command path is available.
