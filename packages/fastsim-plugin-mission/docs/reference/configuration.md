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

Version `0.1.0` executes only direct `kind: joints` Motions. Joint values are
absolute. The Action `robot` selects a compiled FastSim binding role; Motion
`arm` selects a granted resource group. Every authored joint must exist in the
target's `joint.position@1` command space. Omitted joints retain their value
from the same coherent planning capture.

The following are rejected rather than downgraded: unknown `behavior` fields,
empty Task, legacy Task envelope fields, pose/navigation Motions, any
`solver_profile`, attachments, snapshot policy, external pose files, and
evaluation input.
