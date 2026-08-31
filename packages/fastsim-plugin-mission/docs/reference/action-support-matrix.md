# Action support matrix

External configuration uses a `motions` mapping with the names below as keys.
Fixed optional keys (`?`) are present with `null` when unused; `001..N` means a
non-empty, contiguous, zero-padded key series. Loading compiles these named slots
into the displayed execution order. `+attach` and `+detach` are tail operations
on the owning kinematic Motion, not separate Motion kinds or Action calls. A
FluidMotion is instead a first-class ordered step. Its flat body selects either
the explicit `particle_emitter` or `visualization_overlay` renderer; neither
mode names a receiver or guarantees where the emitted fluid lands.

| Action type | Canonical V1 recipe |
| --- | --- |
| `move` | `P(move)` |
| `navigate` | `N(navigate)` |
| `move_to_joint_state` | `J(move)`; complete arm joint set at capability preflight |
| `restore_joint_state` | `J(restore)`; absolute non-empty subset allowed |
| `retreat` | `P(retreat)` |
| `grasp` | `J(close)` |
| `release` | `J(open+detach)` |
| `safe_release` | `J(partial_open+detach) -> P(retreat) -> J(open)` |
| `acquire` | `P(pre_grasp)? -> P(grasp) -> J(close+attach)` |
| `pick` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(lift) -> P(orient)?` |
| `place` | `P(pre_place)? -> P(place) -> J(open+detach) -> P(retreat)?` |
| `insert` | `P(pre_insert)? -> P(insert) -> J(open+detach)? -> P(retreat)?` |
| `pull` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(pull)` |
| `push` | `J(prepare) -> P(approach) -> P(push) -> P(retreat)?` |
| `click` | `J(prepare) -> P(approach) -> P(press) -> P(retreat) -> J(open)?` |
| `twist` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(twist_001..N) -> J(open+detach) -> P(retreat)?` |
| `pour` | `P(pre_pour)? -> P(pour_001..N)` |
| `fill` | `P(pre_fill)? -> P(fill) -> F(dispense) -> P(retreat)?`; `dispense` is required and owns the flat renderer fields |
| `pull_revolute` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(pull_arc_001..N) -> J(partial_open+detach) -> P(retreat) -> J(open)` |
| `push_revolute` | `J(prepare) -> P(approach) -> P(push_arc_001..N) -> P(clearance) -> J(open)?` |
| `pull_and_push_revolute` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(pull_arc_001..N) -> P(push_arc_001..N) -> J(partial_open+detach) -> P(retreat) -> J(open)` |
| `pick_and_place` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(lift) -> P(pre_place)? -> P(place) -> J(open+detach) -> P(retreat)?`; `grasp` and `place` are pose-bound |

Legend: `P=PoseMotion`, `J=JointMotion`, `N=NavigationMotion`, and
`F=FluidMotion`. The recipe constrains target shape and order. Each non-null
kinematic Motion may independently select one `solver_profile` or omit it for
direct submission. FluidMotion has no `arm`, `solver_profile`, or `attachment`;
its closed schema rejects all three fields as well as the former `receiver`
field. In the `fill` recipe, the required `fill` Pose supplies the arm-bearing
execution context from which the adapter derives its internal source-capture
target.
