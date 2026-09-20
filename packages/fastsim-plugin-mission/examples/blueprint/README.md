# Mission Blueprint authoring examples

`minimal-actions.yaml` demonstrates a pick with explicit `robot`, `solver_profile`, `ee` and gripper joint targets. See [the configuration guide](../../docs/reference/actions.md).

[English](README.md) | [简体中文](README.zh-CN.md)

These are valid Mission Blueprint and evaluation **authoring fragments**. They
are not complete FastSim Run files and have not been physically executed.

| File | Control flow demonstrated |
| --- | --- |
| `minimal-pick-and-place.yaml` | Four Motion pick/place composition with built-in boundary contact defaults. |
| `single-robot-parts.yaml` | One robot's left and right Actions in parallel; metric-driven branch, bounded recovery/retry, consecutive-tick wait, explicit graph outputs. |
| `multiple-robots.yaml` | Two robots in parallel; payload position assessment, bounded corrective retry, parallel corrective Actions (separate control submissions), attachment and joint scoring. |
| `evaluation-only.yaml` | Wait for A, then wait for B and C concurrently; no Action or Motion is dispatched. |
| `evaluation-flow.yaml` | Independent Evaluation nodes: await A, then B/C via two edges and an AND join; no final report. |
| `candidate-flow.yaml` | Independent A/B candidate selection, shared door completion prerequisites, temporary placement/repick and final AND aggregation. |
| `monitored-motion.yaml` | Concurrent Action and Evaluation, explicit readiness and logical completion cutoff, AND failure branch, selected final report. |

Run the offline checks from the Mission package directory:

```bash
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/single-robot-parts.yaml --json
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/multiple-robots.yaml --json
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/evaluation-only.yaml --json
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/evaluation-flow.yaml --json
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/monitored-motion.yaml --json
```

`rejected/pose-path.yaml` is a negative migration example; validation fails with
`ACTION_REQUIRED`. `revolute-door.yaml` demonstrates a post-grasp door Motion in
a `custom` Action. Omit `secondary_ee` for single-hand opening; adding it gives the
same QP a second orientation-free EE position target. Scene bindings, contact
geometry, a whole-body grant and solver configuration must be supplied. See the
[door contract](../../docs/reference/revolute-door-motion.md). Concurrent Actions
in the multi-robot example do not promise a synchronized control chunk.

The evaluation-only example requires another system to change the scene. A false
predicate keeps its Wait running until fresh evidence passes or its finite timeout
expires. A is complete before B and C start; A is not continuously monitored after
that point. The Blueprint uses schema 3 and the metric catalog uses schema 1. The standard Mission component still requires
its declared control services even though this graph opens no control session.
The required v1 aggregate resamples every declared metric at termination; empty
selectors request no overall score or verdict.

The evaluation graph uses independent nodes with node-local `next` routes. Select `plugin://fastsim/mission-evaluation` for a read-only Run:

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission-evaluation
    access:
      control: {}
      observe: []
      services: [event.publish, run.lifecycle, scenario.read, scene.query]
    config:
      blueprint: {control_enabled: true}
```

This component needs no robot binding, control group, solver or control service.
Its dynamic binding declaration permits scene aliases without requiring one.
The scene still supplies the metric entities. Omitting v2 `report` prevents a
final assessment read; graph metric results remain in the execution journal.

In `monitored-motion.yaml`, the monitor acknowledges a live subscription before
Motion dispatch. Its `await` succeeds once the target has been observed passing;
if still pending at Motion's logical settlement, it fails. This does not assert
that the target remains satisfied at the exact final physical tick. The optional
final report makes a separate read at execution end. An AND failure cancels and
drains remaining branches before taking its failure edge. Change a join to `or`
to accept the first successful branch; it cancels remaining branches, and fails
only once all branches have failed. See the [execution contract](../../docs/design/blueprint-evaluation-control.md)
for recovery, fatal errors and lifecycle limits.

To author a physical experiment, merge the `scenario.behavior` and
`scenario.evaluation` sections into a Run with the required scene components and
Mission plugin. Resolve robot aliases and entity, link, joint and control-group
identities against that scene. Replace the illustrative joint targets with the
experiment's admitted motions. The second example's adjustment is not a
collision-checked or calibrated payload-transfer plan. Initial payload
attachment, geometry, solvers and physical capabilities require separate Run
admission and simulation validation.

Configure execution budgets in wall-clock time independently of trajectory time.
`plugins.mission.session.lease.timeout_s` bounds each accepted control chunk;
`plugins.mission.session.heartbeat.timeout_s` bounds session liveness. Heartbeats
do not renew a chunk lease. A three-second simulated trajectory can take more than
five wall-clock seconds on a loaded or slower simulator. Choose an explicit,
finite lease budget consistent with `motion_timeout_s` and the experiment's
measured runtime; keep the heartbeat deadline active. The native Blueprint
acceptance used 30-second leases and a two-second heartbeat deadline without
changing its metric tolerances.

`stable_ticks` greater than one, and every `maintain` node, require Mission's
public `observations` grant.
The Run must expose at least one discoverable, authorized observation channel;
listing `observations` as an optional service alone does not create this grant.
The evaluator uses that service only for committed tick notifications; the
metric facts still come from an atomic `scene.query` read. Missing ticks reset
the continuous-success count. A scene-delta subscription alone cannot prove
continuous stability while objects remain stationary.

The CLI verifies structural control/data flow, existing Action/Motion syntax,
and declared metric/score contracts. Its output explicitly lists the physical
checks it did not perform. Compilation success does not imply collision safety,
available assets, supported control, successful execution, or a passing score.

Checkpoint recovery is explicit in both examples and starts after the prepare join.
The restore nodes allow two and one restores respectively.
[`checkpoint-recovery.yaml`](checkpoint-recovery.yaml) is a minimal standalone graph
with `max_restores: 3` on its restore node.

The candidate-flow example uses generic Blueprint `after` prerequisites and `choice` joins. Only candidate entry nodes declare `feedback: true`; they own their release predicates and confirm selection after completion. Ordinary nodes finish and forward without selection feedback. Its metric catalog uses illustrative scene identities and targets; replace them with the intended node predicates before a physical run. The final report selects only the two final-placement metrics.
