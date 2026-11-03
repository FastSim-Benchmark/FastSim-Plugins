# Relative pose metrics (local review)

`position_error` and `orientation_error` can optionally name `parent_entity_id`
and `parent_link_id`. Without a parent they retain their existing world-frame
meaning. With a parent, the target is child-in-parent: metres and XYZW quaternion.
The existing metric kinds, tolerance and report semantics are unchanged.

```yaml
scenario:
  evaluation:
    schema: mission-evaluation/2
    metrics:
      socket_position:
        kind: position_error
        entity_id: objects.plug
        parent_entity_id: objects.phone
        target: [0, -0.082, 0]
        tolerance: 0.0015
      socket_orientation:
        kind: orientation_error
        entity_id: objects.plug
        parent_entity_id: objects.phone
        target: [-0.5, -0.5, 0.5, 0.5]
        tolerance: 0.020
```

The read-only evaluator computes both operands from one immutable scene snapshot
with one evidence stamp, reusing UniSolver's backend-neutral rigid transform.
It does not send controls or alter poses. The catalog must contain the parent;
its optional link must belong to it. Missing, invalid or wrongly framed evidence
cannot pass. Self-parenting and parent links without a parent entity are rejected.

These metrics can be used by ordinary Blueprint `evaluation` nodes (`check`,
`await`, etc.) and in an execution-end report. To reject unsuccessful task
completion, select them in `report.aggregate.require_pass` and set
`plugins.mission.config.blueprint.require_evaluation_pass: true`, as with existing
metrics. A successful movement alone does not imply insertion or retained seating.

This optional extension is local and uncommitted, pending full native task
validation and user review. It does not describe an already published release.
