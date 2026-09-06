# Blueprint Evaluation and execution

[English](blueprint-evaluation-control.md) | [简体中文](blueprint-evaluation-control.zh-CN.md)

The current execution format is `mission-blueprint/3`. Its authoritative node,
named-outlet, fork/join and lifecycle rules are in the [Blueprint contract](blueprint.md).
Action lists and Blueprint 1/2 are rejected; evaluation catalog schemas remain independent.

`scenario.evaluation` declares metrics separately from `scenario.behavior.task`.
An `evaluation` node selects a metric and one mode: `measure`, `check`, `await`,
or `maintain`. Failed pass criteria are values in `measure` and execution failures
in `check`. Await requires a bounded timeout or stop relation. Maintain requires
continuous tick evidence; missing coverage fails closed. No metric is sampled
merely because it appears in the catalog. A configured final report selects its
own metrics and aggregate pass policy at execution end.

`ready_after` waits for monitor subscription readiness in the same activation
domain. `stop_when: {node: peer, event: settled, boundary: logical_completion}`
ends monitoring at the peer's logical settlement. Physical tick boundaries are
not implemented. These are separate lifecycle relations, not implicit effects
of connecting ordinary success outlets or joins. Cancellation drains subscriptions
and physical operations before releasing reservations or continuing an OR join.

[Examples](../../examples/blueprint/README.md) include independent evaluation,
monitored motion, recovery and explicit joins. Native evidence in older acceptance
records applies only to the versions and cases recorded there.
