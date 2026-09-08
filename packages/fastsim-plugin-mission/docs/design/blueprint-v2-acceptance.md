# Blueprint v2 integration acceptance

> Historical acceptance of Blueprint /2. Current authoring and runtime use only

This is a historical acceptance record. Its direct Motion graphs are no longer
valid under the current Mission → Action → Motion contract. They must be rewritten
using registered Action recipes and physically revalidated; the results below do
not certify the migrated graphs. See [the current schema](blueprint.md).
> [Blueprint /3](blueprint.md); this record does not certify the migrated version.

[English](blueprint-v2-acceptance.md) | [简体中文](blueprint-v2-acceptance.zh-CN.md)

On 2026-09-05, the unified execution graph passed compiler, runtime, plugin,
editor and three native Isaac Lab acceptance cases. The [v2 contract](blueprint-evaluation-control.md)
defines the implemented semantics. Checkpoint restoration remains deferred;
logical completion does not certify an exact physical completion tick.

## Automated validation

All commands ran in `isaac6` against the Mission package. Python: **1689 passed,
3 skipped**. The skips cover two existing attachment-driver cases and an opt-in
real cuRobo mesh-cache scan. Ruff and strict mypy passed over 141 source files.
The package built as an sdist and wheel; editable installation exposes both
Mission factories, and `pip check` found no broken requirements.

The editor passed **130 model/transport tests and 24 browser tests**, plus
TypeScript and Vite builds. Real HTTP/IPC cases cover v2 multi-edge YAML/comment
round trips, independent Evaluation configuration, named/inferred AND/OR slots,
logical deadlines, runtime OR cancellation and original v2 historical graphs.
The current browser bridge was restarted with the new compiler; opening
`evaluation-graph-v2.yaml` visibly passed validation with four nodes and three
metrics.

Public Run compilation tests admit `plugin://fastsim/mission-evaluation` with an
empty control grant, no robot or binding, and only its four required read/event/
lifecycle services. Explicit requests for `control` or `control.targets` fail.
Runtime tests execute the pure graph without either service. Omitting v2
`report` makes no final metric read; selecting a report reads one snapshot for
the selected metrics. Every `maintain`, including in a called subgraph, requires
tick notification authority even with `stable_ticks: 1`.

## Native results

Environment: FastSim `0.1.0a37`, UniRoboSim `0.10.5`, Isaac Lab backend `0.10.18`,
Mission `0.1.17`. No protected Core or backend implementation was changed.
Physical cases use the same admitted G2 scene and public joint identities as
the [v1 acceptance](blueprint-native-acceptance.md): three simulated seconds,
30-second wall-clock chunk leases, two-second heartbeats and **0.005 rad** final
joint tolerance.

Both physical graphs use four direct fork branches: two Motion nodes and two
`await` Evaluation nodes. Each Motion waits for its monitor's subscription
readiness; the monitor has an explicit `logical_completion` stop at that
Motion's settlement. Four named inputs enter one AND join. All six node
instances succeed, and the separately selected final assessment passes.

| Case | Run ID | Applied frames | Evidence | Final score |
| --- | --- | ---: | --- | ---: |
| Single robot, body and right arm | `562dec07c296423c97b19f8089cdfce1` | 722 | 360 physical ticks overlap across two chunks | 0.993163721736559 |
| Two robots, right arms | `2f8667f412524e83b5bb96b96c46b9cf` | 722 | 361 physical ticks overlap across two chunks | 0.9875842766986067 |
| Read-only Evaluation OR | `026c556e1224479597e8e488da9f70dd` | 0 | A succeeds; B succeeds; pending C is cancelled; OR succeeds | No report configured |

The read-only Run uses the independent `data_consumer` component and no authored
control grants. Its passing targets come from the prepared public initial joint
state; C deliberately awaits a different target. B waits until C is subscribed,
so the OR case verifies cancellation of an actually waiting monitor.

All three applications closed cleanly; audit drop counts were zero. Applied
frame evidence comes from the public application-scoped audit subscription.
Physical cases also retain catalog/state, plugin events, the frozen Run and the
digest-checked execution artifact. Each case has a `report.json`; the local
evidence bundle's `acceptance-summary.json` indexes these reports and digests:

| Case | Report SHA-256 |
| --- | --- |
| Single robot | `69d199bbf4ce0a03da0abdaa348e3391eb15f8877067f0381ebb5d6b0136dd3b` |
| Two robots | `3952d23159e7243fab8149af35bca9e23c5e4155fbfb88005fc084218dd12e84` |
| Read-only OR | `144a520feb601638d8ea62846d3915e150222386c16db804e8e7595b0cc3dabe` |

These cases establish physical overlap with concurrent goal detection and a
control-free OR graph. They do not certify every Action/Motion, collision
planning, invariant coverage under real sensor loss, or exact physical boundary
assessment. Early failure, logical cutoff rejection, recovery, cleanup errors
and scope isolation additionally have deterministic runtime regression tests.
