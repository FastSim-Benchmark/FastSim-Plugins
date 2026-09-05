# Mission Blueprint native concurrency acceptance

[English](blueprint-native-acceptance.md) | [简体中文](blueprint-native-acceptance.zh-CN.md)

On 2026-09-05, three direct JointMotion scenarios passed real Isaac Lab execution:
independent parts of one robot, independent robots, and a coordinated two-robot
motion. This record establishes those three physical cases. It does not certify
the complete Blueprint product. See the [design specification](blueprint.md) for
the broader requirements; graph checkpoint restoration remains deferred.

## Environment and configuration

All execution and checks used the `isaac6` environment. The installed versions
recorded in the evidence index were:

| Distribution | Version |
| --- | --- |
| `fastsim` | `0.1.0a37` |
| `unirobosim` | `0.10.5` |
| `unirobosim-isaaclab` | `0.10.18` |
| `fastsim-plugin-mission` | `0.1.17` |

The local Isaac Lab backend checkout was clean at
`63a14b1383b3614c83b96ba57aea6ae011ba24f6`. Environment synchronization completed
before these runs; the backend entry-point distribution, version and value matched
FastSim's frozen metadata, and `pip check` reported no broken requirements.
The acceptance work made no protected Core or backend source changes.

The scenarios used `robot://type-1e/g2-crsb-swiftpicker`, the visible launch profile,
120 Hz physics, 60 Hz configured control, seed 17 and three-second simulation
trajectories. Two-robot scenes placed the robot origins four metres apart. Motion
timeouts were 30 wall-clock seconds. The successful configurations explicitly set:

```yaml
plugins:
  mission:
    session:
      lease:
        timeout_s: 30.0
      heartbeat:
        timeout_s: 2.0
    config:
      motion_duration_s: 3.0
      motion_timeout_s: 30.0
      blueprint:
        require_evaluation_pass: true
```

This is an excerpt: control grants, robot bindings, task, evaluation and artifact
configuration are retained in each delivered `run-configuration.json`.
`plugins.mission.session.lease.timeout_s` is a chunk's wall-clock lease budget;
`plugins.mission.session.heartbeat.timeout_s` is a separate session liveness budget.
Simulation seconds and either wall-clock budget are not interchangeable.

Metrics used physical `joint_id` values obtained from public prepare-time scene
catalogs, joined by the unique `authored_name` within each entity. No joint ID was
guessed. Each execution checked these identities and units against its own fresh
catalog before starting. The original body target of +0.015 rad exceeded the
catalog upper limit; it was corrected to −0.015 rad before physical execution.
All final joint-error tolerances remained **0.005 rad**. Scores used equal metric
weights and a linear mapping from score 1 at zero error to score 0 at 0.05 rad.
No Wait node was added and no threshold was relaxed.

## Results

All three rows have `mission_outcome: succeeded`, execution state `succeeded`, a
valid and passing final evaluation, empty runner/acceptance error lists, and a
closed application with no recorded lifecycle failures.

| Case | Run ID | Physical frames | Physical tick evidence | Score |
| --- | --- | ---: | --- | ---: |
| `single-robot` | `01f248c02dcc4fe7a7de72eee8170097` | 722 | Two independent chunks each applied at ticks 2–362; 361 overlapping ticks | 0.9931348879896489 |
| `multiple-robots` | `d806cfeb05e14557b930a649d8eae225` | 722 | Two independent chunks each applied at ticks 4–364; 361 overlapping ticks | 0.9875830846057112 |
| `coordinated-motion` | `ac163212f2304615b165632614690194` | 361 | One chunk at ticks 2–362; each of its 361 frames contains both robot tracks | 0.9875854687915022 |

`single-robot` controlled `robots.g2/body` and `robots.g2/right_arm`.
The other cases controlled `robots.g2a/right_arm` and `robots.g2b/right_arm`.
Every case used one shared control session and two distinct tracks. The two
Parallel cases had two chunk identities; the coordinated case had one.

| Case | Metric | Final absolute joint error, rad | Passed |
| --- | --- | ---: | --- |
| `single-robot` | `body` | 0.0000142719224095339 | true |
| `single-robot` | `arm` | 0.000672239278625586 | true |
| `multiple-robots` | `robot-a` | 0.000659126256775 | true |
| `multiple-robots` | `robot-b` | 0.0005825652826538796 | true |
| `coordinated-motion` | `robot-a` | 0.0006419601190796875 | true |
| `coordinated-motion` | `robot-b` | 0.0005994930017700906 | true |

## Evidence authority and collection limits

The runner subscribed through the public
`ApplicationControlClient.subscribe_applied_frames()` API before starting the
Run, with capacity 4096, a 1 MiB item limit and `FAIL_RUN` overload policy. It saved
`ControlAuditEnvelope` items of kind `APPLIED_FRAME`, serializing their public
`AppliedControlFrame` payloads with `applied_frame_to_dict()`.

The checks validated increasing source sequence numbers, generation and tick
agreement, stable chunk/session/track ownership, and each command's actual
entity, resource group, axes, units, command space and controller against public
target descriptors. A filtered audit stream can legitimately skip source sequence
numbers; it must not repeat or reverse them. Run identity came from the scoped
application subscription and was checked against plugin events, scene DTOs and
the execution artifact. `AppliedControlFrame` itself does not contain a Run ID.

For independent Parallel, the evidence is two independently identified chunks
applying to the required resources at the same physical tick. For coordinated
motion, it is both required commands inside **one actual AppliedControlFrame** at
each recorded tick, not merely matching authored timelines or two submissions.
First/last applied ticks are not the `accepted_tick`, `started_tick` or
`finished_tick` fields of `ChunkResult`; those fields were not collected by this
application API and are not claimed here.

The last successful public `dropped_items` observation was zero in all cases:

| Case | Received frames at that observation | Observation monotonic time, ns |
| --- | ---: | ---: |
| `single-robot` | 722 | 233101002954814 |
| `multiple-robots` | 722 | 233140497717267 |
| `coordinated-motion` | 361 | 233207474968580 |

These timestamps belong to this host's monotonic clock, not portable wall time.
Terminal cutover subsequently revoked the application audit grant. Both collection
and the attempted final counter read recorded `PluginServiceRevokedError` with
the terminal-cut fence reason. The report retains those observations separately
from execution errors. Zero is the **last successfully observed counter**, not a
claim that the service remained readable after revocation or that a later counter
was obtained. No received gap or overload failure was recorded.

## Earlier five-second lease failures

The initial valid-target configurations inherited Mission's five-second chunk
lease. Three simulation seconds took more than five wall-clock seconds in this
environment. The single-robot and multiple-robot artifacts explicitly report
`control.lease_expired`; their Parallel scopes failed and cancelled or settled
their siblings. They still recorded 248 and 236 overlapping apply ticks,
respectively. The coordinated baseline recorded 222 two-track frames before
failure. Its adapter exposed only “no successful terminal control result”; lease
expiry for that case is an inference from the fixed budget and interruption
timing, not a separately recorded terminal reason.

The public session heartbeat updates session liveness, not an existing chunk's
absolute lease expiry. The public scoped session has no lease-renewal method;
Mission was already issuing and awaiting heartbeats. The successful reruns
therefore declared a finite **30-second lease** through the existing Run session
configuration, retaining the two-second heartbeat and 30-second motion timeout.
This was a configuration-budget correction, not a renewal implementation or a
Core/backend fix. Earlier failures and configurations remain in the delivered
`baseline-lease-5s/summary.json` and associated evidence directories.

## Delivered artifact index

The run delivery includes `acceptance-summary.json`, SHA-256
`d301bb731568eca87e51e3a180edd0cc3c41cac84ec6194f49e3ca077542ec71`.
It records all three plan digests, metrics, versions, artifact byte lengths and
hashes. Filenames below are relative to each case's delivered evidence directory;
the repository does not embed machine-local paths or copies of the large artifacts.

| Case | File | SHA-256 |
| --- | --- | --- |
| `single-robot` | `report.json` | `7259522666b65eb3e179d69c0006ef04d1d185fd2a1e0daa5c5151ca92696ade` |
| `single-robot` | `applied-frames.json` | `41dcd8c05321c400e3ebf26a16935228ce7cced96348909c5f1a6da13c3683f9` |
| `single-robot` | `execution.json` | `46d87893191448bf684ea3afb6a2bf128d44f77c494635e4d21936d79b7eace5` |
| `single-robot` | `run-configuration.json` | `e62f68d3f733fa8e5400fc7c3d16502fe90fc63776e97d17ff4b1b03d8e2a881` |
| `multiple-robots` | `report.json` | `26b627a2cb2183b1608a9f2cd10ca32f3cb4d30f5129516aa66352685b5be161` |
| `multiple-robots` | `applied-frames.json` | `5fa4f3e0314d4b692b587a4d710d87a1b9b3ef58bfbd111b6081d45ad3209b10` |
| `multiple-robots` | `execution.json` | `10a07e405990c9f3cf491ffca49df0a96db33030b94caf7fdc13a1e1828c65d2` |
| `multiple-robots` | `run-configuration.json` | `1d5a7e8103e5b5476c5911eae5be61f6b8aaed1d3c4de78bedfe2b33e022c303` |
| `coordinated-motion` | `report.json` | `53c81dfe69304acd7f5e32c753f00ec46ae143bdddf82e9513b089e784e7aa80` |
| `coordinated-motion` | `applied-frames.json` | `4e0cd6a0d2646ce0e827c291b9760c5be133427aca9f2a854b2f07873a0c95eb` |
| `coordinated-motion` | `execution.json` | `b50f24b69eefbefbefde7de89cd9b6251a11b8da19e63cbf04be593c62fa3dc0` |
| `coordinated-motion` | `run-configuration.json` | `dcf42ea9e94bd9996478786540e670de853c6d68a680161566525806b3199a1c` |

The index also identifies the public scene catalog, initial scene state, control
target descriptors and plugin events for each Run. Four pure acceptance-check
tests and Ruff checks passed. All native application processes exited, and the
final GPU compute-process query was empty.

The `results/<case-run>/execution.json` files are formatted evidence copies. The
table above and `acceptance-summary.json` hash those copies. To open a report in
the historical reader, use the local file selector to choose the original compact
artifact at the `path` published by `mission.blueprint.report`; reformatting changes
the bytes used by its value references. The original files below are relative to
the delivered acceptance root. Their byte sizes, SHA-256 hashes and complete
execution identities were checked against their respective publication events.

| Original artifact | Bytes | SHA-256 |
| --- | ---: | --- |
| `artifacts/single-robot/51cb889b74024d23b6ebbf37613d6d37/execution.json` | 21805 | `93a3cf6201a03210d4eb183213ca8bb3b034e2c059f8fa5049bbc66394726b20` |
| `artifacts/multiple-robots/4b3c09ace1a14edfa00c4ca528ecc1df/execution.json` | 22674 | `f28b76d9078f7854326b777683bf10c2673952ad710a2f856475c29fe9310be3` |
| `artifacts/coordinated-motion/3df50a49ef8444b1a07d91ac8e88e8fc/execution.json` | 15325 | `5b3fb79dd00aac068798a8ae3ac0cb52a487d57cf8fbd7e2a8d9eb4d99611545` |

## Remaining scope

These results validate direct JointMotion concurrency and final joint-error
scoring for the specified assets and configurations. They do not physically
validate every Motion or Action recipe, planned multi-robot collision safety,
retry/recovery, sensor observations, effects, attachment cleanup, or graphical
debugging against moving robots. Graph checkpoint restoration remains deferred.
Those capabilities require their own evidence; these three passes do not mean
the full Blueprint product has completed acceptance.
