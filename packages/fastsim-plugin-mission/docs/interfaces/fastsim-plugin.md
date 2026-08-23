# FastSim Mission Plugin contract

- Status: project-owned adapter/storage contract implemented; official FastSim
  SDK binding, target manifest, and target lifecycle pending
- Plugin ID: `plugin://fastsim/mission`
- Plugin version: `0.1.0`
- Current compatibility entry point: `scenario.plugin:ScenarioPlugin`

## 1. Fixed ownership and dependency boundary

FastSim owns component discovery, authoritative scene and instance binding,
service and resource grants, control targets and sessions, arbitration, safety,
backend execution, and platform lifecycle. Scenario owns private Task parsing,
closed Action recipes, deterministic Motion order, planning, retry, rollback,
and semantic results in `behaviour` mode. A future `evaluation` runtime remains
separate from Behaviour state.

The dependency direction is fixed:

```text
FastSim SDK / Host
        |
        v
scenario.adapters  (SDK and capability objects stop here)
        |
        v
ScenarioRuntimeStore ----> AsyncTaskRuntime ----> ruletask
                                  |                   |
                                  +-- PlannerPort     +-- ruletask.unisolver
```

Only `scenario.adapters` may import the FastSim SDK or retain SDK contexts,
service wrappers, sessions, submissions, subscriptions, or leases. It converts
foreign values and failures into project-owned frozen values and typed `Result`
branches. `AsyncTaskRuntime` depends only on `ScenarioRuntimeStore` and
`PlannerPort`; it never receives a FastSim context or an Observation, Geometry,
Control, recovery, or pose service client.

RuleTask and its private `ruletask.unisolver` subsystem cannot import FastSim,
receive `ScenarioRuntimeStore`, or read the world implicitly. UniSolver receives
only complete, frozen planning values pushed by Task.

## 2. Artifact and manifest status

The distribution currently contains:

| Artifact | Current role |
| --- | --- |
| `fastsim-plugin.yaml` | Legacy compatibility identity, entry point, session defaults, schema, and preset paths |
| `schemas/config.schema.json` | Strict Scenario-private configuration; unknown fields are rejected |
| `presets/default.yaml` | Planner and annotation defaults |
| `scenario.adapters` | Sole location for legacy drivers and the future SDK binding |
| `scenario.runtime_store` | Project-owned episode storage boundary |
| `ruletask` | Complete Task implementation |
| `ruletask.unisolver` | Private solver subsystem and optional backends |

The current manifest and `compile/prepare/run/stop` entry point are migration
artifacts. They are not declared to implement the target
`fastsim-component/2` manifest, installed runtime factory, component index, or
`prepare/start/stop/close` lifecycle. Those target artifacts must be supplied
and validated with the official SDK before this becomes an SDK-conformant
deployment path.

## 3. Compile and private Lock

```python
ScenarioPlugin.compile(
    config: object,
    context: CompileStorage,
) -> Result[FrozenPluginPlan, PluginCompileError]
```

`CompileStorage` is a project-owned read-only protocol. The old
`PluginCompileContext` name is a compatibility alias, not a FastSim SDK context.
Compilation:

1. strictly decodes `scenario.format_version`, the compatibility `scene`
   assertion, and at least one of `behaviour` or `evaluation`;
2. loads and admits one digest-locked Behaviour Task, resolves project entity
   identities, locks Planners, and derives current requirements;
3. freezes only the versioned benchmark `spec` for an evaluation branch; and
4. authenticates the Scenario-private plan and its materialized pose resources.

`FrozenPluginPlan` contains values only. It is not a FastSim `ExecutionPlan`,
`PluginBinding`, or run lock and cannot grant scene, target, service, resource,
session, or backend authority. The future adapter must cross-check the private
plan and artifact digests against FastSim's authoritative binding before it
creates workers, sessions, subscriptions, or leases.

The compatibility compiler currently rejects a Behaviour Task if its declared
requirements lack any of these project capabilities:

| Capability | Trigger |
| --- | --- |
| `snapshot_restore` | Task snapshot policy enabled |
| `attachment_command` | any Motion has an attachment tail |
| `absolute_ee_pose_command` | direct Pose Motion |
| `navigation_goal_command` | direct Navigation Motion |
| `navigation_path_command` | planned Navigation Motion |

These gates prevent unsupported internal execution. They do not synthesize or
replace FastSim SDK feature negotiation and resource grants.

## 4. Current and target lifecycle

The current compatibility lifecycle remains single-use:

```python
await ScenarioPlugin.prepare(context, plan)
await ScenarioPlugin.run(context)
await ScenarioPlugin.stop(reason)
```

`prepare_with_storage(storage, plan)` is the preferred core preparation entry.
It authenticates the private plan, selects the configured `ScenarioLaunch`,
checks current grants and dependencies, and retains only a project-owned
`PlannerPort`; it sends no control. Legacy `prepare(context, plan)` delegates to
that core entry and retains a pose adapter only for the matching legacy
`run(context)` wrapper. That wrapper immediately converts its client collection
into one `ServiceBackedRuntimeStore` before calling
`AsyncTaskRuntime.run(store)`. The runtime never retains the legacy context.
`run_with_store(store)` is the preferred project-owned core execution entry.
`stop` is idempotent, prevents new storage operations, attempts control and
Planner cancellation independently, and reports incomplete reconciliation as
a typed failure. Selecting a configured `evaluation` branch currently returns
`MODE_NOT_IMPLEMENTED`; it never produces a placeholder score.

The target lifecycle is `prepare/start/stop/close`. Its exact SDK base classes,
factory, heartbeat/background-task rules, control-session acquisition,
bounded cancellation/query sequence, and resource release are pending. The
current class is allowed as an internal engine behind that adapter but is not
itself claimed to satisfy the target lifecycle.

## 5. Project-owned runtime storage

`ScenarioRuntimeStore` is the only live-world protocol visible to
`AsyncTaskRuntime`:

```python
capture(RuntimeCaptureRequest) -> Result[RuntimeCapture, RuntimeServiceError]
resolve_pose(request, capture) -> Result[PoseEntry, RuntimeServiceError]
submit_control(ScenarioMotionIntent) -> Result[ExecutionReceipt, RuntimeServiceError]
wait_control(receipt) -> Result[MotionExecutionOutcome, RuntimeServiceError]
cancel_active_control(behavior) -> Result[ExecutionReceipt | None, RuntimeServiceError]
create_recovery_snapshot() -> Result[ScenarioCheckpoint, RuntimeServiceError]
restore_recovery_snapshot(checkpoint) -> Result[ObservationSnapshot, RuntimeServiceError]
```

`ServiceBackedRuntimeStore` is the current driver implementation. It owns the
episode's Observation generation, immutable static Geometry cache, active
execution receipt, exact-revision capture phase, in-flight submission state,
stop state, and recovery coordination. Capture and recovery operations are
single-flight with respect to world mutation: a restore cannot overtake a
pending capture, and control cannot overlap an unresolved recovery operation.
This state is not serialized into the private plan and is not passed to
RuleTask or UniSolver.

The low-level `ObservationAdapterPort`, `GeometryAdapterPort`,
`ControlAdapterPort`, `RecoveryAdapterPort`, and
`PoseResolutionAdapterPort` exist only below the storage boundary. The future
SDK adapter may implement them or replace the legacy driver internally; they
are never runtime dependencies.

## 6. Observation and Geometry capture

The project-owned Observation value is:

```python
ObservationSnapshot(
    basis=ObservationBasis(
        observation_id=...,
        generation=...,
        world_revision=...,
        simulation_time_s=...,
    ),
    state=SimulatorState(...),
)
```

State and basis revisions must match. Each Motion obtains a fresh
`RuntimeCapture`. Dynamic frames are resolved against that same capture on every
attempt; admitted local and remote pose data are not reloaded. A generation
change clears derived Geometry cache state, terminates the episode-scoped
store, and returns `GENERATION_CHANGED`. Transparent continuation across Reset
is not implemented.

For a profiled solve, `RuntimeCaptureRequest` includes one
`PlanningGeometryRequest`. The storage driver issues an exact-revision aggregate
request through `GeometryAdapterPort`, validates identity, generation,
revision, sequence, model digests, link sets, frames, and collision IDs, then
atomically materializes a frozen `GeometryPlanningSnapshot`. It projects the
robot and Task-observed attachments into a conservative footprint for profiled
navigation. Direct Motions do not read Geometry. `PlannerPort` receives only
the frozen result, never a Geometry adapter or store.

The current aggregate Geometry protocol is an internal compatibility seam. The
official catalog, transforms, resource lease, delta, and capture/publication
closure remain pending and must be mapped in the SDK adapter without weakening
these exact-revision invariants.

## 7. Motion intent and control values

The runtime builds only the project-owned `ScenarioMotionIntent`. The preferred
pure encoder is `build_motion_intent`:

| RuleTask Motion | Project-owned command |
| --- | --- |
| direct `JointMotion` | `JointPositionCommand` |
| planned arm Motion | finite `JointTrajectoryCommand` |
| direct `PoseMotion` | world-frame `EEPoseCommand` |
| direct `NavigationMotion` | `NavigationGoalCommand` |
| planned `NavigationMotion` | finite `NavigationPathCommand` |
| Motion with attachment tail | primary command followed by `AttachmentCommand` in one intent |

Every intent carries sequence, one legacy resolved robot target, Observation
basis, finite commands, timing, and queue policy. Planner trajectories are
finite values; the runtime never advances simulation frames or sleeps to drive
simulation time.

These values are not FastSim wire DTOs. `ControlChunk`, `ControlTicket`,
`ControlResult`, `ControlClient`, `GeometryClient`, and
`PluginRuntimeContext` are `scenario-internal/0.1` aliases retained for existing
consumers. They are legacy, explicitly non-wire-compatible, and not
substitutable for same-named SDK types. `encode_control_chunk` is the old alias
for `build_motion_intent`. Conversion to the official track-based
`fastsim.control.ControlChunk` must be an explicit SDK adapter operation with an
authoritative target descriptor, control context, session, dependencies,
controllers, axes, units, and Plugin provenance.

## 8. Execution feedback, stop, and recovery

`submit_control` returns an `ExecutionReceipt`; `wait_control` must return a
terminal `MotionExecutionOutcome`. `accepted`, `queued`, and `running` are
rejected as non-terminal. `succeeded`, `rejected`, `cancelled`, `preempted`,
`timeout`, and `failed` are handled explicitly with receipt ID, world revision,
error code, message, and retry hint retained.

The legacy cancel API returns only an acknowledgement and has no authoritative
query operation. Therefore cancellation does not clear an active receipt or
report cleanup success unless a terminal outcome was already reconciled. Stop
returns `CONTROL_RECONCILIATION_UNAVAILABLE` (or another typed reconciliation
error) with `reconcile_required=True`. A stop racing with submission is also
fail-closed. Planner cancellation is still attempted, and independent cleanup
errors are retained together. While a submission or receipt is not terminal,
the store also rejects new capture, pose resolution, recovery, and control
submission so the episode cannot continue from an unconfirmed world state.
Recovery restore is tracked as a potentially mutating in-flight operation;
stop cannot report success until its authoritative outcome is known. The
legacy API has no bounded join/query primitive, so an in-flight or unknown
restore produces a typed storage-cleanup failure.

A Task retry occurs only after a terminal failed outcome explicitly supplies
`RetryHint.RETRY`, budget remains, and a pre-Action checkpoint exists. Retry
restores the checkpoint and Task-observed attachment set, discards
attempt-local values, and restarts at the first Motion. Planning,
configuration, adapter, cancellation, generation-change, and non-retryable
failures do not create an implicit retry path.

## 9. Compatibility matrix and fail-closed items

`ACTIVE_COMPATIBILITY` is the single reviewed list of temporary seams. It
currently records:

| Area | Status |
| --- | --- |
| Official SDK binding and target manifest/factory | pending; target deployment path unavailable and fail-closed |
| Current `compile/prepare/run/stop` lifecycle | legacy internal lifecycle only; never advertised as target lifecycle |
| Target descriptors and multi-target/resource scope | pending; legacy single-target intents do not synthesize authority |
| Catalog/transforms/leases/delta Geometry mapping | pending; legacy aggregate capture remains exact-revision and fail-closed |
| Control admission/result/query and safe reconciliation | pending; unresolved receipt blocks further control and stop success |
| Atomic attachment command semantics | pending; unsupported target mapping is rejected before submission |
| Snapshot/restore service ownership | pending; unsupported target mapping is rejected before execution |
| `behavior`/`behaviour` spelling | explicit versioned adapter mapping required; no decoder alias |
| Reset/revoke and service-version negotiation | pending; generation change terminates the current store |

A compatibility marker records provenance and a removal trigger only. It does
not authorize execution, prove SDK conformance, or make a value compatible. An
ambiguous, stale, lossy, or unsupported target mapping returns a typed error
before side effects.

## 10. Completion criteria for the SDK path

The official path becomes supported only after the repository can pin and test
the SDK, publish and validate the target manifest/component index/factory,
cross-check authoritative bindings, map capture and control values without
guessing, reconcile admission/result/cancel/query, handle Reset and revoke,
and close every session/subscription/lease idempotently. Contract tests must
cover those paths directly.

This future work is confined to the adapter, lifecycle wrapper, manifest, and
conformance tests. Task, Action, Motion, Planner, retry/rollback, exact-revision
Geometry validation, footprint projection, and nested UniSolver ownership do
not change.

# FastSim Mission Plugin 契约

- 状态：项目自有 adapter/storage 契约已实现；官方 FastSim SDK binding、目标
  manifest 与目标 lifecycle 尚待完成
- Plugin ID：`plugin://fastsim/mission`
- Plugin version：`0.1.0`
- 当前兼容入口：`scenario.plugin:ScenarioPlugin`

## 1. 固定所有权与依赖边界

FastSim 持有 component discovery、权威 scene/instance binding、service/resource
grant、control target/session、仲裁、安全、backend execution 与平台 lifecycle。
Scenario 持有私有 Task 解析、封闭 Action 配方、确定性 Motion 顺序、规划、retry、
rollback，以及 `behaviour` 模式的语义结果。未来 `evaluation` runtime 继续与
Behaviour state 隔离。

依赖方向固定为：

```text
FastSim SDK / Host
        |
        v
scenario.adapters  （SDK 与 capability object 到此为止）
        |
        v
ScenarioRuntimeStore ----> AsyncTaskRuntime ----> ruletask
                                  |                   |
                                  +-- PlannerPort     +-- ruletask.unisolver
```

只有 `scenario.adapters` 可以导入 FastSim SDK，或持有 SDK context、service
wrapper、session、submission、subscription 或 lease。它把外部 value 与 failure
转换为项目自有冻结 value 和强类型 `Result` 分支。`AsyncTaskRuntime` 只依赖
`ScenarioRuntimeStore` 与 `PlannerPort`；绝不取得 FastSim context 或 Observation、
Geometry、Control、recovery、pose service client。

RuleTask 及其私有 `ruletask.unisolver` 子系统不能导入 FastSim、取得
`ScenarioRuntimeStore` 或隐式读取 world。UniSolver 只接收 Task 推入的完整冻结
规划 value。

## 2. Artifact 与 manifest 状态

distribution 当前包含：

| Artifact | 当前作用 |
| --- | --- |
| `fastsim-plugin.yaml` | 遗留兼容 identity、入口、session default、schema 与 preset path |
| `schemas/config.schema.json` | 严格 Scenario 私有配置；拒绝未知字段 |
| `presets/default.yaml` | Planner 与 annotation default |
| `scenario.adapters` | 遗留 driver 与未来 SDK binding 的唯一位置 |
| `scenario.runtime_store` | 项目自有 episode storage 边界 |
| `ruletask` | 完整 Task 实现 |
| `ruletask.unisolver` | 私有 solver 子系统与可选 backend |

当前 manifest 与 `compile/prepare/run/stop` 入口是迁移 artifact。本文不声明它们已经
实现目标 `fastsim-component/2` manifest、installed runtime factory、component
index 或 `prepare/start/stop/close` lifecycle。只有在官方 SDK 到位并完成验证后，
这些目标 artifact 才能成为符合 SDK 合同的部署路径。

## 3. Compile 与私有 Lock

```python
ScenarioPlugin.compile(
    config: object,
    context: CompileStorage,
) -> Result[FrozenPluginPlan, PluginCompileError]
```

`CompileStorage` 是项目自有只读 protocol。旧 `PluginCompileContext` 名称是兼容
alias，不是 FastSim SDK context。编译过程：

1. 严格解码 `scenario.format_version`、兼容 `scene` 断言，以及 `behaviour` 与
   `evaluation` 中至少一个分支；
2. 加载并准入一个 digest 锁定的 Behaviour Task，解析项目 entity identity，锁定
   Planner，并推导当前 requirement；
3. 对 evaluation branch 只冻结带版本的 benchmark `spec`；
4. 认证 Scenario 私有计划及其已物化 pose resource。

`FrozenPluginPlan` 只包含 value。它不是 FastSim `ExecutionPlan`、`PluginBinding`
或 run lock，不能授予 scene、target、service、resource、session 或 backend 权限。
未来 adapter 必须先把私有计划及 artifact digest 与 FastSim 权威 binding 交叉校验，
再创建 worker、session、subscription 或 lease。

当 Behaviour Task 声明的 requirement 缺少以下任一项目 capability 时，兼容
compiler 当前会拒绝该 Task：

| Capability | 触发条件 |
| --- | --- |
| `snapshot_restore` | Task snapshot policy enabled |
| `attachment_command` | 任一 Motion 含 attachment tail |
| `absolute_ee_pose_command` | direct Pose Motion |
| `navigation_goal_command` | direct Navigation Motion |
| `navigation_path_command` | planned Navigation Motion |

这些 gate 会阻止不受支持的内部执行，但不会合成或替代 FastSim SDK feature
negotiation 与 resource grant。

## 4. 当前与目标生命周期

当前兼容生命周期保持单次使用：

```python
await ScenarioPlugin.prepare(context, plan)
await ScenarioPlugin.run(context)
await ScenarioPlugin.stop(reason)
```

`prepare_with_storage(storage, plan)` 是首选 core 准备入口。它认证私有计划、选择
已配置 `ScenarioLaunch`、检查当前 grant 与 dependency，并只保存项目自有
`PlannerPort`，但不发送控制。遗留 `prepare(context, plan)` 委托给该 core 入口，
只为配套的 legacy `run(context)` wrapper 保留 pose adapter。该 wrapper 在调用
`AsyncTaskRuntime.run(store)` 前，立即把遗留 client 集合转换成一个
`ServiceBackedRuntimeStore`；runtime 不会保存遗留 context。首选项目自有 core
执行入口为 `run_with_store(store)`。`stop` 幂等，阻止新 storage 操作，独立尝试
control 与 Planner cancel，并把未完成对账报告为强类型失败。
选择已配置 `evaluation` branch 时当前返回 `MODE_NOT_IMPLEMENTED`，绝不生成占位
score。

目标 lifecycle 是 `prepare/start/stop/close`。其具体 SDK base class、factory、
heartbeat/background-task 规则、control-session acquisition、有界 cancel/query 顺序与
resource release 仍待确定。当前 class 可以作为该 adapter 后方的内部 engine，但不
声称自身符合目标 lifecycle。

## 5. 项目自有 runtime storage

`ScenarioRuntimeStore` 是 `AsyncTaskRuntime` 可见的唯一实时 world protocol：

```python
capture(RuntimeCaptureRequest) -> Result[RuntimeCapture, RuntimeServiceError]
resolve_pose(request, capture) -> Result[PoseEntry, RuntimeServiceError]
submit_control(ScenarioMotionIntent) -> Result[ExecutionReceipt, RuntimeServiceError]
wait_control(receipt) -> Result[MotionExecutionOutcome, RuntimeServiceError]
cancel_active_control(behavior) -> Result[ExecutionReceipt | None, RuntimeServiceError]
create_recovery_snapshot() -> Result[ScenarioCheckpoint, RuntimeServiceError]
restore_recovery_snapshot(checkpoint) -> Result[ObservationSnapshot, RuntimeServiceError]
```

`ServiceBackedRuntimeStore` 是当前 driver 实现。它持有 episode 的 Observation
generation、不可变静态 Geometry cache、active execution receipt、in-flight
submission 状态、精确 revision capture phase、stop 状态与 recovery 协调。capture
与 recovery 相对于 world mutation 保持 single-flight：restore 不能越过尚未完成的
capture，control 也不能与未解决的 recovery 操作重叠。这些状态不会序列化进私有
计划，也不会传给 RuleTask 或 UniSolver。

低层 `ObservationAdapterPort`、`GeometryAdapterPort`、`ControlAdapterPort`、
`RecoveryAdapterPort` 与 `PoseResolutionAdapterPort` 只存在于 storage 边界下方。
未来 SDK adapter 可以实现它们或在内部替换遗留 driver；它们绝不是 runtime 依赖。

## 6. Observation 与 Geometry capture

项目自有 Observation value 为：

```python
ObservationSnapshot(
    basis=ObservationBasis(
        observation_id=...,
        generation=...,
        world_revision=...,
        simulation_time_s=...,
    ),
    state=SimulatorState(...),
)
```

state 与 basis revision 必须一致。每个 Motion 获取新的 `RuntimeCapture`。每次
attempt 都针对同一 capture 解析 dynamic frame；不会重新加载已准入 local/remote
pose 数据。generation 改变会清除派生 Geometry cache、终止 episode 范围 store，
并返回 `GENERATION_CHANGED`。当前不实现跨 Reset 透明继续。

带 profile 的求解会在 `RuntimeCaptureRequest` 中包含一个
`PlanningGeometryRequest`。storage driver 通过 `GeometryAdapterPort` 发送精确
revision 聚合请求，校验 identity、generation、revision、sequence、model digest、
link set、frame 与 collision ID，再原子物化冻结 `GeometryPlanningSnapshot`。带
profile 的导航还会把 robot 与 Task 已观察 attachment 投影成保守 footprint。direct
Motion 不读取 Geometry。`PlannerPort` 只接收冻结结果，不取得 Geometry adapter 或
store。

当前聚合 Geometry protocol 是内部兼容 seam。官方 catalog、transform、resource
lease、delta 与 capture/publication closure 尚待确定，必须在不削弱精确 revision
约束的前提下由 SDK adapter 映射。

## 7. Motion intent 与 control value

runtime 只构造项目自有 `ScenarioMotionIntent`。推荐纯 encoder 为
`build_motion_intent`：

| RuleTask Motion | 项目自有 command |
| --- | --- |
| direct `JointMotion` | `JointPositionCommand` |
| planned arm Motion | 有限 `JointTrajectoryCommand` |
| direct `PoseMotion` | world-frame `EEPoseCommand` |
| direct `NavigationMotion` | `NavigationGoalCommand` |
| planned `NavigationMotion` | 有限 `NavigationPathCommand` |
| 带 attachment tail 的 Motion | 一个 intent 中 primary command 后接 `AttachmentCommand` |

每个 intent 携带 sequence、一个遗留 resolved robot target、Observation basis、有限
command、timing 与 queue policy。Planner trajectory 是有限 value；runtime 不会推进
simulation frame，也不会用 sleep 驱动 simulation time。

这些 value 不是 FastSim wire DTO。`ControlChunk`、`ControlTicket`、
`ControlResult`、`ControlClient`、`GeometryClient` 与
`PluginRuntimeContext` 是为已有 consumer 保留的 `scenario-internal/0.1` alias。
它们属于 legacy、明确非 wire 兼容，不能替换 SDK 同名类型。
`encode_control_chunk` 是 `build_motion_intent` 的旧 alias。转换到官方基于 Track 的
`fastsim.control.ControlChunk` 必须是显式 SDK adapter 操作，并取得权威 target
descriptor、control context、session、dependency、controller、axis、unit 与 Plugin
provenance。

## 8. Execution feedback、stop 与 recovery

`submit_control` 返回 `ExecutionReceipt`；`wait_control` 必须返回终态
`MotionExecutionOutcome`。`accepted`、`queued` 与 `running` 会被拒绝为非终态。
`succeeded`、`rejected`、`cancelled`、`preempted`、`timeout` 与 `failed` 均被显式
处理，并保留 receipt ID、world revision、error code、message 与 retry hint。

遗留 cancel API 只返回 acknowledgement，没有权威 query 操作。因此除非已经对账
出终态，cancel 不会清除 active receipt 或报告清理成功。stop 返回
`CONTROL_RECONCILIATION_UNAVAILABLE`（或其他强类型对账错误），并携带
`reconcile_required=True`。stop 与 submission 竞态同样默认拒绝。Planner cancel
仍会执行，相互独立的 cleanup error 会一起保留。只要 submission 或 receipt 尚未
得到终态，store 还会拒绝新的 capture、pose resolution、recovery 与 control
submission，避免 episode 从未确认的 world state 继续执行。
recovery restore 会作为可能修改 world 的 in-flight 操作被跟踪；在取得权威结果前，
stop 不能报告成功。遗留 API 没有有界 join/query primitive，因此尚未完成或结果未知
的 restore 会返回强类型 storage cleanup failure。

只有终态失败 outcome 显式给出 `RetryHint.RETRY`、预算尚存且 Action 前 checkpoint
存在时，才会发生 Task retry。Retry 恢复 checkpoint 与 Task 已观察 attachment
集合，丢弃 attempt-local value，并从第一个 Motion 重启。planning、configuration、
adapter、cancellation、generation change 与 non-retryable failure 不会生成隐式 retry
路径。

## 9. 兼容矩阵与默认拒绝项

`ACTIVE_COMPATIBILITY` 是临时 seam 的唯一受审查清单。当前记录：

| 范围 | 状态 |
| --- | --- |
| 官方 SDK binding 与目标 manifest/factory | pending；目标部署路径不可用并默认拒绝 |
| 当前 `compile/prepare/run/stop` lifecycle | 仅限遗留内部 lifecycle；绝不宣传为目标 lifecycle |
| target descriptor 与 multi-target/resource scope | pending；遗留 single-target intent 不合成权威信息 |
| catalog/transform/lease/delta Geometry 映射 | pending；遗留聚合 capture 保持精确 revision 并默认拒绝不确定项 |
| control admission/result/query 与安全对账 | pending；未解决 receipt 会阻止后续 control 和 stop success |
| 原子 attachment command 语义 | pending；不受支持的目标映射在 submission 前拒绝 |
| snapshot/restore service 所有权 | pending；不受支持的目标映射在执行前拒绝 |
| `behavior`/`behaviour` 拼写 | 必须显式进行带版本的 adapter 映射；decoder 不接受 alias |
| Reset/revoke 与 service-version 协商 | pending；generation 改变会终止当前 store |

compatibility marker 只记录 provenance 与 removal trigger，不会授权执行、证明 SDK
conformance 或使 value 兼容。存在歧义、过期、有损或不受支持的目标映射时，必须在
副作用前返回强类型错误。

## 10. SDK 路径完成标准

只有在仓库能够固定并测试 SDK、发布并校验目标 manifest/component index/factory、
交叉校验权威 binding、无猜测地映射 capture/control value、对账
admission/result/cancel/query、处理 Reset/revoke，并幂等关闭所有
session/subscription/lease 后，官方路径才成为受支持路径。合同测试必须直接覆盖
这些流程。

这些未来工作只限于 adapter、lifecycle wrapper、manifest 与 conformance test。
Task、Action、Motion、Planner、retry/rollback、精确 revision Geometry 校验、
footprint 投影与内嵌 UniSolver 所有权均不改变。
