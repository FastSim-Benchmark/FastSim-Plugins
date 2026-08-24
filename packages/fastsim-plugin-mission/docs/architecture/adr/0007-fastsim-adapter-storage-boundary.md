# ADR 0007 — FastSim adapter and storage boundary

- Status: Accepted
- Date: 2026-08-23
- Extends: ADR 0004, ADR 0005, and ADR 0006

## Context

The target FastSim Plugin contract provides `fastsim-component/2`,
`PluginBinding`, `PluginRuntimeContext`, scoped public services, portable
Geometry values, `ControlTargetDescriptor`, `ScopedControlSession`,
`ControlContext`, and the standard track-based `ControlChunk`.

This repository was implemented before that installable SDK was available. It
therefore contains project-owned structural ports and DTOs for deterministic
development and testing. Several of those values currently use names that are
also present in the target SDK, while representing different abstractions. For
example, `scenario.control.ControlChunk` is a Scenario command batch containing
high-level commands, not the target FastSim track-based wire value. Likewise,
the current `PluginRuntimeContext`, `ControlTicket`, `ControlResult`,
`GeometryClient`, `GeometrySnapshotRequest`, and `GeometryServiceSnapshot` are
project-owned seams rather than FastSim SDK contracts.

Treating these values as early versions of the SDK types would create an
accidental public compatibility obligation and would allow authority-bearing
fields such as generation, dependency, target, controller, axis, unit, and
session identity to be guessed outside FastSim. The migration must preserve the
existing Mission Task and UniSolver ownership boundary without locking the Plugin
to those internal DTO shapes.

## Decision

### 1. The FastSim SDK exists only at the adapter boundary

Only a thin adapter under `scenario.adapters` may import the target FastSim SDK
or retain SDK service wrappers, sessions, submissions,
subscriptions, resource leases, or other capability-bearing objects.
`fastsim_plugin_mission.task`, `fastsim_plugin_mission.task.unisolver`, and Scenario domain/runtime logic outside that
adapter must not import FastSim or store an SDK object.

The adapter converts SDK values into project-owned, frozen, slot-based values
and exposes project-owned ports whose expected failures use the repository's
typed `Result` algebra. Foreign exceptions are caught only inside that adapter
and translated into typed `Err` values with origin, stable code, retryability,
revision, and trace context where available.

`ScenarioRuntimeStore` is the only live-world protocol visible to
`AsyncTaskRuntime`; `PlannerPort` remains its separate project-owned planning
dependency. The current `ServiceBackedRuntimeStore` composes low-level
`*AdapterPort` drivers and owns exact-revision capture, Geometry cache,
single-flight control state, recovery coordination, and fail-closed generation
handling. The runtime never receives those drivers or a legacy context.

SDK capability objects are lifecycle-local and are never serialized into a
Scenario private plan, cached as domain state, or passed to Mission Task or
UniSolver. A store may retain a project-owned adapter-port facade, but never an
SDK capability object directly. Persisted or cached store state contains only
immutable values, digests, portable identities, revisions, and bounded derived
data. Reset, generation change, service revoke, or close invalidates every SDK
session, subscription, submission, and lease behind those facades; it does not
mutate an admitted Task.

### 2. Existing same-named DTOs are internal legacy values

The existing Scenario DTOs and Protocols are `scenario-internal/0.1` values.
They are not wire-compatible, ABI-compatible, or substitutable for target
FastSim SDK types, even when a class or field has the same name.

In particular:

- the existing `scenario.control.ControlChunk` is a Scenario motion/control
  intent, not `fastsim.control.ControlChunk`;
- `ControlTicket` and `ControlResult` do not implement the target separated
  admission and execution-result model;
- `PluginRuntimeContext`, `PluginPrepareContext`, and `PluginCompileContext` are
  project-owned port collections, not FastSim contexts;
- `GeometryClient`, `GeometrySnapshotRequest`, and
  `GeometryServiceSnapshot` are an internal aggregate snapshot seam, not the
  target catalog, transforms, resource-lease, and delta APIs; and
- `ResolvedBinding.role` describes an internal entity category and is not a
  target FastSim binding role.

Before the real SDK becomes the supported deployment path, these values must
be renamed or moved behind an explicitly versioned compatibility namespace.
Temporary compatibility exports must be annotated as internal, legacy,
non-wire-compatible, and scheduled for removal. They must not subclass, alias,
register as, or rely on structural duck typing against an SDK type.

Every conversion to an SDK value is an explicit adapter function returning a
typed `Result`. A conversion may require a `ControlTargetDescriptor`, an opaque
authoritative `ControlContext`, a scoped session, and Plugin provenance; the
converter must not synthesize missing authority from a legacy DTO.

### 3. Unsettled target mappings are centralized and fail closed

All target-contract compatibility decisions live in one FastSim adapter layer
and one reviewed compatibility matrix. They must not be distributed through
Action recipes, Planner code, Mission Task, UniSolver backends, private config, or
ad hoc call-site fallbacks.

The following mappings are explicitly unsettled until the target SDK provides
an accepted contract:

- attachment success in the same authority and cancellation boundary as the
  primary control command;
- snapshot and restore authorization and service ownership;
- exact capture/publication closure across Observation, Scene, Frame,
  Geometry, and `ControlContext`;
- direct end-effector pose and navigation command spaces;
- physical actuator overlap, arbitration, preemption, and safe terminal
  behavior across resource groups;
- Reset/revoke terminal results and reacquisition of a new generation; and
- service major-version and capability negotiation.

An unresolved, ambiguous, stale, lossy, or unsupported mapping returns a typed
error during compile, prepare, capture, or encoding before control submission.
The adapter must not guess a joint order, unit, frame, controller, command
space, target, dependency, generation, attachment effect, recovery mechanism,
or safe-stop policy. Compatibility annotations record provenance and migration
status only; they never authorize execution or make an incompatible value
compatible.

### 4. Mission Task and UniSolver remain unchanged in ownership

Mission Task continues to own Task admission, closed Action recipes, deterministic
Motion order, retry and rollback decisions, attachment state observed through
successful Motions, and semantic results. UniSolver remains a private
`fastsim_plugin_mission.task.unisolver` subsystem owned for one Task execution.

Neither layer receives `PluginBinding`, `PluginRuntimeContext`, a public
service broker, `ControlTargetDescriptor`, `ScopedControlSession`,
`ControlContext`, Geometry leases, backend objects, or callbacks into FastSim.
They receive only complete project-owned immutable snapshots and return
project-owned planning or motion intent values. The SDK migration does not
justify changing Task, Action, Motion, Planner, CollisionWorld, or solver
semantics.

### 5. Spelling and configuration ownership are explicit

`behaviour` remains the canonical spelling in Scenario-owned configuration,
frozen plans, errors, and documentation, as decided by ADR 0006. The Scenario
decoder does not silently accept `behavior` as an alias.

If the target FastSim manifest, feature bundle, or Scenario service uses the
SDK-defined spelling `behavior`, the adapter performs one explicit, versioned
boundary mapping to Scenario `behaviour`. SDK keys remain spelled exactly as
defined by FastSim; project-owned keys remain spelled exactly as defined by
Scenario. No mixed spelling is stored in the admitted Task or private plan.

FastSim owns scene identity, component selection, instance bindings, service
and resource access, session policy, backend capability, and the run launch
mode. Scenario private configuration owns Task/behaviour resources, Planner
selection, annotation policy, and the separately frozen evaluation branch. A
legacy Scenario `scene` field may temporarily be retained only as a checked
compatibility assertion against FastSim authority, never as an independent
source of physical truth or permission.

### 6. Manifest and lifecycle follow the target contract

The supported target package publishes a complete `fastsim-component/2`
manifest, component index, installed runtime factory, and the required Entry
Points. The manifest truthfully declares the Plugin role, Scenario inputs,
binding policy, required and optional versioned services, control-target
discovery, session defaults, closed private config schema, and variants. The
short authoring format may be added later; it is not required for the first
target integration.

The installed factory is lightweight and performs no heavy I/O or worker
startup. The target lifecycle is `prepare`, `start`, `stop`, and `close`:

- `prepare` validates the binding and private plan, obtains scoped services,
  resolves target descriptors, and creates but does not run workers;
- `start` opens the scoped control session, starts heartbeat and bounded
  background execution, and does not wait on simulation progress;
- `stop` prevents new work, requests bounded cancellation and authoritative
  query/reconciliation, and attempts every independent cleanup action even if
  one fails; and
- `close` is idempotent and releases all remaining tasks, sessions,
  subscriptions, leases, Planner clients, and other Plugin-owned resources
  after any earlier success or failure.

The current `compile`, `prepare`, `run`, and `stop` implementation may remain as
an internal single-use execution engine behind the adapter during migration. It
is not itself declared to implement the target lifecycle. On Reset or
generation change, the initial target integration fails or cancels the current
single-use execution deterministically, reconciles outstanding control, closes
old-generation resources, clears dynamic state, and lets the Host create a new
Plugin instance. Transparent continuation across Reset requires a separate
accepted decision.

### 7. ExecutionPlan/Lock and Scenario private plan have separate authority

FastSim's `ExecutionPlan` and run lock are the sole platform authority for the
resolved component and version, manifest digest, variant, instance binding,
service versions, access grants, session policy, generation-independent
resource authorization, and deployment limits. Scenario must not reconstruct
or override those facts from private config.

`FrozenPluginPlan` remains a Scenario-private, digest-authenticated value for
the admitted Task, materialized pose data, locked Plugin-owned Planner/resource
dependencies, Scenario annotations, and independently frozen `behaviour` and
`evaluation` branches. It is not a FastSim `ExecutionPlan`, `PluginBinding`, or
run lock. It may be referenced by digest or carried as a bounded private
artifact/config value in the platform plan, according to the final SDK
contract.

At prepare, the adapter cross-checks Plugin ID/version, scene identity,
bindings, required capabilities, private-plan digest, and any referenced
artifact digest against the authoritative `PluginBinding`. A mismatch fails
before workers, sessions, Geometry leases, or control submissions are created.
Neither lock embeds live clients, sessions, credentials, native handles, or
mutable runtime state.

## Transition strategy

Migration proceeds in bounded stages:

1. Inventory and quarantine same-named internal DTOs and ports. Introduce clear
   Scenario-owned names and keep any necessary old import only in a versioned,
   documented compatibility namespace.
2. Represent Motion output as a project-owned semantic intent with explicit
   units, frames, resource needs, and provenance, while preserving existing
   Mission Task and UniSolver behavior.
3. Resolve the fail-closed target-contract items above and add contract tests
   for target selection, capture consistency, Geometry materialization,
   admission/result separation, cancellation reconciliation, Reset, revoke,
   and cleanup.
4. Implement the sole SDK adapter and target lifecycle wrapper. Compare legacy
   fake-port execution and SDK-adapter execution by physical intent and final
   result, not by equality of their DTO layouts.
5. Publish and validate the full target manifest, Registry entries, factory,
   wheel contents, and installed-Plugin path before making it the default.
6. Remove legacy root exports and the legacy manifest only after consumers have
   migrated and the target vertical slice has direct evidence.

During the transition, a compatibility path may adapt project-owned values to
the target SDK, but no target SDK value is adapted back into a long-lived
domain object or serialized private plan. New features are implemented against
the target boundary only; the legacy seam receives no new wire semantics.

## Consequences

The repository can preserve its deterministic Task and planning implementation
while adopting FastSim's authoritative service, control, and lifecycle model.
The cost is an explicit adapter and a temporary compatibility surface, but type
identity and authority remain unambiguous. Unsupported target behavior fails
before side effects instead of being guessed, and future SDK evolution remains
localized to the adapter, manifest, and conformance tests.

# ADR 0007 — FastSim 适配器与存储边界

- 状态：已接受
- 日期：2026-08-23
- 扩展：ADR 0004、ADR 0005 与 ADR 0006

## 背景

目标 FastSim Plugin 合同提供 `fastsim-component/2`、
`PluginBinding`、`PluginRuntimeContext`、限定作用域的公共服务、可移植
Geometry value、`ControlTargetDescriptor`、`ScopedControlSession`、
`ControlContext` 与标准的基于 Track 的 `ControlChunk`。

本仓库的实现早于可安装 SDK 出现，因此为确定性开发与测试定义了
项目自有的结构化 port 和 DTO。其中若干 value 使用了目标 SDK 也会使用的
名称，但二者表示的抽象不同。例如，`scenario.control.ControlChunk` 是包含高层
command 的 Scenario command batch，而不是目标 FastSim 基于 Track 的 wire value。
同样，当前的 `PluginRuntimeContext`、`ControlTicket`、`ControlResult`、
`GeometryClient`、`GeometrySnapshotRequest` 和 `GeometryServiceSnapshot` 是项目
自有 seam，不是 FastSim SDK 合同。

若把这些 value 视为 SDK 类型的早期版本，会产生意外的公共兼容性义务，也会让
generation、dependency、target、controller、axis、unit 与 session identity 等带有权威
的字段在 FastSim 外部被猜测。迁移必须保留现有 Mission Task 与 UniSolver 所有权
边界，同时避免 Plugin 被这些内部 DTO 形状锁死。

## 决策

### 1. FastSim SDK 仅存在于适配器边界

只有 `scenario.adapters` 下的薄 adapter 可以导入目标 FastSim SDK，或保留 SDK
service wrapper、session、submission、subscription、resource lease 及其他带 capability
的对象。`fastsim_plugin_mission.task`、`fastsim_plugin_mission.task.unisolver` 以及该 adapter 外部的 Scenario domain/runtime
逻辑不得导入 FastSim，也不得存储 SDK 对象。

adapter 把 SDK value 转换为项目自有、冻结且带 slots 的 value，并暴露项目自有
port；这些 port 的可预期失败使用仓库的强类型 `Result` 代数。外部 exception 仅在
该 adapter 中被捕获，并转换为强类型 `Err`；在可用时保留 origin、稳定 code、
retryability、revision 与 trace context。

`ScenarioRuntimeStore` 是 `AsyncTaskRuntime` 可见的唯一实时 world protocol；
`PlannerPort` 继续作为独立的项目自有 planning dependency。当前
`ServiceBackedRuntimeStore` 组合低层 `*AdapterPort` driver，并持有精确 revision
capture、Geometry cache、single-flight control state、recovery coordination 与默认
拒绝的 generation 处理。runtime 绝不取得这些 driver 或遗留 context。

SDK capability 对象只属于 lifecycle 局部状态，绝不序列化进 Scenario 私有 plan，
不缓存为 domain state，也不传递给 Mission Task 或 UniSolver。store 可以保存项目自有的
adapter-port facade，但绝不直接保存 SDK capability 对象；持久化或缓存的 store state
只包含不可变 value、digest、可移植 identity、revision 与有界派生数据。Reset、
generation 变更、service revoke 或 close 会使这些 facade 后方的所有 SDK session、
subscription、submission 与 lease 失效；它们不会修改已准入的 Task。

### 2. 现有同名 DTO 是内部遗留 value

现有 Scenario DTO 与 Protocol 是 `scenario-internal/0.1` value。即使类或字段同名，
它们也不与目标 FastSim SDK 类型具有 wire 兼容性、ABI 兼容性或可替换性。

具体而言：

- 现有 `scenario.control.ControlChunk` 是 Scenario motion/control intent，不是
  `fastsim.control.ControlChunk`；
- `ControlTicket` 与 `ControlResult` 没有实现目标中 admission 与 execution result
  分离的模型；
- `PluginRuntimeContext`、`PluginPrepareContext` 与 `PluginCompileContext` 是项目
  自有 port 集合，不是 FastSim context；
- `GeometryClient`、`GeometrySnapshotRequest` 与 `GeometryServiceSnapshot` 是内部聚合
  snapshot seam，不是目标 catalog、transforms、resource lease 与 delta API；以及
- `ResolvedBinding.role` 描述内部 entity category，不是目标 FastSim binding role。

在真实 SDK 成为受支持的部署路径前，必须重命名这些 value，或将其移入显式带版本
的 compatibility namespace。临时 compatibility export 必须标记为 internal、legacy、
non-wire-compatible，并预定删除时间。它们不得 subclass、alias、register 为 SDK 类型，
也不得依靠 structural duck typing 伪装成 SDK 类型。

每次到 SDK value 的转换都必须由显式 adapter function 完成，并返回强类型
`Result`。转换可能需要 `ControlTargetDescriptor`、不透明的权威 `ControlContext`、
限定作用域的 session 和 Plugin provenance；converter 不得用 legacy DTO 合成缺失的权威信息。

### 3. 未决的目标映射集中管理并默认拒绝

所有目标合同兼容性决策都集中在一个 FastSim adapter 层和一份经审查的兼容矩阵中。
它们不得分散到 Action recipe、Planner 代码、Mission Task、UniSolver backend、私有 config 或临时
call-site fallback 中。

在目标 SDK 提供已接受合同之前，以下映射被明确视为尚未决定：

- attachment 成功与主控制命令处于同一权威边界和取消边界的方式；
- snapshot/restore 的授权和 service 所有权；
- Observation、Scene、Frame、Geometry 与 `ControlContext` 之间精确的 capture/publication 闭包；
- 直接 end-effector pose 和 navigation command space；
- resource group 之间的物理 actuator 重叠、仲裁、preemption 与安全 terminal behavior；
- Reset/revoke 的终态结果与新 generation 的重新获取；以及
- service major version 与 capability 协商。

未解决、有歧义、过期、有损或不受支持的映射，必须在提交控制之前于 compile、
prepare、capture 或 encoding 阶段返回强类型错误。adapter 不得猜测 joint order、unit、
frame、controller、command space、target、dependency、generation、attachment effect、recovery
mechanism 或 safe-stop policy。compatibility annotation 只记录 provenance 与迁移状态；它们
绝不授权执行，也不会让不兼容的 value 变得兼容。

### 4. Mission Task 与 UniSolver 的所有权保持不变

Mission Task 继续拥有 Task 准入、封闭 Action recipe、确定性 Motion 顺序、retry/rollback 决策、
通过成功 Motion 观察到的 attachment state 和语义结果。UniSolver 仍是为一次 Task 执行所有的
私有 `fastsim_plugin_mission.task.unisolver` 子系统。

两层都不会取得 `PluginBinding`、`PluginRuntimeContext`、public service broker、
`ControlTargetDescriptor`、`ScopedControlSession`、`ControlContext`、Geometry lease、backend 对象
或回调 FastSim 的 callback。它们只接收完整的项目自有不可变 snapshot，并返回项目自有的
planning 或 motion intent value。SDK 迁移不能作为改变 Task、Action、Motion、Planner、
CollisionWorld 或 solver 语义的理由。

### 5. 拼写与配置所有权必须明确

按 ADR 0006 的决策，`behaviour` 继续是 Scenario 自有 config、frozen plan、error 和文档中
的规范拼写。Scenario decoder 不会静默接受 `behavior` 作为别名。

如果目标 FastSim manifest、feature bundle 或 Scenario service 使用 SDK 规定的 `behavior` 拼写，
adapter 会在边界执行一次显式且带版本的映射，转换为 Scenario `behaviour`。SDK key
严格保留 FastSim 定义的拼写；项目自有 key 严格保留 Scenario 定义的拼写。已准入 Task
或私有 plan 中不存储混合拼写。

FastSim 拥有 scene identity、component selection、instance binding、service/resource access、session
policy、backend capability 和 run launch mode。Scenario 私有 config 拥有 Task/behaviour resource、
Planner selection、annotation policy 与单独冻结的 evaluation branch。遗留 Scenario `scene` 字段
可以临时保留，但只能作为对 FastSim 权威信息的受检兼容性断言，绝不能成为独立的
物理事实或权限来源。

### 6. Manifest 与 lifecycle 遵循目标合同

受支持的目标 package 发布完整 `fastsim-component/2` manifest、component index、已安装
runtime factory 和所需 Entry Point。manifest 必须如实声明 Plugin role、Scenario input、binding
policy、必需与可选的带版本 service、control target discovery、session default、封闭私有
config schema 与 variant。短 authoring format 可以之后增加；首次目标集成不依赖它。

已安装 factory 必须轻量，不执行重型 I/O，也不启动 worker。目标 lifecycle 为
`prepare`、`start`、`stop` 与 `close`：

- `prepare` 验证 binding 与私有 plan，获取 scoped service，解析 target descriptor，并创建但不
  运行 worker；
- `start` 打开 scoped control session，启动 heartbeat 和有界 background execution，且不等待
  simulation progress；
- `stop` 阻止新工作，请求有界取消与权威 query/reconciliation，并在任一操作失败时仍尝试
  所有相互独立的清理操作；以及
- `close` 幂等地释放所有剩余 task、session、subscription、lease、Planner client 与其他
  Plugin 自有资源，无论前面阶段成功还是失败。

迁移期间，当前 `compile`、`prepare`、`run` 与 `stop` 实现可以作为 adapter 后的内部单次
execution engine 保留，但不声称其自身实现了目标 lifecycle。遇到 Reset 或 generation 变更时，
首版目标集成会以确定方式使当前单次执行失败或取消，对账 outstanding control，关闭旧
generation 资源，清空动态状态，并由 Host 创建新 Plugin instance。跨 Reset 透明继续需要另一项
已接受决策。

### 7. ExecutionPlan/Lock 与 Scenario 私有 plan 拥有不同权威

FastSim `ExecutionPlan` 与 run lock 是以下平台事实的唯一权威：已解析 component/version、
manifest digest、variant、instance binding、service version、access grant、session policy、与 generation
无关的 resource authorization 与 deployment limit。Scenario 不得从私有 config 重建或覆盖这些事实。

`FrozenPluginPlan` 继续是 Scenario 私有且由 digest 认证的 value，用于已准入 Task、已物化
pose 数据、已锁定 Plugin 自有 Planner/resource dependency、Scenario annotation 与独立冻结的
`behaviour`/`evaluation` branch。它不是 FastSim `ExecutionPlan`、`PluginBinding` 或 run lock。
根据最终 SDK 合同，平台 plan 可以通过 digest 引用它，或把它作为有界私有 artifact/config value
携带。

adapter 在 prepare 阶段将 Plugin ID/version、scene identity、binding、required capability、private-plan
digest 与任何被引用 artifact digest 同权威 `PluginBinding` 交叉检查。不匹配时，在创建
worker、session、Geometry lease 或 control submission 前失败。两种 lock 都不嵌入 live client、
session、credential、native handle 或可变 runtime state。

## 迁移策略

迁移按有界阶段进行：

1. 清点并隔离同名内部 DTO 与 port。引入清晰的 Scenario 自有名称，必要的旧 import 只保留在
   带版本且有文档的 compatibility namespace 中。
2. 把 Motion 输出表示为项目自有 semantic intent，显式记录 unit、frame、resource need 与
   provenance，同时保留现有 Mission Task 与 UniSolver 行为。
3. 解决上述默认拒绝的目标合同事项，并为 target selection、capture consistency、Geometry
   materialization、admission/result separation、cancellation reconciliation、Reset、revoke 与 cleanup
   添加合同测试。
4. 实现唯一 SDK adapter 与目标 lifecycle wrapper。按物理 intent 和最终结果对比 legacy fake-port
   execution 与 SDK-adapter execution，不要比较两者 DTO layout 是否相等。
5. 在将目标路径设为默认之前，发布并验证完整目标 manifest、Registry entry、factory、wheel
   内容和 installed-Plugin 路径。
6. 只有在 consumer 已迁移且目标纵切拥有直接证据后，才删除 legacy root export 和 legacy manifest。

迁移期间，compatibility path 可以把项目自有 value 适配到目标 SDK，但不会把目标 SDK
value 适配回长期 domain object 或序列化私有 plan。新功能只针对目标边界实现；legacy seam
不再增加新 wire 语义。

## 后果

仓库可以在采用 FastSim 权威 service、control 与 lifecycle 模型的同时，保留确定性 Task 与
planning 实现。代价是一层显式 adapter 与临时 compatibility surface，但 type identity 与 authority
仍清晰无歧义。不受支持的目标行为会在产生副作用前失败，而不是被猜测；未来 SDK 演进也会
被限定在 adapter、manifest 与 conformance test 中。
