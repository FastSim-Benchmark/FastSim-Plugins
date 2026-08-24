# ADR 0006 — Scenario Plugin modes

- Status: Accepted
- Date: 2026-08-21

## Context

A benchmark scenario has two inseparable views: the robot performs a Task and
the benchmark evaluates the resulting episode. Both views refer to the same
scene identity and must observe the same FastSim world revisions, but they do
not own the same mutable state. Behaviour owns execution state, control tickets,
retry state, attachments, and its derived collision-model cache. Evaluation
will own scoring and benchmark state. Evaluation semantics are not yet defined.

The existing `scenario` implementation compiled one control Task from a
flat Plugin configuration. Putting evaluation inside `TaskConfig` would couple
benchmark policy to Action/Motion execution and contradict the strict Mission Task
boundary.

## Decision

- The FastSim Plugin is named `scenario` and keeps `scenario` as its
  Python implementation package.
- Configuration has one strict, versioned `scenario` document with an opaque
  `scene` resource identity and optional `behaviour` and `evaluation` branches.
  At least one branch is required. `behaviour` is the canonical spelling.
- FastSim supplies `ScenarioLaunch(mode, scene)` during preparation. Mode is
  launch information, not a configuration flag. One Plugin instance runs one
  selected mode even when both branches are configured. FastSim must retain the
  launch value in episode provenance; the Plugin plan digest authenticates the
  available branches rather than duplicating the selected mode.
- `FrozenPluginPlan` authenticates the common scene plus independently frozen
  behaviour and evaluation branches. An evaluation-only compile does not load
  a Task, resolve entities, lock planners, or derive control requirements.
- Behaviour reuses the existing admitted Task, planner, Observation, Geometry,
  Control, recovery, and pose interfaces. Its runtime retains the Task-local
  collision cache and attachment state described by ADR 0005.
- A future evaluation runtime will consume the same FastSim-authoritative,
  revisioned Observation and Geometry information through read-only ports, but
  it will own separate evaluation state. No behaviour cache or mutable state is
  shared between modes.
- Evaluation configuration is currently limited to a strict versioned `spec`
  resource identity. Selecting a configured evaluation returns the typed
  `MODE_NOT_IMPLEMENTED` lifecycle error. Selecting an absent branch returns
  `MODE_NOT_CONFIGURED`; a launch/config scene mismatch returns
  `SCENE_MISMATCH`; malformed launch information returns `LAUNCH_INVALID`. The
  Plugin never emits a placeholder score.
- Physical truth—entity identity, frames, units, timestamps, revisions, poses,
  and geometry—comes from FastSim. Behaviour-only planning tolerances and
  collision policy remain in behaviour dependencies. Future scoring thresholds
  and success predicates belong to evaluation.

## Consequences

Mission Task remains execution-only and requires no Evaluator or Behaviour domain
objects. Configuration can be behaviour-only, evaluation-only, or contain both,
while runtime selection remains explicit and reproducible. The current manifest
still advertises control-producer defaults because evaluation execution is not
implemented. Before enabling evaluation, the FastSim manifest/session contract
must support mode-derived observation and lease requirements so evaluation-only
runs do not receive control authority.

# ADR 0006 — Scenario Plugin 模式

- 状态：已接受
- 日期：2026-08-21

## 背景

一个 benchmark scenario 有不可分割的两个视角：机器人执行 Task，benchmark 对该
episode 的结果进行评测。两者引用同一个 scene identity，并且必须观察同一批
FastSim world revision，但不持有相同的可变状态。Behaviour 持有执行状态、control
ticket、retry 状态、attachment 和派生 collision-model cache；Evaluation 将持有
评分与 benchmark 状态。目前尚未定义 Evaluation 的具体语义。

现有 `scenario` 从扁平 Plugin 配置编译一个控制 Task。如果把 evaluation
放进 `TaskConfig`，benchmark policy 会与 Action/Motion 执行耦合，也会破坏严格的
Mission Task 边界。

## 决策

- FastSim Plugin 名称为 `scenario`，Python 实现 package 继续使用
  `scenario`。
- 配置包含一个严格、带版本的 `scenario` 文档；其中 `scene` 是不透明资源标识，
  `behaviour` 与 `evaluation` 是可选分支，但至少需要一个。规范拼写为
  `behaviour`。
- FastSim 在 prepare 时提供 `ScenarioLaunch(mode, scene)`。mode 是启动信息，不是
  配置开关。即使同时配置两个分支，一个 Plugin 实例也只运行所选的一种模式。
  FastSim 必须把该启动值保存在 episode provenance 中；Plugin plan digest 认证可用
  分支，不重复保存所选 mode。
- `FrozenPluginPlan` 同时认证公共 scene 与独立冻结的 behaviour/evaluation 分支。
  evaluation-only 编译不会加载 Task、解析 entity、锁定 planner 或推导控制需求。
- Behaviour 复用现有 admitted Task、planner、Observation、Geometry、Control、
  recovery 与 pose 接口；其 runtime 继续持有 ADR 0005 定义的 Task 局部 collision
  cache 与 attachment 状态。
- 未来 Evaluation runtime 将通过只读 port 使用同一份由 FastSim 掌权、带 revision
  的 Observation 与 Geometry 信息，但持有独立 evaluation 状态。两种模式之间不
  共享 behaviour cache 或任何可变状态。
- Evaluation 配置目前只允许严格、带版本的 `spec` 资源标识。启动已配置的
  evaluation 时返回类型化 `MODE_NOT_IMPLEMENTED`；选择未配置分支时返回
  `MODE_NOT_CONFIGURED`；启动 scene 与配置不一致时返回 `SCENE_MISMATCH`。Plugin
  对畸形启动信息返回 `LAUNCH_INVALID`，并且绝不生成占位评分。
- entity identity、frame、unit、timestamp、revision、pose 和 geometry 等物理事实
  由 FastSim 提供。Behaviour 专属的规划容差与碰撞 policy 留在 behaviour 依赖；
  未来评分阈值与成功判据归 evaluation。

## 后果

Mission Task 继续只负责执行，不需要引入 Evaluator 或 Behaviour domain object。配置可
以 behaviour-only、evaluation-only 或双分支形式存在，而运行选择保持显式、可复现。
由于 evaluation 执行尚未实现，当前 manifest 仍声明 control-producer 默认权限。
启用 evaluation 前，FastSim manifest/session 契约必须支持按模式派生 observation 与
lease 要求，保证 evaluation-only 运行不会取得控制权限。
