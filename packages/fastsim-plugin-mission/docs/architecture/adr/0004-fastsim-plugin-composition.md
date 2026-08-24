# ADR 0004 — FastSim Plugin composition and nested UniSolver

- Status: Accepted
- Date: 2026-08-20
- Supersedes: ADR 0002's separate solver-extension API and the sibling
  `unisolver` namespace decisions in ADR 0003

## Context

Agent is deployed as a third-party FastSim Rule-based control Plugin. FastSim
owns Plugin discovery, lifecycle, observation authorization, control
arbitration, safety, and execution. This repository owns Task, Action, Motion,
planning, retry policy, recovery decisions, and long-running Task state.

The previous repository layout exposed `fastsim_plugin_mission.task` and `unisolver` as sibling
product namespaces. That layout implied that UniSolver was independently
composed and supported, although every solver session is created, updated,
cancelled, and closed by Mission Task for one Task execution.

## Decision

- Make the FastSim Rule-based Plugin the deployment composition root. The
  Plugin consumes authorized observations and emits only FastSim standard
  control chunks through its scoped control session.
- Keep FastSim SDK imports and wire conversion in a thin `scenario`
  adapter package. `fastsim_plugin_mission.task` and its solver code must not import FastSim SDK or
  simulator backend objects.
- Keep the complete Task implementation under `fastsim_plugin_mission.task`.
- Move the entire UniSolver implementation below `fastsim_plugin_mission.task.unisolver`, including
  `arm`, `core`, `navigation`, and `backends`.
- Remove the root-level `unisolver` package and do not provide a compatibility
  facade. UniSolver is a private Mission Task subsystem, not a separately supported
  product API.
- Discover optional solver backends through the internal
  `fastsim_plugin_mission.task.unisolver.backends` entry-point group.
- Preserve direct Task ownership of each solver session. UniSolver receives
  only immutable, revisioned planning values pushed by Mission Task and never
  receives a FastSim context, control session, Simulator port, callback, or
  implicit world-read capability.

## Consequences

The supported deployment path starts at the FastSim Plugin entry point rather
than asking an upstream application to implement `SimulatorPort`. Mission Task
remains independently testable with fake ports, but those ports are internal
test and adapter seams rather than the FastSim public contract.

All imports, backend entry points, package tests, documentation, and examples
must use `fastsim_plugin_mission.task.unisolver`. Existing top-level `unisolver` imports break
intentionally. Plugin configuration and locked plans contain only serializable,
immutable values; live registries, sessions, clients, credentials, and backend
objects are created at the appropriate adapter or prepare boundary.

# ADR 0004 — FastSim Plugin 组合根与内嵌 UniSolver

- 状态：已接受
- 日期：2026-08-20
- 取代：ADR 0002 中独立 solver 扩展 API 的决策，以及 ADR 0003 中
  `unisolver` 与 `fastsim_plugin_mission.task` 同级的决策

## 背景

Agent 以第三方 FastSim Rule-based 控制 Plugin 的形式部署。FastSim 负责 Plugin
发现、生命周期、Observation 授权、控制仲裁、安全和执行；本仓库负责 Task、
Action、Motion、规划、重试策略、恢复决策和长程 Task 状态。

此前仓库把 `fastsim_plugin_mission.task` 与 `unisolver` 暴露为同级产品命名空间，这会让人误以为
UniSolver 可以独立组合并作为独立产品受到支持；实际上每个 solver session 都由
Mission Task 为一次 Task 执行创建、更新、取消和关闭。

## 决策

- 以 FastSim Rule-based Plugin 作为部署组合根。Plugin 只消费经过授权的
  Observation，并通过 scoped control session 输出 FastSim 标准 ControlChunk。
- FastSim SDK 导入与 wire conversion 仅位于薄的 `scenario` adapter
  package。`fastsim_plugin_mission.task` 及其 solver 代码不得导入 FastSim SDK 或仿真 backend 对象。
- 完整 Task 实现继续位于 `fastsim_plugin_mission.task` 下。
- 将全部 UniSolver 实现迁入 `fastsim_plugin_mission.task.unisolver`，包括 `arm`、`core`、
  `navigation` 和 `backends`。
- 删除根级 `unisolver` package，且不提供兼容 facade。UniSolver 是 Mission Task 的
  私有子系统，不再是单独受支持的产品 API。
- 可选 solver backend 通过内部 `fastsim_plugin_mission.task.unisolver.backends` entry-point group
  发现。
- 保持 Task 对每个 solver session 的直接持有关系。UniSolver 只接收 Mission Task
  推入的不可变、带 revision 的规划 value，绝不接收 FastSim context、control
  session、Simulator port、callback 或隐式 world-read 能力。

## 后果

受支持的部署路径从 FastSim Plugin 入口开始，不再要求上游应用实现
`SimulatorPort`。Mission Task 仍可通过 fake port 独立测试，但这些 port 是内部测试与
adapter seam，而不是 FastSim 公共合同。

所有 import、backend entry point、package test、文档和示例都必须使用
`fastsim_plugin_mission.task.unisolver`。旧的顶层 `unisolver` import 有意失效。Plugin 配置与锁定计划
只包含可序列化、不可变的 value；live registry、session、client、credential 和
backend 对象在对应 adapter 或 prepare 边界创建。
