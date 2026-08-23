# ADR 0003 — Consolidate Task implementation under RuleTask

- Status: Accepted
- Date: 2026-08-20
- Supersedes: ADR 0001 D029 and ADR 0002's `task_execution` facade decision

## Context

The Task implementation was spread across root-level packages such as
`config`, `actions`, `motions`, and `runtime`, while its direct UniSolver
ownership bridge lived in a separate `_unisolver` package. Although
`TaskExecution` already created and owned one `UniSolverSession`, the source
layout obscured that the configuration, runtime, and solver composition form
one RuleTask subsystem.

## Decision

- Place the complete Task implementation under the `ruletask` namespace,
  alongside the sibling `unisolver` namespace.
- Keep Task configuration, Actions, Motions, pose admission, ports, recovery,
  execution runtime, and the Task-to-UniSolver composition bridge beneath
  `ruletask`.
- Place the ownership bridge at `ruletask.solver`. `TaskExecution` directly
  creates, retains, cancels, and closes its `UniSolverSession`; applications do
  not compose or inject that session.
- Keep `unisolver` independent as the supported solver-extension namespace.
  It receives only immutable, revisioned values pushed by RuleTask and never
  receives `SimulatorPort`.
- Make `ruletask` the supported application API. Remove the former
  `task_execution` package rather than retaining a second top-level facade.
- Treat the repository directory as the Agent project root. Do not introduce
  an enclosing `agent` Python package around `ruletask` and `unisolver`.

## Consequences

Task implementation module identities now begin with `ruletask.`. Root-level
Task implementation packages, `_unisolver`, and `task_execution` no longer
ship. Application code imports `ruletask`; this is an explicitly authorized
breaking import change. Solver extension code continues to import `unisolver`
and remains independent of RuleTask internals.

# ADR 0003 — 将 Task 实现收拢到 RuleTask

- 状态：已接受
- 日期：2026-08-20
- 取代：ADR 0001 D029，以及 ADR 0002 中的 `task_execution` facade 决策

## 背景

Task 实现原本分散在 `config`、`actions`、`motions`、`runtime` 等根级 package
中，而直接持有 UniSolver 的桥接层位于单独的 `_unisolver` package。虽然
`TaskExecution` 已经创建并持有一个 `UniSolverSession`，源码布局没有清楚表达
配置、运行时与 solver composition 共同组成一个 RuleTask 子系统。

## 决策

- 将完整 Task 实现放入 `ruletask` 命名空间，并与同级 `unisolver` 命名空间并列。
- Task 配置、Action、Motion、pose admission、port、recovery、execution runtime
  以及 Task 到 UniSolver 的 composition bridge 都位于 `ruletask` 下。
- 持有关系桥接层位于 `ruletask.solver`。`TaskExecution` 直接创建、保存、取消并
  关闭自己的 `UniSolverSession`；应用不单独组装或注入该 session。
- `unisolver` 继续作为独立且受支持的 solver 扩展命名空间。它只接收 RuleTask
  推送的不可变、带 revision 的值，绝不接收 `SimulatorPort`。
- `ruletask` 成为受支持的应用 API；移除原 `task_execution` package，不保留第二
  个顶层 facade。
- 仓库目录本身就是 Agent 项目根目录，不在 `ruletask` 与 `unisolver` 外再增加
  `agent` Python package。

## 后果

Task 实现的模块标识现在以 `ruletask.` 开头。根级 Task 实现 package 与
`_unisolver`、`task_execution` 均不再随包发布。应用代码改为导入 `ruletask`，
这是用户明确授权的破坏性导入变更。solver 扩展代码继续导入 `unisolver`，并保持
独立于 RuleTask 内部实现。
