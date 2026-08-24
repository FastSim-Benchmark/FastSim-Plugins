# ADR 0009 — FastSim Mission product identity

- Status: Accepted
- Date: 2026-08-24
- Supersedes: only the product-naming decision in ADR 0006

## Context

FastSim Core uses Scenario as the authoritative name for the physical scene and
the immutable `behavior` and `evaluation` inputs. Calling the executable plugin
itself Scenario conflates those inputs with the component that interprets them.
The plugin owns Task, Action, Motion, planning, retry, rollback, and future
evaluation semantics; it does not own FastSim's physical Scenario authority.

The implementation was imported into the official FastSim Plugins monorepo as a
content snapshot without its former Git history or remote. A stable product
identity is required before the target V2 package and lifecycle are implemented.

## Decision

- The product display name is **FastSim Mission**.
- The distribution and source directory are `fastsim-plugin-mission`.
- The target component ID is `plugin://fastsim/mission`.
- The target installed entry-point key is `fastsim.mission`.
- The target public implementation package is `fastsim_plugin_mission`.
- The existing `scenario` package and `ScenarioPlugin` class remain temporary
  compatibility implementation details until the V2 factory and lifecycle
  migration is completed explicitly.
- `fastsim_plugin_mission.task` remains the complete internal Task implementation, and
  `fastsim_plugin_mission.task.unisolver` remains its private solver subsystem.
- FastSim's public `behavior` Scenario section is translated at the adapter
  boundary to the existing internal `behaviour` terminology.

## Consequences

ADR 0006 continues to govern the separation between behavior and evaluation,
but its decision to name the product and Python package `scenario` is replaced.
The compatibility manifest may expose the new component ID during migration; it
does not claim conformance with `fastsim-component/2`. The V2 catalog, factory,
`prepare/start/stop/close` lifecycle, package layout, and installed-distribution
tests remain separate verified work.

# ADR 0009 — FastSim Mission 产品身份

- 状态：已接受
- 日期：2026-08-24
- 取代范围：仅取代 ADR 0006 中的产品命名决策

## 背景

FastSim Core 使用 Scenario 表示权威物理场景以及不可变的 `behavior`、`evaluation`
输入。如果可执行插件本身也叫 Scenario，就会混淆输入与解释输入的组件。该插件持有
Task、Action、Motion、规划、重试、回滚和未来 evaluation 语义，但不持有 FastSim
物理 Scenario 的权威。

实现已作为不含旧 Git 历史和 remote 的内容快照导入官方 FastSim Plugins monorepo。
在实现目标 V2 package 与 lifecycle 前，需要先确定稳定的产品身份。

## 决策

- 产品展示名为 **FastSim Mission**。
- distribution 与源码目录为 `fastsim-plugin-mission`。
- 目标 component ID 为 `plugin://fastsim/mission`。
- 目标安装 entry-point key 为 `fastsim.mission`。
- 目标公开实现 package 为 `fastsim_plugin_mission`。
- 在显式完成 V2 factory 与 lifecycle 迁移前，现有 `scenario` package 和
  `ScenarioPlugin` class 只作为临时兼容实现细节保留。
- `fastsim_plugin_mission.task` 继续作为完整的内部 Task 实现，`fastsim_plugin_mission.task.unisolver` 继续作为其私有
  solver 子系统。
- FastSim 公开 Scenario section 使用 `behavior`；adapter 边界负责把它转换为现有
  内部术语 `behaviour`。

## 后果

ADR 0006 继续约束 behavior 与 evaluation 的状态隔离，但其中把产品和 Python
package 命名为 `scenario` 的决策被本 ADR 取代。兼容 manifest 可在迁移期间暴露新的
component ID，但这不表示它已符合 `fastsim-component/2`。V2 catalog、factory、
`prepare/start/stop/close` lifecycle、package layout 及 installed-distribution 测试仍是
后续需要单独验证的工作。
