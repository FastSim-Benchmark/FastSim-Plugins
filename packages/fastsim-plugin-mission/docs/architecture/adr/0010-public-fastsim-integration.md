# ADR 0010: public FastSim integration

- Status: Accepted
- Task syntax superseded by [Mission Blueprint /3](../../design/blueprint.md).
- Date: 2026-08-24
- Supersedes the public interface and naming decisions in ADRs 0003, 0004,
  0006, 0007, and 0009 where they conflict with this decision.

## Decision

The product and plugin are FastSim Mission. The only installed top-level import
package is `fastsim_plugin_mission`; former standalone implementation namespaces
are not distributions, top-level packages, entry points, or public configuration
layers.

FastSim authoring uses `scenario.behavior.task`, where `task` is directly the
ordered Action list. It does not use `behavior.actions`, a Task schema marker,
or an external Task envelope. Internal Action/Motion models remain private
implementation details.

Mission integrates only through the installed `fastsim.components` and
`fastsim.plugins` entry points and the public `fastsim-plugin-runtime/1` SPI.
It may use only the services granted in the compiled `PluginBinding`. A feature
whose public FastSim authority or provenance contract is absent must fail during
admission; Mission must not import Core internals or patch Core.

Version 0.1.0 closes the direct joint path with `scenario.read`,
`control.targets`, `planning.capture`, and `control`. Attachment mutation,
checkpoint/restore, planner locking, generic Task/pose resources, and object
bindings are recorded as Core interface gaps.

Version 0.1.1 replaces the direct-motion capture dependency with locked
Scenario pose/initial-joint state plus the scoped control context. This keeps
direct joint and embedded-base navigation independent of collision-geometry
admission; planned Motions still require a future planner grant.

Version 0.1.11 closes the previously recorded pose/arm-submission and
attachment-mutation gaps without weakening this decision. Mission-owned cuRobo
planning uses Core's standard strict revalidation and one-shot planning
submission handle; attachment tails use only the granted public
`scene.command` service and authoritative post-command capture. Checkpoint,
general planner discovery/resource grants, and dynamic object bindings remain
gaps.

## 决策

产品和插件统一命名为 FastSim Mission。唯一安装后的顶层 import package 是
`fastsim_plugin_mission`；原有独立实现命名空间不再作为 distribution、顶层 package、
entry point 或公共配置层。

FastSim 配置只使用 `scenario.behavior.task`，其中 `task` 直接就是有序 Action
列表；不使用 `behavior.actions`、Task schema 标记或外部 Task envelope。内部
Action/Motion model 仅为私有实现细节。

Mission 只通过 installed `fastsim.components`、`fastsim.plugins` 与公共
`fastsim-plugin-runtime/1` SPI 对接，并且只能使用编译后 `PluginBinding` 授予的服务。
缺少公共 FastSim authority/provenance 合同时必须在 admission 阶段失败，不能导入
Core internal 或修改 Core。

0.1.0 使用 `scenario.read`、`control.targets`、`planning.capture` 和 `control`
闭环直接 joint 路径。attachment mutation、checkpoint/restore、planner locking、
通用 Task/pose resource 与 object binding 记录为 Core 接口缺口。

0.1.1 把直接 Motion 的 capture 依赖替换为锁定后的 Scenario pose/初始关节状态与
scoped control context，使直接 joint 和 embedded-base navigation 不再依赖碰撞几何
admission；规划 Motion 仍需未来的 planner grant。

0.1.11 在不削弱本决策的前提下闭合了此前记录的 pose/手臂提交与 attachment mutation
缺口。Mission-owned cuRobo 规划使用 Core 标准 strict revalidation 与 one-shot planning
submission handle；attachment tail 只使用已授权的公共 `scene.command` 服务与权威
post-command capture。checkpoint、通用 planner discovery/resource grant 与 dynamic
object binding 仍是缺口。
