# 公共 API

受支持的集成方式是 installed discovery，而不是由应用直接构造对象：

- `fastsim.components`：`fastsim.mission` component index；
- `fastsim.plugins`：`fastsim.mission` factory；
- component URI：`plugin://fastsim/mission`；
- Scenario 值：`scenario.behavior.task`。

根 package `fastsim_plugin_mission` 导出 identity 常量、factory、生命周期实现和用于
契约测试的严格 behavior admission 函数。`fastsim_plugin_mission.task` 与
`fastsim_plugin_mission.runtime` 以下模块都是内部实现，不构成另一套兼容或应用 API。

`MissionExecutionState` 在不暴露私有 worker 的前提下提供 Plugin 执行阶段：
`IDLE`、`READY`、`RUNNING`、`POSTPROCESSING`、`FINALIZING`，以及终态
`SUCCEEDED`、`FAILED` 或 `CANCELLED`。

Task 进入终态后，Mission 通过 Core 公共 `run.lifecycle` 服务，以
`MISSION_COMPLETED`、`MISSION_FAILED` 或 `MISSION_CANCELLED` 结束所属 FastSim Run。
`mission.completed`、`mission.failed` 与 `mission.cancelled` 仍是供观察的事件，
但它们本身不是结束接口。

## 公共 cuRobo 验收证据

应用只在 `plugins.mission.config.solvers` 配置 cuRobo solver，并由
`JointMotion` 的 `solver_profile` 选择；应用不直接构造或调用内部 alignment、capture、
materializer 或 backend 模块。`PoseMotion` 不属于该 adapter；FastSim 提供 sealed
arm-trajectory admission contract 之前，非同状态手臂轨迹不能提交。

Mission 获取 coherent planning view 后、解析任何 geometry resource 或 materialize
collision world 之前，会在 backend-resolved file+overlay 最终锁定状态精确闭合后发布
`mission.curobo.locked_state.verified`。schema
`fastsim-mission-curobo-locked-state/1` 包含 `ordinal`、`solver_profile`、`capture_id`、
`generation`、`sim_tick`、locked-joint ID/count/state SHA-256，以及 frozen-carrier
ID/position unit/state SHA-256/exact-zero。split profile 发布空 carrier tuple、null digest 与
`false`；whole-body profile 发布完整的零 x/y/yaw tuple。不会提交 base control。

真实 v2 `plan_cspace` 调用前，Mission 会发布一条
`mission.curobo.alignment.sample` 事件和一份公共 visualization snapshot。snapshot 包含
`curobo_alignment.frames`、`curobo_alignment.sim_obstacles`、
`curobo_alignment.curobo_obstacles`、`curobo_alignment.curobo_spheres` 与
`curobo_alignment.link_errors` layer，以及 `mission.curobo.alignment` metric series。
固定 alignment threshold 不属于公共配置面。同时会以
`mission.curobo.alignment.alarm` 发布状态转换：失败立即报告，稳态重复 alarm 被抑制，
恢复则要求连续三个 accepted sample。

同状态验收成功时，`mission.capture.completed` 与
`mission.curobo.capture.completed` 会报告 coherent capture identity、3 m world-filter
policy、collision count、captured geometry count、payload exclusion 与 captured robot-root
world pose。alignment sample 和 visualization metric metadata 携带 admitted/excluded
obstacle partition。这些事件与 overlay 只是观察接口，不授予 control authority，也不能
替代 sealed submission handle。
