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
`JointMotion` 或 `PoseMotion` 的 `solver_profile` 选择；应用不直接构造或调用内部
alignment、capture、materializer 或 backend 模块。Mission 会在 cuRobo v2 pose 调用前
闭合 pose candidate 与实时 frame 事实。非同状态手臂轨迹只有在标准 strict revalidation
为精确多帧 `ControlChunk` 生成 one-shot 公共 planning handle 后才会提交。

Mission 获取 coherent capture `C1` 后、解析任何 geometry resource 或 materialize
collision world 之前，会把该 capture 中每个非 carrier locked-joint position 绑定为 cuRobo
fixed transform 并重建原生 model；同一 `C1` 的 active axis 构成 planning start state，
frozen carrier x/y/yaw 则保持严格零。显式启用的 `planned_carrier` profile 会保留完整、
有序的 x/y/yaw active 前缀，要求初始 capture 与 sealed revalidation 中的物理速度均不超过
1e-3 SI unit/s，并把 carrier 与 arm 作为一个 resource、一个 `ControlTrack` 原子提交。
随后 Mission 针对这份 `C1` 绑定的有效 lock state
发布 `mission.curobo.locked_state.verified`。schema
`fastsim-mission-curobo-locked-state/4` 包含 `ordinal`、`attempt`、`solver_profile`、`capture_id`、
`generation`、`sim_tick`、locked-joint ID/count/state SHA-256、capture-derived
`locked_joint_source`、`locked_position_model_bound`，以及 frozen/planned carrier identity。
split profile 发布空 carrier tuple 与 null digest；frozen whole-body profile 发布完整的零
x/y/yaw tuple；planned profile 报告 `atomic_with_arm` 物理底盘提交。sealed capture 只校验
capture value、drift 与 planned-carrier 静止门槛，不会刷新 model。planned 执行 provenance
使用 `fastsim-mission-arm-control/2`，绑定完整 carrier trajectory 与两次静止 capture digest。

真实 v2 `plan_cspace` 调用前，Mission 会发布一条
`mission.curobo.alignment.sample` 事件和一份公共 visualization snapshot。snapshot 包含
`curobo_alignment.frames`、`curobo_alignment.sim_obstacles`、
`curobo_alignment.curobo_obstacles`、`curobo_alignment.curobo_spheres` 与
`curobo_alignment.link_errors` layer，以及 `mission.curobo.alignment` metric series。
固定 alignment threshold 不属于公共配置面。同时会以
`mission.curobo.alignment.alarm` 发布状态转换：失败立即报告，稳态重复 alarm 被抑制，
恢复则要求连续三个 accepted sample。

同状态验收成功时，`mission.capture.completed` 与
`mission.curobo.capture.completed`（`fastsim-mission-curobo-capture/5`）会报告 coherent
capture identity、3 m world-filter policy、collision count、captured geometry count、payload
exclusion、captured robot-root world pose 与 planned-carrier stationary-start evidence。
alignment sample 和 visualization metric metadata 携带 admitted/excluded
obstacle partition。这些事件与 overlay 只是观察接口，不授予 control authority，也不能
替代 sealed submission handle。
对 `acquire` 和 `pick`，只有 `grasp` PoseMotion 会获得 request-scoped target-contact
policy。对于 object/object-link pose，其 alias 必须与唯一 attach tail alias 完全一致，
且两张冻结映射必须解析到同一个 Scenario entity；world/robot/EE pose 不携带 object alias，
因此只由冻结的 attach-tail alias 标识目标。该 entity 在 collision world 中必须恰好对应
一个 object 且至少含一个 collision ID；Mission 在 alignment materialization 与 pose
planning 中只禁用该目标的全部 ID。`pre_grasp` 和其他 Motion 的 policy 均为空。capture
与 postprocess payload 会报告有界排序 ID sample、count、SHA-256 与 `request_only`
scope；保留的 source world 不会被修改。

只有 `acquire` 或 `pick` 中带 attachment 的 `close` 可以使用与 `grasp` 不同的 control
group。该特例要求 `close` 是不带 solver profile 的 direct `JointMotion`，只显式编写一个
active joint，并提供非空 attach link。有已准入的 capability fact 时，该 joint 必须属于
close group 且与 grasp group 不相交；两个 group 必须至少共享一个 axis，且 close group
中所有未显式编写的 axis 都必须属于 grasp group。所有 PoseMotion 与其他 arm-bearing
Motion 仍须使用 grasp group；其他 Action recipe 仍遵守单一 group 规则。

如果强类型 cuRobo `MotionPlanResult` 不是成功终态，Mission 会在继续传播原始契约错误前
发布 schema 为 `fastsim-mission-curobo-plan-failure/2` 的
`mission.curobo.plan.failed`。有界且 JSON-safe 的 payload 会绑定 motion
ordinal/profile/operation、capture identity、精确起始关节、joint goal 或采样 pose goal 与
goal digest、plan status/timing/error/diagnostics、collision-world 计数与 object digest、
payload exclusion、request collision-policy evidence，以及 attachment revision/state digest。附加证据发布失败只会作为 note
附着，绝不会替换原 planning error。

存在物理 attached payload 时，alignment event 的 `attached_sphere_fits` 会记录请求预算
（默认 16）、实际 active 数量、配置容量、sphere-set digest、公共 fitter mode/seed，以及
coverage/gap/protrusion/volume metric。实际数量可以少于预算，且不要求全覆盖；缺失、无效或
超容量的 sphere fact 会 fail closed。

## 公共 attachment settlement

attachment tail 只在所属 Motion 成功后调用可选公共 `scene.command` 服务。
`mission.attachment.settled` 报告确定性的 command/attachment identity，以及闭合 scene
和 collision-geometry record 的更新 capture。`mission.attachment.failed` 与
`mission.attachment.settlement_unknown` 保留失败或取消边界证据。这些事件只是公共
authority 结果的镜像；Mission 不维护第二份物理 attachment registry。经校验的事实会进入
后续导航与 cuRobo 规划所用的中心 `CollisionWorld`/`RobotAttachmentState` projection。
