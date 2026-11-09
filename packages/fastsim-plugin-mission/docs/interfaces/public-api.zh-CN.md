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
alignment、capture、materializer 或 backend 模块。每个 PoseMotion 提供一个具名
`target`（一个 `pose` 加零个或多个 `trans` 关系）。Mission 会从同一次 capture 闭合
pose candidate、实时根 frame 事实与 attachment-backed 关系，再计算最终 pose 并调用
cuRobo v2 pose；target 计算既不选择 solver，也不声明被控 link。非同状态手臂轨迹只有在标准 strict revalidation
为精确多帧 `ControlChunk` 生成 one-shot 公共 planning handle 后才会提交。

Mission 获取 coherent capture `C1` 后、解析任何 geometry resource 或 materialize
collision world 之前，会把该 capture 中每个非 carrier locked-joint position 绑定为 cuRobo
fixed transform 并重建原生 model；同一 `C1` 的 active axis 构成 planning start state，
frozen carrier x/y/yaw 也使用实际采集的位置。当 backend 的 effective model 含有完整、有序的
x/y/yaw 前缀时，该前缀无需额外配置开关即为 active。Mission 将 captured 位置重锚成
cuRobo 中的 `(0, 0, 0)`，再把 solver trajectory 恢复为物理关节坐标；同时以
0.02 SI unit/s 静止门限检查初始 capture 与 sealed revalidation 中的物理速度，并把 carrier 与 arm 作为一个 resource、一个 `ControlTrack` 原子提交。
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
来自实际 loaded collision checker 的实体 layer：`curobo_world.collision_bodies`、
`curobo_world.robot_spheres`，存在 attached payload 时还包括
`curobo_world.attached_spheres`；不再发布 mesh 线框、球线框、坐标轴或 link-error 线段。
snapshot 同时包含 `mission.curobo.alignment` metric series。
固定 alignment threshold 不属于公共配置面。同时会以
`mission.curobo.alignment.alarm` 发布状态转换：失败立即报告，稳态重复 alarm 被抑制，
恢复则要求连续三个 accepted sample。

同状态验收成功时，`mission.capture.completed` 与
`mission.curobo.capture.completed`（`fastsim-mission-curobo-capture/5`）会报告 coherent
capture identity、3 m world-filter policy、collision count、captured geometry count、payload
exclusion、captured robot-root world pose 与 planned-carrier stationary-start evidence。
alignment sample 和 visualization metric metadata 携带 admitted/excluded
obstacle partition。实体 overlay 只从 admitted 的 loaded-checker fact 构建；被 3 m
world filter 排除的对象不会进入 cuRobo 数值几何校验，也不会生成可视化实体。这些事件与
overlay 只是观察接口，不授予 control authority，也不能
替代 sealed submission handle。
对 `acquire` 和 `pick`，只有 `grasp` PoseMotion 会获得 request-scoped target-contact
policy。对于 object/object-link pose，其 alias 必须与唯一 attach tail alias 完全一致，
且两张冻结映射必须解析到同一个 Scenario entity；world/robot/EE pose 不携带 object alias，
因此只由冻结的 attach-tail alias 标识目标。该 entity 在 collision world 中必须恰好对应
一个 object 且至少含一个 collision ID；Mission 在 alignment materialization 与 pose
planning 中只禁用该目标的全部 ID。`pre_grasp` 和其他 Motion 的 policy 均为空。capture
与 postprocess payload 会报告有界排序 ID sample、count、SHA-256 与 `request_only`
scope；保留的 source world 不会被修改。

运动学 Motion 不再携带 attachment 状态。独立 `PhysicalAttachmentMotion` 用 `arm` 选择
物理 control group；独立 `CuroboAttachmentMotion` 则只选择 solver profile，该 solver
的原生模型关节布局必须在 Action 指定机器人下唯一匹配一个 control target。

如果强类型 cuRobo `MotionPlanResult` 不是成功终态，Mission 会在继续传播原始契约错误前
发布 schema 为 `fastsim-mission-curobo-plan-failure/2` 的
`mission.curobo.plan.failed`。有界且 JSON-safe 的 payload 会绑定 motion
ordinal/profile/operation、capture identity、精确起始关节、joint goal 或采样 pose goal 与
goal digest、plan status/timing/error/diagnostics、collision-world 计数与 object digest、
payload exclusion、request collision-policy evidence，以及 attachment revision/state digest。附加证据发布失败只会作为 note
附着，绝不会替换原 planning error。
每个 cuRobo profile 都可设置 `motion_plan_max_attempts`（默认 `30`）；Mission 会把
这个正整数上限写入每个 pose 与 joint planning request，同时保留 profile 的端到端
`motion_timeout_s` 边界。

存在物理 attached payload 时，alignment event 的 `attached_sphere_fits` 会记录请求预算
（默认 16）、实际 active 数量、配置容量、sphere-set digest、公共 fitter mode/seed，以及
coverage/gap/protrusion/volume metric。`fast` 的实际数量可以少于预算，不要求全覆盖。
`bounded` 必须证明 `full_volume_covered` 并提供经验证的外扩上界。
`rim` 报告 `rim_contour_covered: true`、经过坐标转换及 native 回读见证验证的正数
`rim_verified_margin_m`，以及 `full_volume_covered: false`。它证明外凸轮廓高度带被覆盖，
不证明盘子中心或体积覆盖。缺失、无效或超容量的 sphere fact 均 fail closed。
基础与载荷合计证据目录最多包含 32,768 个球，对应原生有符号 int16 索引范围；
不会截断证据，也不会覆盖各载荷独立的分配容量限制。
`attached_object_sphere_fit_overrides` 按精确 object ID 选择实际模式；未命中的 ID 使用
已配置的默认策略，算法失败不会回退到另一拟合器。

## 独立 attachment settlement

独立物理 attachment Motion 调用可选公共 `scene.command` 服务。
`mission.attachment.settled` 报告确定性的 command/attachment identity，以及闭合 scene
和 collision-geometry record 的更新 capture。`mission.attachment.failed` 与
`mission.attachment.settlement_unknown` 保留失败或取消边界证据。这些事件只是公共
authority 结果的镜像；Mission 不维护第二份物理 attachment registry。经校验的物理事实
只进入后续物理世界与导航 capture。

独立 cuRobo attachment Motion 使用 solver 配置声明的原生 attachment parent link，重建并
应用该 solver profile 的 context。`mission.curobo_attachment.settled` 记录显式逻辑状态
变化；它既不读取也不修改物理 attachment 状态。
