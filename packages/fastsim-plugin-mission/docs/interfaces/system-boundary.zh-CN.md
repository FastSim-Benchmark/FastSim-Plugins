# 系统边界

本文档是把 FastSim Mission 适配到 FastSim Plugin runtime 的顶层契约。项目自有 runtime
边界已经实现；本文不声称官方 FastSim SDK binding、目标 manifest 或目标 lifecycle
wrapper 已经完成。

## 受支持入口

- 当前兼容 manifest 是 [`fastsim-plugin.yaml`](../../fastsim-plugin.yaml)，入口为
  `scenario.plugin:ScenarioPlugin`。
- `ScenarioPlugin.compile/prepare/run/stop` 是保留在未来 SDK adapter 后方的单次使用
  内部执行生命周期，不是目标 `prepare/start/stop/close` lifecycle。
- Plugin 私有配置由
  [`schemas/config.schema.json`](../../schemas/config.schema.json)校验。
- `ruletask` 是完整 Task 实现；`ruletask.unisolver` 是其私有 solver 子模块。
  不存在根级 `unisolver` 或 `agent` package。

## 固定依赖方向

```text
FastSim SDK object 与 capability
              |
              v
scenario.adapters  ->  项目自有 AdapterPort
              |
              v
ScenarioRuntimeStore  ->  AsyncTaskRuntime  ->  ruletask
                                      |
                                      +---- PlannerPort
```

只有 `scenario.adapters` 可以导入 FastSim，或持有 SDK context、service wrapper、
session、submission、subscription 与 lease。adapter result 在进入内部之前必须转换为
项目自有冻结 value 与强类型 `Result` 分支。`AsyncTaskRuntime` 只接受
`ScenarioRuntimeStore` 与 `PlannerPort`，不会取得 Observation、Geometry、Control、
recovery 或 pose client。

## Compile 与 Lock 契约

`ScenarioPlugin.compile(config, context)` 使用项目自有 `CompileStorage` protocol
解码私有配置、加载并准入一个 Task、解析项目 identity、锁定 Planner 依赖、检查
当前 capability gate，并返回 `Result[FrozenPluginPlan, PluginCompileError]`。
`PluginCompileContext` 只是 `CompileStorage` 的遗留 alias；两个名称都不是 FastSim
SDK context。

当前 gate 覆盖 snapshot/restore、attachment command、absolute end-effector pose
command、direct navigation goal 与 planned navigation path。它们保护兼容执行路径，
但不能替代 FastSim 未来的 feature negotiation 或 resource grant。

`plugin_plan_to_dict` 把 local 与 remote pose candidate 物化进私有 lock；
`plugin_plan_from_dict` 在不重新读取可变 resource 的前提下严格认证该计划。
`FrozenPluginPlan` 是 Scenario 私有计划，不是 FastSim `ExecutionPlan`、
`PluginBinding` 或 run lock。未来 adapter 必须先将它与平台权威交叉校验，再获取
实时 resource。

## Prepare 与 adapter 契约

当前兼容 `prepare` 认证私有计划，并检查授予的 command group 与 Observation
channel。它接收 `PlannerPort` 与 `PoseResolutionAdapterPort`，但不会发送控制。
进入 `run` 时，遗留 runtime context 会立即由 `scenario.adapters` 隔离并转换为一个
episode 范围的 `ServiceBackedRuntimeStore`。

`ObservationAdapterPort`、`GeometryAdapterPort`、`ControlAdapterPort`、
`RecoveryAdapterPort` 与 `PoseResolutionAdapterPort` 是 storage-driver seam，
不是 FastSim wire protocol，也不得注入 `AsyncTaskRuntime`。session 授权、target
descriptor、resource grant 与 backend capability 始终归 FastSim 所有，Plugin 私有
配置无法自行授予。

## Runtime 存储契约

`ScenarioRuntimeStore` 是内部 runtime 唯一的实时 world 边界。它负责：

- 通过 `RuntimeCaptureRequest` 一起返回经过校验的 `ObservationSnapshot` 与可选的
  精确 revision `GeometryPlanningSnapshot`；
- 针对同一 `RuntimeCapture` 解析动态 pose；
- 接受项目自有 `ScenarioMotionIntent`，返回 `ExecutionReceipt` 和终态
  `MotionExecutionOutcome`；
- 持有不可变静态 Geometry cache、active receipt、in-flight submission 状态与取消
  对账状态；
- 创建和恢复项目自有 `ScenarioCheckpoint`。

store 会在带 profile 的 Motion 到达 control submission 前校验 Observation identity、
reset generation、world revision、Geometry model/state 完整性与 footprint 投影。
direct Motion 不请求 Geometry。generation 改变会终止 episode 范围 store 并清除
派生 cache；当前不实现跨 Reset 透明继续。

store 把 `accepted`、`queued` 与 `running` 拒绝为非终态 wait outcome。遗留 control
port 没有权威 query 操作，所以 cancel acknowledgement 不能证明 execution 已终止。
receipt 保持未对账，stop 返回带 `reconcile_required=True` 的强类型错误。submit/stop
竞态也会报告为未解决，而不会伪装成清理成功。

## 物理事实与 Planning View 契约

仿真侧只发布具体物理事实。不可变 `PhysicalRobotModel` 用 revision 与 digest 标识
模型，并描述原生根 link、link tree 与标量 joint：稳定 identity、parent/child link、
kind、axis 与 origin、limit、neutral value，以及周期坐标以 wrapped 还是 unbounded
形式报告。原子的 `PhysicalRobotSnapshot` 标识 Observation、generation、world 与
simulation revision 及 timestamp；其中每个 `PhysicalRobotState` 携带 robot instance
与 model token、state revision、controller epoch、原生根 world pose、完整可动关节
观测和按需提供的 link world pose。

这些 value 不包含 virtual root、solver-normalized joint、yaw branch 或 solver model。
robot/solver binding 最少只编写一个稳定的 `reference_link`。`carrier_mode` 是独立的
规划与执行 policy（`frozen` 或 `planned`），不是仿真物理事实。中间层从锁定模型
推导唯一的 native-root-to-reference-link carrier path，不根据 robot/joint name 猜测
语义。未知 link、歧义或不支持的 topology、digest 不一致，或无法保持等价的
carrier-prefix/collision geometry 都返回强类型拒绝；attachment state 另由
planning-environment digest 认证。绝不回退成 identity。

solver binding 另行提供预期的 `TaskSolverModelDescriptor` 锁，其中包含 solver
model ID/digest、兼容的 physical digest、solver root、joint layout 和 neutral
reference-link transform。已加载 backend 发布权威的
`ArmSolverModelDescriptor`；prepare 要求预期锁匹配其实际 identity、root、layout、
link 与 transform。这些是 solver fact，不是最小 `ProjectionDefinition` 的额外字段。

物理 native root 与 solver root 可以不同，因为所选 backend 发布的 neutral
reference transform 定义二者关系。solver layout 的每个名称仍必须使用相同的稳定
物理 joint ID；不支持 joint-name remapping。Task 集成仍会拒绝 planned-carrier
binding。

每次请求中，Task 持有的 Planning View 使用精确物理 snapshot 构造普通 solver
state。设参考 link 为 `L`、solver root 为 `S`、观测值为 `T_WL`，carrier 位于
neutral `qn` 时的 solver transform 为 `T_SL(qn)`，则传入的 root 是：

```text
T_WS* = T_WL * inverse(T_SL(qn))
```

carrier coordinate 被归一到 `qn`；非 carrier coordinate、goal 与 collision object
保留原语义和 world frame。solver 只收到普通 `JointState`、`RobotRootState`、world、
goal 与 constraint，不会收到 `reference_link`、projection kind、SE(2) encoding 或
restoration token。

projection 还返回请求级不可变 context，其中包含 robot/model/spec identity、精确
revision/epoch basis、physical/solver layout、捕获与 neutral carrier coordinate、
virtual root、yaw branch 和 projected-input digest。恢复时只允许把匹配的 solver
result 与该 context 配对。revision 过期、reset/respawn/model 改变、layout 改变、
carrier group 不完整或 digest 不一致都会在 control 前失败；中间层绝不会用新观测
修补旧结果。

恢复后的 command trajectory 携带 `PhysicalTrajectoryProvenance`，保留该精确 basis、
timestamp、planning sequence 与 environment digest、physical/solver model digest、
projection/input/context digest、reference link、carrier-joint ID、捕获的 carrier
position、world frame 和 native root。原子的
`ProjectedMotionAdmissionPort` 必须针对当前 basis 重验全部这些值、获取并持有
frozen carrier hold 直至 terminal result 或 cancel，并提交恢复后的 motion。缺少该
port 或收到强类型 admission error 都会默认拒绝。Scenario intent codec 未实现这道
gate，会明确拒绝物理 provenance。

多种机器人构型共用同一接口。binding 按 robot instance、physical-model
token/digest、solver-model digest 与 solver profile 显式选择，绝不按 robot name
分支。不可变 compiled spec 可以按这些模型 identity cache，但每次请求都有独立
context；有状态 solver session 仍隔离在其绑定的 robot/model combination。选择原生
root 得到 identity，选择经过校验的平面下游 link 得到 SE(2)。

仓库当前已经提供经过校验的物理 DTO 与纯 compile/project/restore core。adapter 已经
提供 solver-ready `ArmPlanningContext` 的旧 `TaskPlanningSnapshot` 路径继续作为迁移
seam 保留。选择 Planning View projection 的 binding 必须使用 physical-snapshot
路径，不得回退旧路径。

有两项接入校验有意保留在纯 core 外。第一，对于非 identity binding，中间层必须
单独提供 `TaskProjectionSafetyEvidenceProvider`，返回完全匹配且与 digest 绑定的
attestation，并使 `carrier_prefix_preserved` 与
`collision_geometry_preserved` 都严格为 true。两项证明都不能来自
`TaskProjectionBinding`，author 不能用 boolean 打开 projection。包括 identity 在内
的每个 projected binding 还要求 simulator 的原子 admission port。cuRobo 仅在
`CuroboConfig.publish_model_descriptor=True` 时发布实际、只含 root reference 的
descriptor；默认不发布，Lula 也没有 provider。产品未接入 evidence/admission
实现，因此 projected 产品路径仍保持关闭。第二，Planner bridge 必须通过同一
anchor 投影
carrier target intent，之后才能打开 planned execution。当前 core 接受请求级
periodic lift 并校验返回 winding，但不会自行改写 Task pose 或 joint goal。
这些是显式、默认拒绝的接入要求，不是可由 solver 绕过的事项。

第一版实现支持 identity 与 `frozen` projection。world-frame pose goal 与 collision
world 保持不变；如果 joint target 指向 frozen carrier coordinate，则会被拒绝，因为
该 carrier 不在可执行 command layout 中。solver 锁定或排除完整 carrier group，
恢复后保持捕获的物理 carrier coordinate，derivative 为零。projection 要求每个 carrier velocity 与
acceleration 都显式观测为零；缺失 derivative 返回 `CARRIER_NOT_SETTLED`。仓库会
在提交时由 admission port 原子重验当前 basis、持有 carrier 并提交；configuration
不能替代该 operation。projection core 可以表达并测试 `planned` SE(2) 恢复，但
Task 当前总会在求解前拒绝 planned execution，因为同步 timestamp、base/arm
resource 原子获取与提交以及全有或全无的取消尚未实现。

continuous yaw 在一次请求内始终使用同一个实数 lift。普通 pose goal 选择最短有
符号角差并对恰好半圈使用确定性 tie-break 的规则，必须在 Planner bridge 准入 goal
时执行；整圈旋转必须明确给出 winding intent。solver point 逐点相对前一点
unwrap，绝不会分别 wrap 到 `[-pi, pi)`。wrapped 输入
有歧义、出现意外的接近 `2*pi` 跳变，或违反物理 position/derivative limit 时都会
默认拒绝。

## 遗留名称与兼容状态

`ControlChunk`、`ControlTicket`、`ControlResult`、`ControlClient`、
`GeometryClient` 与 `PluginRuntimeContext` 是为 `scenario-internal/0.1` consumer
保留的 alias。它们明确属于 legacy、非 wire 兼容，不能替代 FastSim SDK 中的同名
类型。推荐项目名称为 `ScenarioMotionIntent`、`ExecutionReceipt`、
`MotionExecutionOutcome`、各 `*AdapterPort` protocol 与 `ScenarioRuntimeStore`。
推荐使用纯 encoder `build_motion_intent`；`encode_control_chunk` 是遗留 alias。

`ACTIVE_COMPATIBILITY` 集中记录剩余目标合同工作。官方 SDK binding；control
target/admission/query 语义；attachment 与 recovery 所有权；service version 协商；
reset/revoke 处理；`behavior`/`behaviour` 边界拼写；`fastsim-component/2` manifest；
以及目标 `prepare/start/stop/close` lifecycle 均仍待确定。未解决、过期、有损或有
歧义的映射必须在 control submission 前失败；marker 绝不授予权限，也不会使内部
value 变得 wire 兼容。

## 内部 RuleTask 与 UniSolver 边界

Task 配置、Action 配方、Motion 顺序、pose admission、candidate 选择、retry、
rollback、trace 与 solver 所有权都位于 `ruletask`。UniSolver 只接收显式 world
revision 下的不可变规划 value；绝不接收 FastSim context、SDK service、runtime
store、`SimulatorPort`、callback、scene handle 或隐式 world-read capability。

同步 `SimulatorPort`、`TaskExecution` 与 `TaskExecutionEngine` API 继续作为确定性
内部/test seam 保留，不是 FastSim 部署契约。

## 错误边界

每个可预期失败都通过 `Ok` 或强类型 `Err` 表达。compile、plan codec、lifecycle、
runtime-store、geometry、planning 与 control error 会保留相关 origin、code、
operation、revision、generation、ticket、retry 与 reconciliation context。外部 SDK
或 transport exception 只能在未来具体 adapter 内转换，不得进入 Scenario runtime、
RuleTask 或 UniSolver 代码。

## 权威细节

- [FastSim Plugin 契约](fastsim-plugin.md#fastsim-plugin-契约)
- [ADR 0007：FastSim 适配器与存储边界](../architecture/adr/0007-fastsim-adapter-storage-boundary.md#adr-0007--fastsim-适配器与存储边界)
- [ADR 0008：物理事实与请求级 Planning View 投影](../architecture/adr/0008-physical-planning-view-projection.md#adr-0008--物理事实与请求级规划视图投影)
- [Task 符号索引](public-api.zh-CN.md)
- [内部 Task 接入参考](integration-guide.md)
- [内嵌 UniSolver 接口](unisolver.zh-CN.md)
- [Navigation 接口](navigation.zh-CN.md)
- [Collision world 接口](collision-world.zh-CN.md)
