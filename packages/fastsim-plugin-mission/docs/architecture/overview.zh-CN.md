# 架构概览

FastSim Mission Plugin 是目标部署 composition root；Mission Task 及其内嵌
UniSolver 都是该边界之后的实现层，官方 SDK binding 仍待完成：

```text
FastSim Plugin Host
        |
        | 目标 SDK service / session / lifecycle
        v
scenario.adapters  （唯一面向 SDK 的层）
        |
        | 项目自有 AdapterPort 与冻结 value
        v
ScenarioRuntimeStore
        |
        | physical model + 精确 PhysicalRobotSnapshot
        |
        v
AsyncTaskRuntime ---- PlannerPort / Task 持有的 Planning View
        |                  | compile / project / restore
        v                  | （请求级物理 context）
fastsim_plugin_mission.task                   v
Task / Action / Motion     fastsim_plugin_mission.task.unisolver ----> solver backend
retry / rollback / trace          只接收普通 root、joint、world、
        |                         goal 与 constraint
        |
        +---- 恢复后的物理 trajectory --------> 原子 admission / control
```

`ScenarioPlugin` 把私有配置编译成经过摘要认证的 `FrozenPluginPlan`，在
当前兼容 `prepare` 阶段校验授予的 command group 与 Observation channel，然后
单次运行一个 `AsyncTaskRuntime`。runtime 唯一的实时 world 依赖是项目自有
`ScenarioRuntimeStore`；`PlannerPort` 是独立的规划依赖。store 捕获带 revision 的
Observation 与 Geometry value、解析 pose、持有 Geometry cache 和 active control
receipt，并暴露强类型 recovery 操作。runtime 绝不接收 SDK client、持有 Simulator
或推进 simulation。

在机器人规划路径中，adapter/store 边界发布物理事实，而不是经过 solver 归一化的
机器人。编写侧 binding 只指定稳定的 `reference_link`，carrier joint 及其顺序由
锁定的物理模型推导。Task 持有的 Planning View 把一个精确物理 snapshot 投影成
普通 solver root 与 joint state，把逆变换依据保存在请求级不可变 context 中，并在
control submission 前恢复 solver 返回的 trajectory。UniSolver 及其 backend 永远
不会收到 reference link、carrier kind、virtual-root 约定或 restoration context。

首个已实现的 carrier policy 是 `frozen`。纯 projection 层也定义并校验 SE(2)
恢复与 continuous-yaw 处理，但在单个 control operation 能够原子获取并提交同步的
base/arm track 之前，`planned` carrier execution 仍受 capability gate 限制。
在 binding admission 能够证明 rebase 后 carrier prefix 与 collision geometry
保持等价之前，product SE(2) binding 也保持禁用；纯 topology compiler
不会猜测这类 metadata。中间层持有的 `TaskProjectionSafetyEvidenceProvider` 必须
返回与全部 digest 绑定的 attestation；Task 不接受 author 提供的证明。包括 identity
在内的每个 projected binding 还要求 `ProjectedMotionAdmissionPort`，由它原子重验
当前 provenance、持有 carrier 并提交恢复后的 motion。内建 cuRobo 与 Lula backend
中，cuRobo 可在 `CuroboConfig.publish_model_descriptor=True` 时发布经过校验、只含
root reference 的 model descriptor；默认不发布，Lula 也没有 provider。产品尚未
接入 evidence/admission 实现，因此这条通用 projected 产品路径仍保持关闭。独立的
Mission Lula profile 路径使用 coherent static capture 与精确 live-link root；它不宣称
具备物理模型 projection 或 collision-aware admission。当前 Scenario intent codec
会明确拒绝物理 trajectory provenance。

`ObservationAdapterPort`、`GeometryAdapterPort`、`ControlAdapterPort`、
`RecoveryAdapterPort` 与 `PoseResolutionAdapterPort` 只属于 adapter 或 storage
driver 边界；未来官方 SDK adapter 会实现这些转换。旧 `ControlChunk`、
`ControlTicket`、`ControlResult` 与 `PluginRuntimeContext` 名称只作为
`scenario-internal/0.1`、非 wire 兼容 alias 保留。尚未确定的 lifecycle、manifest、
control query、attachment 与 recovery 映射集中记录并默认拒绝。

`fastsim_plugin_mission.task` 继续保持与 Simulator 无关和确定性。同步 `SimulatorPort` 路径仅作为
内部 adapter/test seam 保留，不再是 FastSim 部署契约。UniSolver 是
`fastsim_plugin_mission.task.unisolver` 下的私有子模块，只接收 Task 推入的冻结、带 revision 的
规划值。

完整说明见[系统边界](../interfaces/system-boundary.zh-CN.md)、
[FastSim Plugin 契约](../interfaces/fastsim-plugin.md#fastsim-plugin-契约)、
[ADR 0004](adr/0004-fastsim-plugin-composition.md)、
[ADR 0005](adr/0005-fastsim-geometry-snapshots.md)、
[ADR 0007](adr/0007-fastsim-adapter-storage-boundary.md#adr-0007--fastsim-适配器与存储边界)与
[ADR 0008](adr/0008-physical-planning-view-projection.md#adr-0008--物理事实与请求级规划视图投影)。
