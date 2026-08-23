# 公共 API

完整配置、端口 DTO、适配器要求、状态与重试语义见
[接入接口文档](integration-guide.md)。本页是中文公共符号索引，与
英文版 [public-api.md](public-api.md) 保持同一契约。

当前兼容接入从 `scenario.ScenarioPlugin` 开始。该 package 导出冻结私有计划
compiler/codec、项目自有 `ScenarioRuntimeStore` 边界，以及冻结 Observation、
Geometry、intent 与 execution value。这些是内部 Python 契约，不是 FastSim wire
DTO。官方 SDK adapter 与目标 lifecycle 仍待实现。`ruletask` 暴露稳定 Task domain
和保留的同步内部/test seam。UniSolver 是 `ruletask.unisolver` 下的私有子模块，
不存在同级 `unisolver` package 或单独受支持的 solver 扩展 API。

## Scenario 兼容生命周期与 runtime storage

- `ScenarioPlugin.compile(config, context)` 返回
  `Result[FrozenPluginPlan, PluginCompileError]`；`context` 实现项目自有
  `CompileStorage` protocol。
- `plugin_plan_to_dict` 与 `plugin_plan_from_dict` 序列化并认证可复现私有计划
  value，且不重新读取 pose resource。该 value 是 Scenario 私有计划，不是 FastSim
  `ExecutionPlan` 或 run lock。
- `ScenarioPlugin.prepare_with_storage(storage, plan)` 是首选 core 准备路径；其
  `ScenarioPrepareStorage` 只提供项目自有的 launch、grant、dependency 与 Planner
  value。
- `ScenarioPlugin.prepare(context, plan)` 是遗留 wrapper；core 准备成功后，它只为
  配套的 `run(context)` wrapper 保留 legacy pose adapter，以便构造 store。
- `ScenarioPlugin.run(context)` 把遗留 context 隔离到一个
  `ServiceBackedRuntimeStore` 后返回
  `Result[TaskExecutionResult, PluginLifecycleError]`，并保持单次使用。
- `ScenarioPlugin.run_with_store(storage)` 是 adapter 已构造
  `ScenarioRuntimeStore` 后使用的首选项目自有 core 路径。
- `ScenarioPlugin.stop(reason)` 是异步且幂等的。

`AsyncTaskRuntime.run(storage)` 只接受 `ScenarioRuntimeStore`；构造函数另行接受
`PlannerPort`。runtime 不得取得任何 `*AdapterPort` 或遗留 context。store 接口包括：

- 用于经过校验的 Observation/Geometry capture 的 `RuntimeCaptureRequest`、可选
  `PlanningGeometryRequest` 与 `RuntimeCapture`；
- 针对同一 capture 解析动态 pose 的 `resolve_pose(request, capture)`；
- 持有项目自有 intent 和对账状态的 `submit_control`、`wait_control` 与
  `cancel_active_control`；
- 使用强类型 `ScenarioCheckpoint` 的 `create_recovery_snapshot` 与
  `restore_recovery_snapshot`。

推荐 execution DTO 为 `ScenarioMotionIntent`、封闭 control command variant、
`ExecutionReceipt`、`MotionExecutionOutcome` 与 `MotionExecutionStatus`。
`build_motion_intent` 是纯 Motion-to-intent 映射。完整行为见
[Plugin 契约](fastsim-plugin.md#fastsim-plugin-契约)。

## Adapter 与 Geometry value

- `GeometryAdapterPort.snapshot(GeometrySnapshotRequest)` 返回
  `Result[GeometryServiceSnapshot, RuntimeServiceError]`。
- `ObservationAdapterPort`、`GeometryAdapterPort`、`ControlAdapterPort`、
  `RecoveryAdapterPort` 与 `PoseResolutionAdapterPort` 是只在
  `ScenarioRuntimeStore` 下方使用的低层 driver seam。只有未来
  `scenario.adapters` SDK 实现可以持有 FastSim capability object。
- `GeometryEntityModel`、`GeometryLinkModel` 与 `GeometryModelToken` 表示不可变
  静态 collision geometry 及其 cache identity。
- `GeometryEntityState` 与 `GeometryLinkState` 表示同一 Observation revision 下
  完整的实时 pose。
- `GeometryModelCache` 与 `materialize_geometry_snapshot` 严格组合 model delta 与
  live state，生成不可变 `GeometryPlanningSnapshot` 和规范化 `CollisionWorld`。
- `GeometryAttachment` 标记由成功 attachment Motion 选中、会随 planning robot
  运动的 object。
- `project_navigation_footprint` 为 robot 及其选中 attachment 添加保守的机器人
  局部 `MultiPolygonFootprint`；投影失败使用 `FootprintProjectionError` value。

planning protocol 为 `PlannerPort.solve_joint(request, geometry)`、
`PlannerPort.solve_ee_pose(request, geometry)` 与 `PlannerPort.cancel()`。只有项目
自有冻结 planning value 会进入 Planner；runtime store、Geometry adapter 和
FastSim SDK object 都不会进入。所有 Geometry DTO 都是项目自有兼容 value，不是
第二套 wire protocol。

## 物理机器人与 Planning View value

根级 `ruletask` facade 导出 projected profile 使用的 physical-facts 契约：

- model DTO：`PhysicalModelToken`、`PhysicalRobotModel`、
  `PhysicalJointModel`、`PhysicalJointKind`、`PhysicalJointLimits`、
  `PhysicalJointPeriodicity`、`PhysicalJointRange` 与
  `PhysicalJointPositionReporting`；
- state DTO：`PhysicalRobotSnapshot`、`PhysicalRobotState`、
  `PhysicalJointState` 与 `PhysicalLinkPose`；
- validation result：`PhysicalKinematicsError`、
  `PhysicalKinematicsErrorCode`、`validate_physical_model_token`、
  `validate_physical_robot_model`、`validate_physical_robot_state` 与
  `validate_physical_robot_snapshot`；
- 精确 capture value：`TaskPhysicalPlanningSnapshotRequest`、
  `TaskPhysicalPlanningSnapshot` 与 `TaskPhysicalPlanningSnapshotProvider`；
- 恢复后的执行审计：`PhysicalTrajectoryProvenance`、
  `PhysicalTrajectoryProvenanceError`、
  `PhysicalTrajectoryProvenanceErrorCode` 与
  `validate_physical_trajectory_provenance`；有效 provenance 位于
  `TimedTrajectory.provenance`。

`TaskPhysicalPlanningSnapshotProvider` 提供
`physical_robot_model(robot_instance_id)` 与
`physical_planning_snapshot(request)`。后者把一个 source revision 与原子的
`PhysicalRobotSnapshot`、`CollisionWorld`、attachment state 及单调 planning
sequence 绑定。它只发布物理事实，绝不发布 virtual root、归一化 carrier、solver
layout 或 yaw branch。

公共 Planning View value 为：

- 含 `FROZEN` 与 `PLANNED` variant 的 `CarrierMode`；
- `ProjectionDefinition`：`reference_link` 与 `carrier_mode`；
- `TaskSolverReferenceLink`：`link_id` 与 `solver_root_to_link_neutral`；
- `TaskSolverModelDescriptor`：`solver_model_id`、`solver_model_sha256`、
  `physical_model_sha256`、`solver_root_link`、`joint_names` 与
  `reference_links`；
- `TaskProjectionBinding`：只包含 `profile`、`robot`、`arm` 与
  `definition`；
- `TaskProjectionSafetyEvidenceRequest`、`TaskProjectionSafetyAttestation`、
  `TaskProjectionSafetyEvidenceProvider`、`TaskProjectionSafetyEvidenceError`
  与 `TaskProjectionSafetyEvidenceErrorCode`，供中间层持有静态证明。

`TaskProjectionBinding` 是 Task composition value，不是 serialized Task authoring
schema 的字段；author 尤其不能在 binding 中声明安全 capability。
`ProjectionCapabilities` 仍是公共的底层 projection-core value，字段为
`carrier_prefix_preserved`、`frozen_carrier_hold` 与
`planned_carrier_execution`。Task 为非 identity projection 从匹配的静态
attestation 推导第一项，从必需的 runtime admission authority 推导第二项，绝不从
author configuration 读取。

已加载的 arm backend 对 solver model 具有最终权威。
`ruletask.unisolver` 包导出：

- `ArmSolverReferenceLink`：只包含 `link_id` 与
  `solver_root_to_link_neutral`；
- `ArmSolverModelDescriptor`：`model_id`、`model_sha256`、`root_link`、有序
  `joint_names`、`reference_links` 与 `multi_robot_isolation`；
- `ArmSolverModelDescriptorProvider.arm_model_descriptor`，由
  `UniSolverSession.arm_model_descriptor(key)` 查询。

对于 projected profile，`TaskSolverBackend.model` 是预期的
`TaskSolverModelDescriptor` 锁。prepare 要求其 solver identity、digest、root、稳定
joint layout、reference-link 集合及 neutral transform 与已加载 backend 发布的
descriptor 匹配；缺失或畸形 descriptor 分别以
`arm_model_descriptor_required` 或 `arm_model_descriptor_invalid` 失败。物理 model
digest 也必须匹配该锁。物理 `native_root_link` 与 solver `root_link` 可以不同，二者
关系由 backend 发布的 neutral reference transform 定义。当前不支持 joint rename，
所以 solver joint layout 的每个名称必须是相同的稳定物理 joint ID。仅当实际
descriptor 声明 `multi_robot_isolation=True` 时，一个有状态 solver key 才能服务
多个 robot instance。

静态 projection safety 属于单独传入的
`TaskProjectionSafetyEvidenceProvider`，不属于 solver backend 或 simulator。
`TaskProjectionSafetyEvidenceRequest` 包含 `profile`、`robot_instance_id`、`arm`、
`physical_model_sha256`、`solver_model_id`、`solver_model_sha256`、
`reference_link`、`carrier_joint_ids` 与 `projection_spec_digest`。
`TaskProjectionSafetyAttestation` 重复这组精确 identity，并增加严格的
`carrier_prefix_preserved=True` 与
`collision_geometry_preserved=True`。对于非 identity binding，
`projection_safety_evidence(request)` 必须返回完全匹配的 attestation。provider 的
强类型错误码为
`not_available`、`invalid_request` 与 `evidence_generation_failed`；identity 跳过这项
静态证明。

包括 identity 在内的每个 projected binding 都要求 simulator 实现
`ProjectedMotionAdmissionPort`。求解前还必须显式观测到 frozen carrier 的物理
velocity 与 acceleration 都为零。提交时，
`submit_projected_motion(command)` 会针对当前 observation、generation、
world/simulation/model/controller 与 planning-environment basis（含 attachment）原子
校验 provenance、获取并持有 carrier hold 至 terminal result 或 cancel，并提交
motion。
拒绝以 `ProjectedMotionAdmissionError` 和
`ProjectedMotionAdmissionErrorCode` 返回，错误码包括 `invalid_provenance`、
`stale_basis`、`model_changed`、`world_changed`、`attachments_changed`、
`controller_changed`、`hold_unavailable` 与 `authority_revoked`。正常 binding prepare
会在求解前拒绝缺失 port；若携带 provenance 的 trajectory 仍在没有该 port 时到达
Engine，防御性 submission guard 会报告 `PROJECTED_MOTION_ADMISSION_REQUIRED`。在
协调、原子的 base/arm control 实现前，`PLANNED` 总会在 binding prepare 阶段被拒绝。

cuRobo 仅在 `CuroboConfig.publish_model_descriptor=True` 时实现
`ArmSolverModelDescriptorProvider`。该显式 opt-in 在构造时加载实际 native model，
冻结确定性 digest、实际 base root 与 active-joint layout，只把 root 作为 identity
reference 发布，并让后续 Motion/IK/MPC 构造复用同一 native configuration。ID 为
`curobo:<actual-base-link>:<sha-prefix>`；digest 绑定 resolved configuration 及 native
kinematic map/transform、limit、cspace/locked state 与 link sphere，并设
`multi_robot_isolation=False`。默认 `False` 保持 lazy loading 且不暴露 descriptor。
Lula 没有 provider。cuRobo 所选 reference 必须等于实际 solver root；当前不发布
下游 neutral-FK reference。产品尚未接入
safety-evidence 或 projected-admission 实现，因此 projected 产品路径仍会默认拒绝。
identity/frozen execution 只对提供相应 descriptor、evidence 与 admission 契约的
integration 可用。

projected profile 绝不回退 `TaskPlanningSnapshotProvider`。成功恢复后，
`TimedTrajectory.provenance` 带有 `PhysicalTrajectoryProvenance`，记录 request/robot
及精确 Observation、generation、world/simulation/controller basis，物理与 solver
model identity，planning sequence 与 planning-environment digest，
projection/input/context digest，reference link、carrier-joint ID 与捕获的 carrier
position，以及 world frame 与捕获的原生根 pose。它是不可变审计和下游校验数据，
本身不证明 world 或 control authority 仍然有效。
Scenario intent codec 未实现这道原子 gate，因此会以
`PHYSICAL_PROVENANCE_UNSUPPORTED` 拒绝这类 trajectory。

## Result 与错误处理

所有可能失败的 API 都返回项目自有的
`Result[T, E] = Ok[T] | Err[E]`。调用方必须使用模式匹配或明确的
`isinstance` 分支处理两个变体。项目不提供 `unwrap`、`expect` 或用默认值
隐藏错误分支的接口。

## 配置生命周期

- `TaskCodec`、`load_task`、`loads_task`、`task_from_dict` 返回
  `Result[TaskConfig, ConfigurationError]`，并执行严格 JSON/YAML 解码、
  未知字段检查及 Action recipe 编译。
- `task_to_dict`、`dumps_task` 返回包含 canonical V1 数据或配置错误的
  `Result`。
- `validate_action`、`validate_task` 应用封闭 Action recipe；capability 校验
  使用 `DefinitionValidationContext`。
- `admit_task`、`load_and_admit_task` 返回
  `Result[AdmittedTask, AdmissionError | ConfigurationError]`，冻结 Task 范围的
  pose source 并计算 binding 交集。
- `AdmittedTask.candidates_for` 在 Action/Motion key 不存在时返回明确的
  `Err`，不会抛出异常。

## 领域 DTO

- Task/Action：`TaskConfig`、`TaskPolicy`、`RetryPolicy`、`SnapshotPolicy`、
  `ActionConfig`、`ActionType`、`ActionDefinition`。
- Pose：`PoseConfig`、`PoseEntry`、`PoseSource`、`PoseFrame`、`PoseBinding`、
  `ActionSpecial`。
- Motion：`PoseMotion`、`JointMotion`、`NavigationMotion`、`NavigationPose`、
  `MotionKind`、`AttachmentConfig`、`AttachmentOperation`。

所有 canonical DTO 都是冻结数据类。有序集合使用 tuple，绝对关节映射为只读映射。

外部 authoring schema 不暴露 ActionDefinition 的内部有序 tuple，而使用
recipe-shaped `motions` mapping；Motion 名称只来自 mapping key，未使用的固定可选
槽位显式写成 `null`。每个 Motion body 的判别字段是 `kind`，封闭取值为 `pose`、
`joints` 和 `navigation`；Motion `type` 不作为兼容别名接受。每个 Motion 可指定
一个 `solver_profile`；省略时在完成必要的 pose 解析后直接提交 Simulator。

## 保留的同步 Task 聚合根

`TaskExecution.create(task, simulator, solver_configuration, *,
projection_safety_evidence_provider=None)` 继续用于与
Simulator 无关的 Task 测试和既有内部 adapter，返回
`Result[TaskExecution, TaskExecutionError]`，并遵守以下所有权：

- 一个 `TaskExecution` 创建并独占一个 `UniSolverSession`；
- session 创建本 Task 所需的 backend，并按逆序关闭；
- 调用方与 Simulator adapter 都拿不到 session 或 backend；
- UniSolver 只接收不可变规划 value，绝不接收 `SimulatorPort`；
- `run()` 单次使用，并在成功、Task 失败、取消或 Engine 错误后关闭 session；
  `close()` 幂等。

可选第四个参数 `projection_safety_evidence_provider` 是显式的 middle-composition
authority，只用于非 identity 静态 attestation，绝不从 `simulator` 自动检测。

`TaskSolverConfiguration` 由 `TaskSolverBackend` 声明、`TaskSolverProfile` 路由与
可选 `TaskProjectionBinding` 组成；projected backend 声明携带预期的
`TaskSolverModelDescriptor` 锁，已加载 backend 则发布权威的
`ArmSolverModelDescriptor`。它们属于 Task 层 composition value，不会把 UniSolver
暴露成第二个外部子系统。

对于带 profile 的 arm Motion，Simulator adapter 还需结构化实现
`TaskPlanningSnapshotProvider.planning_snapshot(revision)`。Task 要求返回的
`TaskPlanningSnapshot.source_revision` 与 Engine 使用的
`SimulatorState.revision` 完全一致，并在每次求解前应用对应的不可变
`ArmPlanningContext`。缺失或 revision 不匹配时，不会提交命令。
这是遗留 solver-ready 路径。具有 `TaskProjectionBinding` 的 profile 改为要求
`TaskPhysicalPlanningSnapshotProvider`；Task 只选择 physical path，绝不回退旧
provider。

当前 aggregate 会在创建阶段明确拒绝带 profile 的 navigation，不再伪装为虚拟
base joints；cuRobo 在原生 attached-object materialization 完成前会明确拒绝非空
attachment context。

## 内部同步 Simulator 边界

`SimulatorPort` 提供状态、动态 frame 解析、Motion 提交/等待/取消及 snapshot
创建/恢复。`MotionExecutionCommand` 始终包含原始 canonical Motion、可选 trajectory
与规划所用的精确 state revision。无 solver 的 command 不携带 trajectory；无
solver 的 `PoseMotion` command 会显式携带 resolved target。

顶层 facade 同时导出下游 adapter 所需的 `SimulatorState`、
`PoseResolutionRequest`、`MotionHandle`、`MotionResult`、`SnapshotHandle`、
`StateRevision`、`TaskPlanningSnapshot`、`TaskPlanningSnapshotProvider`、物理机器人
DTO、`TaskPhysicalPlanningSnapshot`、`TaskPhysicalPlanningSnapshotProvider` 与
`PhysicalTrajectoryProvenance`。facade 还导出
`ProjectedMotionAdmissionPort`、`ProjectedMotionAdmissionError` 与
`ProjectedMotionAdmissionErrorCode`，用于原子提交恢复后的物理 trajectory。

所有 UniSolver 与 Simulator 的交互都经 Task 中转：

```text
legacy:    Simulator -> TaskPlanningSnapshot -> Task -> UniSolverSession
projected: physical facts -> Task Planning View -> 普通 UniSolver request
           solver trajectory -> 请求级 restore + provenance
           -> ProjectedMotionAdmissionPort -> physical control
```

## 低层迁移接口

`SolverPort` 只包含两个同步操作：

- `solve_joint(JointSolveRequest) -> SolveResult`
- `solve_ee_pose(EEPoseSolveRequest) -> SolveResult`

两个操作成功时都返回 timestamp 严格递增的 `TimedTrajectory`。

`TaskExecutionEngine`、`SimulatorPort` 和直接注入 `SolverPort` 仅用于迁移与
Task 聚焦测试，不是 FastSim 部署边界。异步内部路径使用
`ScenarioRuntimeStore`；官方部署路径会在该 store 外增加 SDK adapter。

## 执行

- `TaskExecution.run()` 返回
  `Result[TaskExecutionResult, TaskExecutionError]`。`Ok` 内仍可表达 Task 失败或
  取消；构造、生命周期与清理错误使用 `Err`。
- 低层 `TaskExecutionEngine.run()` 返回
  `Result[TaskExecutionResult, EngineError]`。Task 执行失败仍由成功返回的
  `TaskExecutionResult.status`、错误码、来源和 trace 明确表达。
- `TaskExecutionHost.start()` 与 `wait()` 返回带 `HostError` 的 `Result`，Host
  与 Engine 均保持单次使用。
- `CancellationToken` 在提交前协作取消；已提交 Motion 的取消通过 Simulator
  端口转发。
- `TaskExecutionResult` 包含强类型 Action/Motion record 与有序 `TraceEvent`；
  `execution_result_to_dict` 生成可直接编码为 JSON 的 trace。

## 兼容层

`scenario.compat.v0_1` 导出旧 `ControlChunk`、`ControlTicket`、`ControlResult`、
`ControlClient`、`GeometryClient`、`PluginRuntimeContext` 等名称，并明确声明
`CONTRACT_ORIGIN = "scenario-internal/0.1"` 与 `WIRE_COMPATIBLE = False`。root
import 是为已有 consumer 临时保留的 alias；新代码使用上述推荐名称。

`ACTIVE_COMPATIBILITY` 暴露冻结 `CompatibilityStatus` record。官方 SDK
binding/manifest、目标 lifecycle、target/resource selection、Geometry service 映射、
control admission/query/reconciliation、attachment、recovery、Reset/revoke 与拼写转换
仍待实现。marker 是诊断性迁移 metadata，不是执行有歧义映射的权限；未解决映射
默认拒绝。

`ruletask.compat` 只提供离线 materializer，生成 canonical DTO 后再进入
admission。运行时包不会导入兼容层，也不会隐藏生成 Motion。
