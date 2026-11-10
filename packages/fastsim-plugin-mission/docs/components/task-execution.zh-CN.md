# Mission Task execution

FastSim Mission 以 FastSim Plugin 形式部署。与 Simulator 无关的 Task 实现位于
`fastsim_plugin_mission.task`，私有 solver 子系统内嵌于 `fastsim_plugin_mission.task.unisolver`。当前
`scenario.ScenarioPlugin` 入口是兼容 lifecycle。已安装的 `MissionPlugin` 持有
FastSim SDK lifecycle，执行状态依次为
`READY -> RUNNING -> POSTPROCESSING -> FINALIZING -> SUCCEEDED`；取消或失败时则进入
相应终态。本文同步 Task API 继续作为内部/test 接入 seam。

核心包含严格 JSON/YAML 解码、Task admission、22 种封闭 Action recipe、
Solver/Simulator 编排、retry/snapshot 恢复、确定性 trace 和 Task 聚合根。
`TaskExecution` 是保留的同步聚合根：每次执行独占一个 UniSolver session 及其
backend。在异步 Plugin 路径中，`AsyncTaskRuntime` 只接收 episode 范围的
`ScenarioRuntimeStore` 与 `PlannerPort`，不会取得 SDK service 或 Simulator object。
store 捕获经过校验的 Observation 与精确 revision Geometry，持有静态 model cache
和 control 对账状态，并接受项目自有 `ScenarioMotionIntent`。这些 value 不是
FastSim `ControlChunk` wire DTO。UniSolver 不会取得 store 或任何 service 边界。

私有持有关系桥接层是 `fastsim_plugin_mission.task.solver`。Mission Task 创建并保存 session；
`fastsim_plugin_mission.task.unisolver` 只接收推送的不可变 context。

## Canonical 模型

- Action 只包含 `name`、`type`、`robot`、`motions` 和可选的
  `special.pose_bindings`。
- Motion DTO 分为 `PoseMotion`、`JointMotion`、`NavigationMotion`、
  `FluidMotion`、`PhysicalAttachmentMotion` 与 `CuroboAttachmentMotion`，互不继承。
- Motion body 使用 `kind`。`PoseMotion` 持有 `target`，`JointMotion` 持有 `joints`，
  `NavigationMotion` 持有平面 `pose`，`FluidMotion` 持有 renderer 专用字段；只有外层
  Action 使用 `type`。
- pose、joint 与 navigation Motion 可指定一个 `solver_profile`；省略时绕过规划。
  profile 由 Task 持有的 solver configuration 解析，Action 配置不持有 backend object。
- FluidMotion 拒绝 `arm`、`solver_profile` 与 `attachment`；renderer 专用的外部配置
  只与 `kind` 同级平铺，Python DTO 则持有对应的封闭 typed `effect`。当前 `fill`
  recipe 由必需的定位 Pose 提供 adapter 内部的 source-capture target；该 target 不属于
  流体发射配置。
- pose target 只存在于所属 Motion 内部。target 由一个具名根 `pose` 和有限的 `trans`
  tuple 组成；名称表达每一段正向相对关系，相邻名称必须闭合，例如
  `world_to_place`、`place_to_cup`、`cup_to_ee`。关系可以是常量、绕 Z 轴采样，或现场求
  object 到 robot link 的相对位姿。local/remote 根 candidate 在 admission 时只冻结一次；
  动态根 frame 与 live trans 在每个 attempt 从同一次实时 planning capture 解析。
  target evaluator 只计算最终 pose，不负责选择 solver 或被控 link。
- 物理与 cuRobo attachment 都是独立 Motion。物理 Motion 选择 arm，并允许语义名或直接
  link 名；cuRobo Motion 在 operation/object 之外只选择 solver profile，原生 link 来自
  solver 配置。作者通过 Action 顺序完全控制执行时机，两份状态允许暂时不同步。
- FastSim adapter 的实时 `from_object` 到 `to_link` 变换在存在物理关系时保留原 captured
  relation 路径；没有物理关系时，明确匹配的 Task cuRobo 负载选择允许从同一次 capture
  派生实际物体到 TCP 的相对位姿。物体、机器人、锚点、frame 与观测身份必须一致；关系
  缺失或不唯一时拒绝，不使用静态抓取候选替代实测关系。规划机械臂与导航在提交控制前
  还会核对逻辑负载选择及其相对位姿。
- retry 属于 Task，恢复 Action 前 snapshot 后，从第一个 Motion 重试。
- 不存在 Goal/Evaluator/Behavior、Action 继承、子 Action 或隐藏 Motion 生成。

`fill` recipe 为
`pose:pre_fill? -> pose:fill -> fluid:dispense -> pose:retreat?`，因此定位与视觉
出水具有独立的完成/证据边界。

完整 Pick 示例见 [examples/pick_task.yaml](../../examples/pick_task.yaml)，24 种
recipe 见 [Action support matrix](../reference/action-support-matrix.md)，中文接入
契约见[接入指南](../interfaces/integration-guide.md)，中英文公共 API 索引分别见
[中文版](../interfaces/public-api.zh-CN.md)和[英文版](../interfaces/public-api.md)。

## 保留的同步加载、准入与执行

所有可能失败的公共操作返回 `Result[T, E] = Ok[T] | Err[E]`：

```python
from fastsim_plugin_mission.task import Err, Ok, TaskExecution, load_and_admit_task

admission = load_and_admit_task("examples/pick_task.yaml")
match admission:
    case Err(error):
        report_error(error)
    case Ok(admitted):
        created = TaskExecution.create(
            admitted, simulator_port, solver_configuration
        )

match created:
    case Err(error):
        report_error(error)
    case Ok(execution):
        match execution.run():
            case Err(error):
                report_error(error)
            case Ok(result):
                consume(result)
```

调用方必须显式处理 `Ok` 和 `Err`；项目不提供 `unwrap`、`expect` 或隐藏错误
分支的默认值接口。每个带 profile 的 arm Motion 都由 Task 在 Engine 所用的同一
Simulator revision 上取得不可变 `TaskPlanningSnapshot`，再把 context 推入
UniSolver。`run()`、`close()` 会幂等释放 session 及 backend，`cancel()` 协调
Task 与 solver 的取消。

`TaskExecutionEngine`、`SimulatorPort` 与 `SolverPort` 仅保留为迁移和测试低层
接口。目标 FastSim 接入由
[Plugin 契约](../interfaces/fastsim-plugin.md#fastsim-plugin-契约)中的 adapter/storage
边界定义；已安装的 Plugin 路径使用 Core 公共服务完成控制、可选 world capture、
solver-required world capture、sealed planned-trajectory submission、独立 attachment
`scene.command`、事件发布与 Run 结束。物理 attachment settlement 会重新 capture 到
Task-owned 中心 collision/attachment 事实，而不会保存在第二份 cuRobo-owned state 中。

保留的同步与异步 Task runtime 没有 FluidMotion adapter；它们会在执行任何 Action 前
拒绝包含 FluidMotion 的 Task。该 Motion 的受支持执行入口是已安装的 FastSim Mission
adapter。

## 验证

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
python -m mypy
python -m compileall -q scenario fastsim_plugin_mission.task
python -m build
```

pytest 环境变量用于隔离开发机上与本项目无关的全局 ROS pytest 插件。

机械臂规划和导航的逻辑持物交接从 FastSim 不可变的
`PlanningCaptureView.object_angular_tolerances` 共用物体显式角度策略。
未配置物体仍使用 0.001rad，平移始终保留 1mm 欧氏距离门槛。
0.5° 对应 `angular_rad: 0.008726646259971648`；该策略不创建物理 attachment，
也不证明夹持或接触成功。
