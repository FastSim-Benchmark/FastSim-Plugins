# FastSim Mission

FastSim Mission 是一个面向 Python 3.11+ 的插件：它把不可变的 FastSim Scenario
输入转换为机器人 Task，并为未来的 benchmark evaluation 保留边界。其内部
`behaviour` 分支把机器人 Task 执行为显式、有序的 Motion；`evaluation` 为 benchmark
评分预留。配置可以只含一个分支或同时包含两个分支，目前明确不实现 evaluation
execution。官方 FastSim SDK binding 与目标 lifecycle wrapper 仍待实现，因此当前
入口是内部兼容路径，不能作为已经符合 SDK 合同的证明。

FastSim 负责 Plugin 托管、Observation 与 Geometry
授权、控制仲裁、安全与 backend 执行；本项目负责 Task、Action、Motion、规划、重试、回滚
和语义结果。

当前兼容入口是 [`fastsim-plugin.yaml`](fastsim-plugin.yaml) 中声明的
`scenario.plugin:ScenarioPlugin`。`ruletask` 是完整的内部 Task 实现；
UniSolver 是位于 `ruletask.unisolver` 的 RuleTask 私有子模块，不提供顶层
`unisolver` package 或兼容 facade。

## 产品边界

| 边界 | 接口 | 责任 |
| --- | --- | --- |
| 目标 FastSim Host | SDK adapter 与目标 `prepare/start/stop/close` lifecycle | 持有平台 identity、grant、session、控制权威与清理责任；具体 binding 尚待完成。 |
| 遗留 Plugin 入口 | `ScenarioPlugin.compile/prepare/run/stop` | 在未来 adapter 后运行当前单次使用的兼容 lifecycle。 |
| Scenario 私有 Config 与 Lock | `schemas/config.schema.json`、`plugin_plan_to_dict`、`plugin_plan_from_dict` | 严格校验私有配置，锁定 Task、资源和依赖，并认证冻结私有计划。 |
| SDK adapter 边界 | `scenario.adapters` 与 `*AdapterPort` | 作为唯一可以持有 FastSim SDK object 的层，并将其转换为项目自有的强类型 value。 |
| Runtime 存储边界 | `ScenarioRuntimeStore` | 为内部 runtime 捕获 observation/geometry、解析 pose、持有控制对账状态并提供 recovery。 |
| 物理机器人事实 | `PhysicalRobotModel`、`PhysicalRobotSnapshot`、`TaskPhysicalPlanningSnapshotProvider` | 发布不可变模型 topology 与精确 revision 物理状态，不包含 virtual root、归一化 carrier 或 solver-specific value。 |
| 项目自有执行 value | `ScenarioMotionIntent`、`ExecutionReceipt`、`MotionExecutionOutcome` | 表示内部 intent 与反馈；它们不是 FastSim wire value。 |
| RuleTask 实现与 Planning View | `ruletask`、`TaskProjectionBinding` | 持有 Task/Action/Motion 顺序，把物理事实投影成普通 solver 输入，并在 control 前恢复匹配的 solver result。 |
| Solver 子系统 | `ruletask.unisolver` | 为一次 Task 执行私有持有所配置的 solver backend，只接收普通 root/joint/world/goal，不感知物理投影约定，也绝不隐式读取 FastSim。 |

预期 SDK 路径固定为 `FastSim -> adapter -> ScenarioRuntimeStore ->
AsyncTaskRuntime`。runtime 只依赖项目自有 store 与 `PlannerPort`，不会直接取得
Observation、Geometry、Control、recovery 或 pose service client。store 校验 reset
generation 与精确 revision，持有不可变 Geometry cache 和 active control receipt，
并在尚不能对账的目标 SDK 映射上默认拒绝。完整约束见
[系统边界](docs/interfaces/system-boundary.zh-CN.md)与
[FastSim Plugin 契约](docs/interfaces/fastsim-plugin.md#fastsim-plugin-契约)。

机器人规划路径为：

```text
physical facts -> Task 持有的 Planning View -> 普通 UniSolver request
               -> 请求级 restore -> physical trajectory -> control
```

solver 不会感知 `reference_link`、carrier joint、virtual-root rebase、yaw lift 或
restoration provenance。当前 Task 集成只接受 identity 与 frozen-carrier binding。
非 identity frozen binding 还要求中间层持有、由 digest 绑定的 safety attestation，
证明 carrier-prefix 与 collision-geometry preservation。包括 identity 在内的每个
projected binding 都要求 simulator 实现 `ProjectedMotionAdmissionPort`。求解前必须
观测到 frozen carrier 已静止；提交时该 port 会原子重验 provenance/current basis、
获取 carrier hold 并提交 motion。planned-carrier
binding 会继续被拒绝，直到 control 边界提供协调、原子的 base/arm execution。当前
Scenario intent codec 没有这道 admission gate，因此会明确拒绝携带物理 provenance
的 trajectory。cuRobo 仅在 `CuroboConfig.publish_model_descriptor=True` 时发布实际、
只含 root reference 的 model descriptor；默认配置保持 lazy 且不发布。Lula 没有
descriptor provider。产品尚未接入 safety-evidence 或 projected-admission 实现，
因此 projected 产品路径仍会默认拒绝。

## 仓库结构

- `scenario/`：私有计划 compiler、显式 SDK adapter seam、episode 范围 runtime
  storage、control-intent codec、兼容生命周期与异步 Task runtime。
- `ruletask/`：与仿真器无关的 Task 实现，以及为内部接入和测试保留的公共领域值。
- `ruletask/unisolver/`：私有的内嵌 solver 实现与 backend。
- `fastsim-plugin.yaml`：遗留兼容身份、入口和 session 默认值。
- `schemas/` 与 `presets/`：严格 Plugin 配置 schema 和默认值。
- `docs/`：双语架构、接口与开发文档。
- `examples/`：可执行 Task 配置与接入示例。
- `tests/`：确定性的契约与行为测试。

## 安装与验证

```bash
python -m pip install -e '.[dev]'
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
python -m mypy
python -m compileall -q scenario ruletask
python -m build
```

从[文档索引](docs/README.zh-CN.md)、
[FastSim Plugin 契约](docs/interfaces/fastsim-plugin.md#fastsim-plugin-契约)与
[Task API 参考](docs/interfaces/public-api.zh-CN.md)开始阅读。
