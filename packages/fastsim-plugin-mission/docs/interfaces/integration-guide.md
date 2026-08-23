# RuleTask 内部接入参考

- 包版本：`agent 0.1.0`
- 当前兼容入口：`scenario.ScenarioPlugin`
- 内部 Python namespace：`ruletask`
- Python：`>= 3.11`
- 配置格式：`format_version: 1`
- 文档定位：Task 配置、同步迁移 adapter 与内部测试的完整参考

目标 FastSim 产品接入以 [FastSim Plugin 契约](fastsim-plugin.md#fastsim-plugin-契约)
为权威入口，并固定采用 `SDK adapter -> ScenarioRuntimeStore -> AsyncTaskRuntime`
依赖方向；官方 SDK binding 与目标 lifecycle 尚未交付。本文档
完整保留 V1 Task schema、领域 DTO、同步 `TaskExecution`、`SimulatorPort` 和
`SolverPort` 契约，用于 Plugin 内部实现、迁移 adapter 与确定性单元测试。若本
文档的部署描述与 FastSim Plugin 契约冲突，以后者为准。

## 1. 系统边界

| 角色 | 必须提供或调用的内容 | 不负责的内容 |
| --- | --- | --- |
| 目标 FastSim Plugin Host | 发现目标 manifest，授予 binding/service/session，并调用目标 lifecycle；当前 SDK 路径待实现 | 不解释 Task、Action 或 Planner 语义 |
| `scenario.adapters` | 把 SDK capability/value 转成项目自有 AdapterPort/value | 不把 SDK object 传入 runtime、RuleTask 或 UniSolver |
| `ScenarioRuntimeStore` | 捕获 Observation/Geometry、解析 pose、持有 control 对账与 recovery 状态 | 不决定 Action 配方、retry 或 Planner 算法 |
| `AsyncTaskRuntime` | 执行已冻结计划，持有 Action/Planner/retry，只与 Store 交换项目自有 value | 不加载/准入 Task，不持有 SDK client，也不输出伪 FastSim wire DTO |
| 配置生产方 | 生成严格的 Task YAML/JSON；使用 `motions` 命名槽位 | 不生成运行时轨迹，不调用子 Action |
| 内部 Task 调用方 | 加载、admission、创建 `TaskExecution`、处理结果 | 不注入或持有 UniSolver/backend，不直接编排 Motion |
| 同步迁移 Simulator adapter | 实现状态、frame 解析、Motion 执行、取消、snapshot/restore，以及按 revision 生成规划快照 | 不调用 UniSolver，不决定 Action 配方 |
| Task 聚合根 | 独占 UniSolver session，读取 Simulator、推送不可变 context、调用规划、提交命令、统一取消与清理 | 不把 session/backend 暴露给调用方或 Simulator |
| UniSolver 子系统 | 管理 backend、校验 capability/context、执行 arm 或 navigation 规划 | 不持有 `SimulatorPort`，不主动拉取仿真状态 |
| agent | 严格校验、21 个配方、顺序执行、candidate fallback、retry/snapshot、trace | 不包含具体机器人或 Simulator 进程实现 |

核心中没有 Evaluator、Goal、Behavior、Action 继承或 Action 间调用。一个 Action 仅在其所有非空 Motion 都收到 Simulator 的成功报告后成功；Attachment 是所属 Motion 的尾部操作，也必须包含在该成功报告中。

推荐部署关系：

```mermaid
flowchart LR
    H["FastSim Plugin Host"] --> A["scenario.adapters"]
    O["Observation / Geometry / Control services"] --> A
    A --> S["ScenarioRuntimeStore"]
    S --> P["AsyncTaskRuntime"]
    P -->|"ScenarioMotionIntent"| S
    P --> T["RuleTask runtime"]
    T -->|"owns lifecycle"| U["ruletask.unisolver"]
    U --> LS["solver backends"]
    A --> C["target ControlSession / Executor"]
    C --> SIM["UniRoboSim backend"]
```

图中没有 UniSolver 到 FastSim、Store 或 Simulator 的边。动态状态由 Store 捕获；
每个带 profile 的求解前，Store 按同一 Observation ID、generation 与 world revision
取得 Geometry。静态 entity/link model 按 generation、geometry revision 与 SHA-256
cache，实时 root/link pose 每次重新取得。Task 只把校验后、已冻结且带 revision 的
规划 value 推入 UniSolver。当前 `scenario` 入口只用于兼容执行，调用方不创建
`UniSolverSession`。

导航不保存另一份 robot USD/URDF。Plugin 把 Geometry snapshot 中的 planning
robot 与成功 attach 的 object 投影为机器人局部 `MultiPolygonFootprint`，再交给
Planner。携带 object 的静态 model 由 Geometry Service 首次提供并进入 cache；其
实时 pose 仍在每次求解前请求。Geometry 缺失、revision 不一致、model/state 不
完整或投影失败时，Motion 在提交 `ScenarioMotionIntent` 前以类型化失败终止。

## 2. 保留的同步安装与最短调用路径

安装 wheel：

```bash
python -m pip install fastsim_plugin_mission-0.1.0-py3-none-any.whl
```

以下路径用于内部测试和旧 adapter 迁移，始终先 admission 再执行：

```python
from pathlib import Path

from ruletask import (
    Err,
    Ok,
    TaskExecution,
    execution_result_to_dict,
    load_and_admit_task,
)

# simulator_port 实现 SimulatorPort 和 TaskPlanningSnapshotProvider；
# solver_configuration 使用 TaskSolverConfiguration，由应用 composition root 提供。
admission = load_and_admit_task(Path("configs/pick_cup.yaml"))
match admission:
    case Err(error):
        report_error(error)
    case Ok(admitted):
        created = TaskExecution.create(
            admitted,
            simulator_port,
            solver_configuration,
        )

match created:
    case Err(error):
        report_error(error)
    case Ok(execution):
        match execution.run():
            case Err(error):
                report_error(error)
            case Ok(result):
                json_ready_trace = execution_result_to_dict(result)
```

`TaskExecution` 本身是同步且单次使用的。需要工作线程时，线程持有整个
`TaskExecution` 并调用 `run()`；取消方只调用该对象的 `cancel()`，不能单独关闭
或替换其内部 solver。

不带 solver profile 的 Task 仍通过同一入口执行，可传入空的
`TaskSolverConfiguration`。Task 结束后 session 自动关闭；若尚未运行而决定放弃，
调用 `close()`，重复关闭返回 `Ok(None)`。

低层迁移代码仍可直接运行 Engine：

```python
execution = TaskExecutionEngine(admitted, solver_port, simulator_port).run()
match execution:
    case Err(error):
        report_error(error)
    case Ok(result):
        consume(result)
```

`TaskExecutionEngine`、`TaskExecutionHost`、`SimulatorPort` 与 `SolverPort` 仅用于
旧 adapter 迁移和状态机单元测试。新 FastSim 产品接入不得把它们作为 composition
root。重复执行同一 Task 时，应创建新的 `TaskExecution`，因此每次执行都有独立
UniSolver session。

## 3. 完整 canonical Task 配置

下面的单文件 Pick 配置可直接被 `loads_task(..., "yaml")`、`admit_task(...)` 和 Engine 使用。位置单位为米，四元数顺序为 WXYZ。

<!-- contract-example:task:start -->
```yaml
format_version: 1
name: pick_cup_task
actions:
  - name: pick_cup
    type: pick
    robot: mobile_franka
    motions:
      pre_grasp:
        kind: pose
        arm: left_arm
        solver_profile: default
        pose:
          source: inline
          frame: object
          object: cup
          data:
            - name: top_grasp
              position: [0.0, 0.0, 0.12]
              quaternion: [1.0, 0.0, 0.0, 0.0]
            - name: side_grasp
              position: [0.08, 0.0, 0.02]
              quaternion: [0.7071068, 0.0, 0.7071068, 0.0]
      grasp:
        kind: pose
        arm: left_arm
        solver_profile: default
        pose:
          source: inline
          frame: object
          object: cup
          data:
            - name: top_grasp
              position: [0.0, 0.0, 0.02]
              quaternion: [1.0, 0.0, 0.0, 0.0]
            - name: side_grasp
              position: [0.02, 0.0, 0.02]
              quaternion: [0.7071068, 0.0, 0.7071068, 0.0]
      close:
        kind: joints
        arm: left_arm
        joints:
          finger_left: 0.0
          finger_right: 0.0
        attachment:
          operation: attach
          object: cup
          link: body
      lift:
        kind: pose
        arm: left_arm
        solver_profile: default
        pose:
          source: inline
          frame: ee
          data:
            - name: lift_120mm
              position: [0.0, 0.0, 0.12]
              quaternion: [1.0, 0.0, 0.0, 0.0]
      orient: null
    special:
      pose_bindings:
        - motions: [pre_grasp, grasp]
policy:
  retry:
    max_attempts: 2
  snapshot:
    enabled: true
```
<!-- contract-example:task:end -->

仓库中的另一个已执行测试的实例是 [`../../examples/pick_task.yaml`](../../examples/pick_task.yaml)。

## 4. Task、Action 和 policy 字段

### 4.1 根级 Task

| 字段 | 类型 | 必填 | 默认 | 契约 |
| --- | --- | --- | --- | --- |
| `format_version` | integer | 是 | 无 | 必须为 `1`，且必须是根对象第一字段；只表示序列化格式版本 |
| `name` | non-empty string | 是 | 无 | Task 名称 |
| `actions` | non-empty array | 是 | 无 | 按数组顺序执行；Action `name` 在 Task 内唯一 |
| `policy` | object | 否 | snapshot 开启、单次 attempt | 只允许 `retry`、`snapshot` |

未知字段一律拒绝。布尔值不被当作整数或浮点数接受。

### 4.2 Action

| 字段 | 类型 | 必填 | 契约 |
| --- | --- | --- | --- |
| `name` | non-empty string | 是 | Task 内唯一 ID；必须是 Action 对象第一字段 |
| `type` | closed string enum | 是 | 必须是第 8 节列出的 21 种类型之一 |
| `robot` | non-empty string | 是 | 传给 Solver/Simulator 的机器人 ID |
| `motions` | non-empty mapping | 是 | key 是 Motion 名；value 是 Motion body 或合法的 `null` |
| `special` | object | 否 | V1 只允许强类型 `pose_bindings` |

外部配置禁止 `motion_list`。Motion 名称只写在 `motions` 的 key 上，Motion body 内禁止重复 `name`。

`motions` 的映射顺序不决定执行顺序。加载器按照 ActionDefinition 的配方顺序编译：

- 固定必填槽位必须存在且不能为 `null`。
- 固定可选槽位也必须存在；不使用时写 `null`。
- `twist_001..N` 等系列必须从 `001` 开始、三位补零、连续且每项非空。
- 未被该 ActionDefinition 声明的槽位一律拒绝。

### 4.3 Task policy

| 路径 | 类型 | 默认 | 契约 |
| --- | --- | --- | --- |
| `policy.retry.max_attempts` | integer `>= 1` | `1` | 包含第一次执行；`1` 表示不做 Action restart |
| `policy.snapshot.enabled` | boolean | `true` | 在每个 Action 前创建 snapshot |

当 `max_attempts > 1` 时，`snapshot.enabled` 必须为 `true`。Policy 只能出现在 Task 根级，不能写在 Action 或 Motion 中。

## 5. 三种 Motion

三种 Motion 是互不继承的封闭类型。所有数值必须有限。`kind` 只描述目标数据
形态；是否调用 Solver 由独立的可选 `solver_profile` 决定。

### 5.1 PoseMotion

```yaml
move:
  kind: pose
  arm: left_arm
  solver_profile: default
  pose:
    source: inline
    frame: world
    data:
      - name: target
        position: [0.4, 0.0, 0.6]
        quaternion: [1.0, 0.0, 0.0, 0.0]
```

| 字段 | 类型 | 必填 | 契约 |
| --- | --- | --- | --- |
| `kind` | literal `pose` | 是 | 表示位姿目标；不承诺笛卡尔直线插值 |
| `arm` | non-empty string | 是 | 决定 TCP，并传入 pose resolver 和 Solver |
| `pose` | PoseConfig | 是 | 规则见第 6 节 |
| `solver_profile` | non-empty string | 否 | 一个抽象 profile key；省略时不调用 Solver |
| `attachment` | AttachmentConfig | 否 | 是否允许及具体操作由 Action 配方约束 |

Engine 对 candidate 调用 `SimulatorPort.resolve_pose`。存在 `solver_profile` 时，再把
profile 和解析结果传给 `SolverPort.solve_ee_pose`；省略时直接把解析结果放入
`MotionExecutionCommand.resolved_target`，且 trajectory 为 `None`。

### 5.2 JointMotion

```yaml
move:
  kind: joints
  arm: left_arm
  solver_profile: default
  joints:
    shoulder_joint: 0.25
    elbow_joint: -0.8
```

| 字段 | 类型 | 必填 | 契约 |
| --- | --- | --- | --- |
| `kind` | literal `joints` | 是 | 绝对 joint target；arm 与 EE joint 使用同一种 kind |
| `arm` | non-empty string | 是 | 必须匹配 SimulatorState 中 `(robot, arm)` capability |
| `joints` | non-empty map[string, number] | 是 | joint 名唯一、值有限，单位由机器人 joint 定义 |
| `solver_profile` | non-empty string | 否 | 存在时调用 `solve_joint`；省略时直接提交绝对 joints |
| `attachment` | AttachmentConfig | 否 | 当前 21 个配方的 Joint 槽位均不允许 attachment |

`move_to_joint_state` 的 `move` 必须提供该 arm 的完整 joint 集；`restore_joint_state` 的 `restore` 可提供已知 joint 的非空子集，但仍是绝对值。

### 5.3 NavigationMotion

```yaml
navigate:
  kind: navigation
  solver_profile: default
  pose:
    x: 1.2
    y: -0.4
    yaw: 1.5707963
```

| 字段 | 类型 | 必填 | 单位/契约 |
| --- | --- | --- | --- |
| `kind` | literal `navigation` | 是 | 平面移动底盘导航目标 |
| `solver_profile` | non-empty string | 否 | 存在时调用 `solve_joint`；省略时直接提交导航目标 |
| `pose.x` | number | 是 | 米 |
| `pose.y` | number | 是 | 米 |
| `pose.yaw` | number | 是 | 弧度；必须显式提供 |
| `attachment` | AttachmentConfig | 否 | `navigate` 配方不允许 attachment |

存在 profile 时，Engine 将目标转换成绝对虚拟 joint map `base_x`、`base_y`、
`base_yaw`，以 `JointSolveRequest(arm=None)` 调用 `solve_joint`。Solver 不支持这些
虚拟 joint 时必须返回 `unsupported`。

### 5.4 AttachmentConfig

| 字段 | 类型 | 必填 | 契约 |
| --- | --- | --- | --- |
| `operation` | `attach` 或 `detach` | 是 | 在所属 Motion 本体成功后执行 |
| `object` | non-empty string | 是 | Simulator 中的对象 ID |
| `link` | non-empty string | 否 | 对象 link ID |

Attachment 不是第四种 Motion。Simulator 必须把“Motion 本体 + 尾部 Attachment”视为同一个提交：任一部分失败都返回 `MotionStatus.FAILED`。同一 Action 的所有 attachment 必须使用同一 `object`；非空 `link` 必须一致。

### 5.5 解码后的 Python Motion DTO

配置 body 不重复 `name`，但 codec 会把 `motions` 映射 key 写入不可变 DTO 的 `.name`。Solver/Simulator adapter 实际收到的属性如下：

| Python 类型 | 不可变属性 |
| --- | --- |
| `PoseMotion` | `name`、`kind: MotionKind.POSE`、`arm`、`pose`、`solver_profile: str | None`、`attachment` |
| `JointMotion` | `name`、`kind: MotionKind.JOINTS`、`arm`、`joints`、`solver_profile: str | None`、`attachment` |
| `NavigationMotion` | `name`、`kind: MotionKind.NAVIGATION`、`pose`、`solver_profile: str | None`、`attachment`；没有 `arm` |

```python
from ruletask import (
    AttachmentConfig,
    AttachmentOperation,
    PoseMotion,
    JointMotion,
    MotionKind,
    NavigationMotion,
)
```

这些类都是 frozen dataclass；`joints` 在构造时复制为只读 mapping。Adapter 不应原地修改 request、Motion、Pose、state 或 trajectory。

## 6. Pose 接口

Pose 只允许嵌入 PoseMotion。每个 PoseEntry 表示一个候选。

### 6.1 PoseEntry

```yaml
- name: target
  position: [0.4, 0.0, 0.6]
  quaternion: [1.0, 0.0, 0.0, 0.0]
```

| 字段 | 类型 | 单位/顺序 | 契约 |
| --- | --- | --- | --- |
| `name` | non-empty string | 无 | 同一 Pose source 内唯一；candidate binding 使用此名称 |
| `position` | exactly 3 numbers | 米，`[x, y, z]` | 必须有限 |
| `quaternion` | exactly 4 numbers | WXYZ，`[w, x, y, z]` | 必须非零，norm 与 1 的差不超过 `1e-3`；不会静默归一化 |

这里的 `name: target` 是 candidate 名称，不是 Motion 名称。Motion 名称来自外层 `motions` key。

### 6.2 PoseConfig

| 字段 | 类型 | 必填 | 契约 |
| --- | --- | --- | --- |
| `source` | `inline` / `local` / `remote` | 是 | candidate 数据来源 |
| `frame` | `world` / `robot` / `object` / `object_link` / `ee` | 是 | candidate 的 authored frame |
| `data` | PoseEntry array 或 string | 是 | 类型由 `source` 决定 |
| `object` | non-empty string | 条件必填 | `object`、`object_link` frame 必填 |
| `link` | non-empty string | 条件必填 | 仅 `object_link` frame 必填 |

Frame 字段矩阵：

| `frame` | `object` | `link` | 解析责任 |
| --- | --- | --- | --- |
| `world` | 禁止 | 禁止 | 仍调用 `resolve_pose`；适配器通常原样返回 candidate |
| `robot` | 禁止 | 禁止 | Simulator 按实时 robot frame 解析 |
| `object` | 必填 | 禁止 | Simulator 按实时 object frame 解析 |
| `object_link` | 必填 | 必填 | Simulator 按实时 object link frame 解析 |
| `ee` | 禁止 | 禁止 | Simulator 按指定 `arm` 的实时 TCP frame 解析 |

Engine 在每次 Action attempt 的每次 pose planning 前读取实时 state，并调用：

```python
resolved: PoseEntry = simulator.resolve_pose(
    PoseResolutionRequest(
        robot=action.robot,
        arm=motion.arm,
        pose=motion.pose,
        candidate=candidate,
        state_revision=state.revision,
    )
)
```

返回的 `PoseEntry.name` 必须与输入 candidate 的 `name` 完全一致，否则任务以 `PORT_CONTRACT_ERROR` 失败。

### 6.3 source 行为

`inline`：

```yaml
source: inline
data:
  - name: candidate_a
    position: [0.0, 0.0, 0.1]
    quaternion: [1.0, 0.0, 0.0, 0.0]
```

`local`：

```yaml
source: local
data: poses/cup_grasps.yaml
```

相对路径由 `load_and_admit_task(task_path)` 按 Task 文件所在目录解析。直接调用 `admit_task` 时必须显式传 `base_path`。外部 pose 文件是裸 PoseEntry 数组：

```yaml
- name: top_grasp
  position: [0.0, 0.0, 0.02]
  quaternion: [1.0, 0.0, 0.0, 0.0]
- name: side_grasp
  position: [0.02, 0.0, 0.02]
  quaternion: [0.7071068, 0.0, 0.7071068, 0.0]
```

`remote`：

```yaml
source: remote
data: https://config.example/poses/cup_grasps.yaml
```

默认 remote loader 只接受 HTTP(S)，超时 10 秒，最大 10 MiB，要求 UTF-8，并使用 safe YAML/JSON 解析。认证或对象存储使用注入 loader：

```python
from ruletask import load_and_admit_task

def authenticated_loader(url: str) -> bytes:
    return object_store_client.read(url)  # 返回 UTF-8 YAML/JSON bytes

admission = load_and_admit_task(
    "configs/task.yaml",
    remote_loader=authenticated_loader,
)
match admission:
    case Err(error):
        report_error(error)
    case Ok(admitted):
        consume(admitted)
```

所有 `inline`、`local`、`remote` 数据都在 admission 中冻结为 Task-scoped `AdmittedPoseSet`，带 SHA-256 digest。源文件或 URL 在运行期间变化不会影响已 admitted Task。

### 6.4 pose_bindings

```yaml
special:
  pose_bindings:
    - motions: [pre_grasp, grasp]
```

约束：

- 每组至少两个唯一的 PoseMotion 名。
- 名称必须引用同一 Action 的非空 `pose` 槽位。
- 一个 Motion 最多属于一组。
- Admission 计算各 Motion 的 candidate name 交集；交集为空时拒绝。
- 运行时第一次成功规划选定 candidate name，组内后续 Motion 必须使用同名 candidate。
- Simulator retry 后选择被清除并重新解析、重新规划。
- `pick_and_place` 强制存在一组同时包含 `grasp` 和 `place`。

## 7. 配置加载与 admission API

### 7.1 导入路径

```python
from ruletask import (
    AdmittedTask,
    TaskConfig,
    admit_task,
    dumps_task,
    load_and_admit_task,
    load_task,
    loads_task,
    task_from_dict,
    task_to_dict,
    validate_task,
)
from ruletask.config import SerializationFormat
from ruletask.errors import AdmissionError, ConfigurationError
```

### 7.2 函数签名

| API | 签名 | 用途 |
| --- | --- | --- |
| `load_task` | `(path: str | Path) -> Result[TaskConfig, ConfigurationError]` | 按 `.json` / `.yaml` / `.yml` 后缀读取并严格解码 |
| `loads_task` | `(text: str, format: SerializationFormat | str) -> Result[TaskConfig, ConfigurationError]` | 从字符串解码；format 是 `json` 或 `yaml` |
| `task_from_dict` | `(value: object) -> Result[TaskConfig, ConfigurationError]` | 从已解析对象解码 |
| `task_to_dict` | `(task: TaskConfig) -> Result[dict[str, object], ConfigurationError]` | 输出 canonical name-keyed schema |
| `dumps_task` | `(task: TaskConfig, format: SerializationFormat | str) -> Result[str, ConfigurationError]` | 输出 canonical JSON/YAML |
| `validate_task` | `(task, *, context=None) -> None` | 校验配方、arm、attachment、binding；可附加 capability context |
| `admit_task` | `(task, *, base_path=None, remote_loader=None) -> Result[AdmittedTask, AdmissionError | ConfigurationError]` | 校验并冻结所有 pose source/binding |
| `load_and_admit_task` | `(path, *, remote_loader=None) -> Result[AdmittedTask, AdmissionError | ConfigurationError]` | 推荐入口；自动以 Task 文件目录作为 local base |

`TaskConfig` 和 `ActionConfig` 是解码后的不可变执行 IR。外部 authoring schema 的 `motions` mapping 会被编译为 `ActionConfig.motion_list` tuple；配置生产方应通过 codec 构造 Task，而不是依赖内部 tuple 布局。

| Python DTO | 不可变属性 |
| --- | --- |
| `TaskConfig` | `format_version: int`、`name: str`、`actions: tuple[ActionConfig, ...]`、`policy: TaskPolicy` |
| `ActionConfig` | `name: str`、`type: ActionType`、`robot: str`、`motion_list: tuple[MotionConfig, ...]`、`special: ActionSpecial | None` |
| `TaskPolicy` | `retry: RetryPolicy`、`snapshot: SnapshotPolicy` |
| `RetryPolicy` | `max_attempts: int` |
| `SnapshotPolicy` | `enabled: bool` |

### 7.3 错误

| `Err` 变体 | 何时发生 | 调用方处理 |
| --- | --- | --- |
| `ConfigurationError` | 语法之后的字段、类型、配方、版本错误 | 视为不可执行配置；其 `path` 和 `detail` 可直接展示 |
| `AdmissionError` | local/remote 读取、PoseEntry 内容或 binding 交集错误 | 修复资源或 loader 后重新 admission |
| `ValueError` | 无法从文件后缀推断格式、非法 format 参数 | 修正调用参数 |

不要把 admission 失败交给 retry policy；此时 Simulator 尚未执行 Motion。

### 7.4 AdmittedTask

| 字段/方法 | 类型 | 含义 |
| --- | --- | --- |
| `task` | `TaskConfig` | 不可变 Task IR |
| `pose_sets` | `tuple[AdmittedPoseSet, ...]` | 每个 PoseMotion 恰好一个冻结 candidate set |
| `pose_bindings` | `tuple[AdmittedPoseBinding, ...]` | 已计算共同 candidate name 的 binding |
| `candidates_for(action_name, motion_name)` | `Result[tuple[PoseEntry, ...], AdmissionError]` | 查询冻结 candidates；未知键返回 typed `Err` |
| `binding_for_motion(action_name, motion_name)` | binding 或 `None` | 查询 Motion 所属 binding |

## 8. 21 个 Action 的命名槽位

图例：`P=pose`、`J=joints`、`N=navigation`；`?` 表示 value 可为 `null`；`001..N` 表示至少一个连续编号 key。

| `type` | `motions` 槽位及执行顺序 |
| --- | --- |
| `move` | `P(move)` |
| `navigate` | `N(navigate)` |
| `move_to_joint_state` | `J(move)`，完整 arm joint set |
| `restore_joint_state` | `J(restore)`，绝对非空子集 |
| `retreat` | `P(retreat)` |
| `grasp` | `J(close)` |
| `release` | `J(open+detach)` |
| `safe_release` | `J(partial_open+detach) -> P(retreat) -> J(open)` |
| `acquire` | `P(pre_grasp)? -> P(grasp) -> J(close+attach)` |
| `pick` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(lift) -> P(orient)?` |
| `place` | `P(pre_place)? -> P(place) -> J(open+detach) -> P(retreat)?` |
| `insert` | `P(pre_insert)? -> P(insert) -> J(open+detach)? -> P(retreat)?` |
| `pull` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(pull)` |
| `push` | `J(prepare) -> P(approach) -> P(push) -> P(retreat)?`；禁止 attach |
| `click` | `J(prepare) -> P(approach) -> P(press) -> P(retreat) -> J(open)?` |
| `twist` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(twist_001..N) -> J(open+detach) -> P(retreat)?` |
| `pour` | `P(pre_pour)? -> P(pour_001..N)`；不改变已有 attachment |
| `pull_revolute` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(pull_arc_001..N) -> J(partial_open+detach) -> P(retreat) -> J(open)` |
| `push_revolute` | `J(prepare) -> P(approach) -> P(push_arc_001..N) -> P(clearance) -> J(open)?` |
| `pull_and_push_revolute` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(pull_arc_001..N) -> P(push_arc_001..N) -> J(partial_open+detach) -> P(retreat) -> J(open)` |
| `pick_and_place` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(lift) -> P(pre_place)? -> P(place) -> J(open+detach) -> P(retreat)?`；`grasp/place` 必须 binding |

每个 ActionDefinition 独立声明完整配方。上述相似片段不表示 Action 复用、继承或 Action 间调用。
配方只约束目标形态和顺序；每个非空 Motion 都可独立指定一个
`solver_profile`，或省略该字段直接提交。

## 9. 低层迁移接口：SolverPort

本节只记录旧 adapter 的迁移契约，以便现有测试和实现平滑过渡。新接入使用
`TaskExecution`、`TaskSolverConfiguration` 和 Task-owned planning snapshot，
不实现或注入 `SolverPort`。

### 9.1 必须实现的方法

```python
from ruletask import EEPoseSolveRequest, JointSolveRequest, SolveResult

class MySolverAdapter:
    def solve_joint(self, request: JointSolveRequest) -> SolveResult:
        ...

    def solve_ee_pose(self, request: EEPoseSolveRequest) -> SolveResult:
        ...
```

`SolverPort` 是 structural `runtime_checkable` Protocol；adapter 不必继承它，只要精确实现这两个方法签名。需要启动时检查可使用 `isinstance(adapter, SolverPort)`，但该检查只验证方法存在，完整语义仍应由集成测试验证。

`SolverPort` 恰好有两个同步方法：

| 方法 | 输入 | 调用场景 |
| --- | --- | --- |
| `solve_joint` | `JointSolveRequest` | 带 `solver_profile` 的 JointMotion 和 NavigationMotion |
| `solve_ee_pose` | `EEPoseSolveRequest` | 带 `solver_profile` 且已解析 frame 的 PoseMotion candidate |

没有 `solver_profile` 的 Motion 不调用 Solver。旧 adapter 负责把 profile 映射
到具体 solver。聚合路径中该职责已经移入 Task 私有 planner bridge，调用方看不到
该 bridge。

### 9.2 JointSolveRequest

| 字段 | 类型 | JointMotion | NavigationMotion |
| --- | --- | --- | --- |
| `robot` | string | Action robot | Action robot |
| `arm` | string 或 `None` | 等于 Motion arm | 必须为 `None` |
| `motion` | `JointMotion | NavigationMotion` | 原始 Motion | 原始 Motion |
| `solver_profile` | non-empty string | 等于 Motion profile | 等于 Motion profile |
| `joint_targets` | read-only map | 配置中的绝对 joints | `base_x/base_y/base_yaw` |
| `state` | `SimulatorState` | 规划所用完整实时 state | 同左 |

### 9.3 EEPoseSolveRequest

| 字段 | 类型 | 契约 |
| --- | --- | --- |
| `robot` | string | Action robot |
| `arm` | string | 等于原始 PoseMotion arm |
| `motion` | `PoseMotion` | 原始 canonical Motion，含 authored PoseConfig/Attachment |
| `solver_profile` | non-empty string | 等于 Motion profile |
| `target` | `PoseEntry` | Simulator 已解析的 candidate；name 必须保留 |
| `state` | `SimulatorState` | 与 pose resolution/command revision 对应的 state |

### 9.4 SolveResult

`SolveStatus` 值为 `succeeded`、`no_solution`、`unsupported`、`failed`、`cancelled`。

| status | trajectory | error_code | Engine 行为 |
| --- | --- | --- | --- |
| `succeeded` | 必须有 | 必须为 `None` | 创建 MotionExecutionCommand |
| `no_solution` | 必须无 | 必须非空；通常 `NO_SOLUTION` | `pose` 尝试下一个 candidate；不 restore |
| `unsupported` | 必须无 | 必须非空 | Motion 失败，不自动 retry |
| `failed` | 必须无 | 必须非空 | Motion 失败，不自动 retry |
| `cancelled` | 必须无 | 必须非空 | Task 取消 |

推荐构造方式：

```python
from ruletask import (
    SolveResult,
    SolveStatus,
    TimedTrajectory,
    TimedTrajectoryPoint,
)

trajectory = TimedTrajectory(
    points=(
        TimedTrajectoryPoint(
            time_from_start=0.0,
            joints={"joint_1": 0.0, "joint_2": 0.0},
        ),
        TimedTrajectoryPoint(
            time_from_start=1.0,
            joints={"joint_1": 0.5, "joint_2": -0.25},
        ),
    )
)
success = SolveResult.succeeded(trajectory)
no_solution = SolveResult.no_solution("IK did not converge")
unsupported = SolveResult.unsupported("virtual base joints unavailable")
failed = SolveResult(
    status=SolveStatus.FAILED,
    error_code="SOLVER_INTERNAL",
    message="planner process unavailable",
)
```

### 9.5 TimedTrajectory

| 字段 | 契约 |
| --- | --- |
| `points` | 非空 tuple |
| `time_from_start` | 有限、`>= 0`，且严格递增 |
| `joints` | 非空、名称非空、值有限 |
| joint set | 每个 point 的 joint 名集合必须完全相同 |

Solver 抛出异常会被 Engine 转成 `PORT_ERROR`，不会触发 snapshot retry。适配器应把正常的“无解”表示为 `SolveStatus.NO_SOLUTION`，不要用异常表示。

## 10. SimulatorPort / IPC 接口

### 10.1 必须实现的方法

```python
from ruletask import (
    MotionExecutionCommand,
    MotionHandle,
    MotionResult,
    PoseResolutionRequest,
    SimulatorState,
    SnapshotHandle,
    PlanningSnapshotError,
    PoseEntry,
    Result,
    TaskPlanningSnapshot,
)

class MySimulatorAdapter:
    def read_state(self) -> SimulatorState:
        ...

    def resolve_pose(self, request: PoseResolutionRequest) -> PoseEntry:
        ...

    def submit_motion(self, command: MotionExecutionCommand) -> MotionHandle:
        ...

    def wait_motion(
        self, handle: MotionHandle, timeout: float | None = None
    ) -> MotionResult:
        ...

    def cancel_motion(self, handle: MotionHandle) -> None:
        ...

    def create_snapshot(self) -> SnapshotHandle:
        ...

    def restore_snapshot(self, snapshot: SnapshotHandle) -> SimulatorState:
        ...

    def planning_snapshot(
        self, revision: int | str
    ) -> Result[TaskPlanningSnapshot, PlanningSnapshotError]:
        ...
```

七个稳定方法名是 `read_state`、`resolve_pose`、`submit_motion`、`wait_motion`、`cancel_motion`、`create_snapshot`、`restore_snapshot`。

`SimulatorPort` 同样是 structural `runtime_checkable` Protocol，不要求显式继承；方法签名和本节行为契约都必须满足。

`planning_snapshot` 属于补充的 `TaskPlanningSnapshotProvider`，不是 UniSolver
接口。Task 含有带 profile 的 arm Motion 时必须实现；纯直通 Task 可省略。

这些方法是同步 Python 端口；适配器内部可以通过 RPC、socket、shared memory 或消息总线访问持续运行的独立 Simulator 进程。Action 配置中不得出现进程地址、solver 部署或 IPC 参数。

### 10.2 SimulatorState

```python
from ruletask import SimulatorState

state = SimulatorState(
    revision="episode-42:state-17",
    arm_joint_names={
        ("mobile_franka", "left_arm"): (
            "shoulder_joint",
            "elbow_joint",
            "wrist_joint",
        )
    },
    joint_positions={
        ("mobile_franka", "left_arm"): {
            "shoulder_joint": 0.0,
            "elbow_joint": -0.4,
            "wrist_joint": 0.2,
        }
    },
)
```

| 字段 | 契约 |
| --- | --- |
| `revision` | 非负 integer 或非空 string；不透明 token，Engine 只传递/比较，不做算术 |
| `arm_joint_names` | key 为 `(robot, arm)`；每个 value 是非空、无重复 joint tuple |
| `joint_positions` | 必须为每个 capability key 提供 entry，joint 集必须与 `arm_joint_names` 完全一致 |

返回状态必须是同一 revision 下的原子快照。Engine 在能力预检、每个 Motion 规划前分别调用 `read_state`。

### 10.3 PoseResolutionRequest

见第 6.2 节。适配器必须使用 `state_revision` 对应的实时 frame 数据，并返回同名 PoseEntry。若 Simulator 无法解析，应抛出端口异常或返回由上层 IPC adapter 转换的异常；Engine 将其记录为 `PORT_ERROR`，不会误判为 Solver `NO_SOLUTION`。

### 10.4 MotionExecutionCommand

| 字段 | 类型 | 契约 |
| --- | --- | --- |
| `motion` | 三种 Motion DTO 之一 | 原始 canonical Motion，包含 attachment 和 profile |
| `trajectory` | TimedTrajectory 或 `None` | 有 profile 时必须有；无 profile 时必须为 `None` |
| `state_revision` | StateRevision | Solver 规划所使用的 state revision |
| `resolved_target` | PoseEntry 或 `None` | PoseMotion 必须有；其他 kind 必须为 `None` |

Handle DTO：`MotionHandle` 只有一个非空 `id: str`；`SnapshotHandle` 包含非空 `id: str` 和捕获时的 `state_revision: StateRevision`。

适配器应在提交前检测 revision 是否仍可执行。若已过期，可返回失败结果，例如 `error_code="STALE_STATE"`；是否允许 Action retry 由适配器设置 `retry_hint`。

### 10.5 submit / wait / cancel

- `submit_motion` 必须快速返回唯一、非空 `MotionHandle.id`。
- `wait_motion(handle, timeout=None)` 等待终态。
- 当有限 `timeout` 到期但 Motion 仍运行时，必须抛出 Python `TimeoutError`；这不是 Motion 失败，Engine 会继续轮询。
- 其他异常被视为 `PORT_ERROR`。
- `cancel_motion` 请求终止已提交 Motion；请求后 `wait_motion` 必须最终返回 `cancelled` 或其他明确终态。
- 一个 Engine 串行提交 Motion。多个 Host 共享一个 adapter 时，adapter 自己负责线程安全和 handle 隔离。

### 10.6 MotionResult

`MotionStatus` 值为 `succeeded`、`failed`、`cancelled`。`RetryHint` 值为 `retry`、`do_not_retry`。

| status | error_code | retry_hint | 契约 |
| --- | --- | --- | --- |
| `succeeded` | 必须为 `None` | 必须为 `do_not_retry` | Motion 本体及 attachment 均完成 |
| `failed` | 必须非空 | `retry` 或 `do_not_retry` | `retry` 仅表示可在 restore 后重跑整个 Action |
| `cancelled` | 必须非空 | 通常 `do_not_retry` | Engine 不对取消做 Action retry |

所有结果都必须包含终态 `state_revision`。构造示例：

```python
from ruletask import MotionResult, MotionStatus, RetryHint

ok = MotionResult.succeeded(state_revision="episode-42:state-18")
transient_failure = MotionResult(
    status=MotionStatus.FAILED,
    error_code="TRANSIENT_CONTACT",
    message="contact changed during approach",
    retry_hint=RetryHint.RETRY,
    state_revision="episode-42:state-19",
)
cancelled = MotionResult(
    status=MotionStatus.CANCELLED,
    error_code="CANCELLED",
    message="cancel acknowledged",
    retry_hint=RetryHint.DO_NOT_RETRY,
    state_revision="episode-42:state-19",
)
```

### 10.7 Snapshot 契约

- `create_snapshot()` 在每个 Action 第一次 attempt 前调用，返回 `SnapshotHandle(id, state_revision)`。
- Snapshot 必须覆盖重放该 Action 所需的完整 Simulator 状态，包括机器人、对象、physics 和 attachment 状态。
- `restore_snapshot(snapshot)` 只有在恢复完成且新状态可读时才返回 `SimulatorState`。
- Restore 后 Engine 丢弃 attempt-local resolved pose、candidate selection 和 trajectory，并从 Action 第一 Motion 重新读取状态、解析和规划。
- 同一 Action 的所有 retry 使用第一次 attempt 前创建的同一个 snapshot。

### 10.8 `TaskPlanningSnapshot` 契约

本节是 adapter 直接提供 solver-ready `ArmPlanningContext` 的遗留迁移路径。选择
Planning View projection 的 profile 必须改用第 10.9 节的 raw physical path，且
不得在失败时回退本节。

`planning_snapshot(revision)` 必须基于请求的精确 Simulator revision 生成一个
不可变规划快照，而不是返回“当前最新”状态：

| 字段 | 契约 |
| --- | --- |
| `source_revision` | 必须逐值等于入参 `revision`；这是 Engine/Simulator 的并发控制 token |
| `sequence` | 非负且单调的 integer；这是 UniSolver context revision |
| `arm_contexts` | 只读 mapping，key 为 `(robot, arm)`，value 为 `ArmPlanningContext` |

每个 `ArmPlanningContext` 原子包含同一个规划时刻的 `CollisionWorld`、
`RobotRootState` 和完整 `RobotAttachmentState`。三者的 robot/frame 必须一致，且
context revision 必须等于 snapshot `sequence`。Simulator adapter 可从
`ruletask` 门面导入 `ArmPlanningContext`、碰撞形状/层级、`FrameId`、
`Pose`、`RobotRootState`、`AttachedObject` 与 `RobotAttachmentState`；不需要导入
或创建 `UniSolverSession`。

若请求 revision 已无法重建，provider 返回
`Err(PlanningSnapshotError(STALE_REVISION, ...))`；对象或 arm 不存在时分别返回
`ROBOT_NOT_FOUND` 或 `ARM_NOT_FOUND`。Task 在 snapshot 缺失、revision 不匹配、
context 缺失或 UniSolver 拒绝 context 时终止当前 Motion，且不会调用
`submit_motion`。

核心没有规定 IPC wire schema。若使用 JSON，建议把 Python tuple-key mapping 映射成数组，避免 JSON object key 丢失类型，例如：

```json
{
  "revision": "episode-42:state-17",
  "arms": [
    {
      "robot": "mobile_franka",
      "arm": "left_arm",
      "joint_names": ["shoulder_joint", "elbow_joint", "wrist_joint"],
      "positions": [0.0, -0.4, 0.2]
    }
  ]
}
```

该 JSON 只是推荐 transport envelope，不是 Action 配置格式；adapter 必须无损转换为 `SimulatorState`。

### 10.9 Physical facts and planning-view projection / 物理事实与规划视图投影

#### English contract

The projection path is a Task-owned migration path next to the legacy
`TaskPlanningSnapshotProvider`. It prevents a Simulator adapter from having to
construct the solver-ready `ArmPlanningContext` described in section 10.8.
That legacy provider remains valid for profiles that have not opted into
projection. Once a profile has a projection binding, it must use an exact raw
physical snapshot and must never fall back to section 10.8.

The pure middle-layer API is deliberately separate from UniSolver:

```python
compile_projection(
    definition,
    physical_model,
    solver_joint_layout,
    solver_root_to_reference_neutral=None,
)
project_robot_state(
    request_id,
    snapshot,
    robot_instance_id,
    spec,
    capabilities=ProjectionCapabilities(),
    periodic_lifts=(),
)
restore_trajectory(
    spec,
    trajectory,
    context,
    capabilities=ProjectionCapabilities(),
    periodic_turns=(),
)
```

Every operation returns a typed `Result`. Every `ProjectionCapabilities` flag
defaults to `False`. This low-level value is not part of
`TaskProjectionBinding` and cannot be authored as safety evidence. Task derives
prefix preservation for non-identity projection from a fully matching
middle-layer attestation and frozen-hold availability from the required
`ProjectedMotionAdmissionPort`; every projected binding, including identity,
requires that runtime admission authority. Task rejects `planned` before
solving. The pure project/restore functions also reject `planned` unless a
direct caller explicitly supplies a capability established by a coordinated
control boundary.

If planned execution is eventually enabled for a wrapped continuous yaw,
`periodic_lifts` must contain a `PeriodicJointLift` for the same joint, state
revision, and controller epoch or projection returns
`PERIODIC_LIFT_REQUIRED`/`PERIODIC_LIFT_MISMATCH`. `periodic_turns=()` means
zero full turns. Restoration returns `IMPLICIT_FULL_TURN` if the solver result
contains a different winding; an explicit `PeriodicTurnIntent` is required to
authorize it. Frozen mode holds the captured yaw and needs no lift.
The middleware may create that lift only when sampling/timing and a physical
velocity bound make the branch unambiguous. If motion between two wrapped
samples could exceed half a period, it must fail rather than guess the nearest
branch.

The Simulator side supplies two immutable kinds of physical fact:

- `PhysicalRobotModel` locks model identity/revision/digest, native root link,
  links, and scalar-joint topology. Each joint supplies its stable ID,
  parent/child links, kind, axis, origin, physical limits, neutral value, and
  bounded/continuous plus wrapped/unbounded reporting semantics.
- `PhysicalRobotSnapshot` locks Observation ID, reset generation, world and
  simulation revisions, and timestamp. Its per-robot state supplies robot
  instance/model identity, state revision, controller epoch, native-root world
  pose, every movable joint observation, and the requested physical link
  poses.

It must not supply a virtual root, normalized carrier coordinates, a yaw lift,
solver joint order, or a solver-specific model. The minimal planning semantic
is a stable `reference_link`. `carrier_mode` is selected separately as planning
and execution policy. The middle layer derives the unique path from the native
root to that link and cross-checks the solver layout. Joint names, indices,
axes, coordinate order, and live values are never repeated in the planning
definition, and no robot-name heuristic or identity fallback is allowed.

The ordinary solver binding separately carries an expected
`TaskSolverModelDescriptor` lock: solver model ID/digest, compatible
physical-model digest, solver root, joint layout, and neutral root-to-reference
transforms. The loaded backend is authoritative and must implement
`ArmSolverModelDescriptorProvider`; Task queries its
`ArmSolverModelDescriptor` through the session and requires the expected lock
to match its actual identity, digest, root, layout, reference links, and neutral
transforms. Missing or malformed descriptors fail with
`arm_model_descriptor_required` or `arm_model_descriptor_invalid`.

The physical native root and solver root may differ; the neutral transform on
the selected actual `ArmSolverReferenceLink` defines their relationship and is
passed to `compile_projection`. Every solver `joint_names` entry must still use
the same stable physical joint ID because joint-name remapping is not
supported. A stateful solver key can serve multiple robot instances only when
the actual descriptor advertises `multi_robot_isolation=True`. `planned`
carrier bindings remain rejected.

For multiple robots, select the compiled spec explicitly by robot instance,
physical-model token/digest, solver-model digest, and solver profile. Immutable
model-level specs may be cached, but `ProjectionContext` is never shared between
requests or instances and a stateful solver session remains bound to one
robot/model combination.

The pure compiler validates physical topology, model token, axes, neutral
values, and physical/solver layouts. For a non-identity binding, the middle
layer must explicitly supply `TaskProjectionSafetyEvidenceProvider` to
`TaskExecution.create`. Its request binds the profile, robot instance, arm,
physical-model SHA, solver model ID/SHA, reference link, carrier-joint IDs, and
compiled projection digest. Preparation accepts only a fully matching
`TaskProjectionSafetyAttestation` with strict
`carrier_prefix_preserved=True` and
`collision_geometry_preserved=True`. Missing evidence, a typed provider error
(`not_available`, `invalid_request`, or `evidence_generation_failed`), malformed
results, any mismatch, or either false preservation flag fails closed. Identity
skips this static attestation, but still requires
`ProjectedMotionAdmissionPort`.

Neither static proof may be supplied by the author in `TaskProjectionBinding`;
a successful topology compile or configuration boolean is not evidence.
cuRobo exposes its actual descriptor only with
`CuroboConfig.publish_model_descriptor=True`. The opt-in constructor loads one
native `RobotConfig`/`CudaRobotModel`; later MotionGen/IK/MPC construction
reuses that same native configuration. Its `model_id` is
`curobo:<actual-base-link>:<sha-prefix>`, the SHA binds the resolved config and
native kinematic maps/transforms, limits/cspace/locked state, and link-sphere
facts, and root/joint layout come from the native model. The first slice
publishes only the actual root with an identity transform and
`multi_robot_isolation=False`; a selected reference link that differs from that
root fails closed. The default `False` remains lazy and exposes no provider.
Lula has no descriptor provider.

The cuRobo bridge supplies neither static safety evidence nor runtime
admission. No product evidence/admission implementation is currently wired, so
the projected product path remains closed. Identity/frozen projection is
executable only with integrations that provide the applicable descriptor,
evidence, and admission contracts.

For fixed robots, selecting the native root compiles to identity. The currently
supported mobile form is a validated SE(2) chain of two planar translations and
one continuous yaw rotation. For reference link `L`, solver root `S`, observed
world pose `T_WL`, and the solver's neutral root-to-link transform `T_SL(qn)`,
projection supplies:

```text
T_WS* = T_WL * inverse(T_SL(qn))
```

For a non-identity spec, the selected reference-link world pose must be present
in that same `PhysicalRobotState`; a missing or duplicate pose returns
`REFERENCE_POSE_MISSING`. It is never filled from a later Geometry response.

The carrier start coordinates become `qn`; all other joint coordinates remain
physical. Goals and collision objects remain in the world frame. The resulting
ordinary `JointState`, `RobotRootState`, `CollisionWorld`, goal, and constraints
are the complete solver input. cuRobo, Lula, and other backends remain unaware
of the projection.

Projection and restoration are one request-local transaction. The immutable
context binds request/robot/model/spec identities, Observation/generation/world
and controller basis, physical and solver layouts, captured and neutral carrier
coordinates, virtual root, continuous-yaw branch, and projected-input digest.
Restoration rejects a mismatched result or stale basis. For canonical
zero-neutral SE(2), each output point is restored by group composition:

```text
x = x0 + cos(yaw0) * x' - sin(yaw0) * y'
y = y0 + sin(yaw0) * x' + cos(yaw0) * y'
yaw_lift = yaw0_lift + yaw'_lift
```

After restoration, `TimedTrajectory.provenance` retains the request,
Observation/generation/world/simulation/controller basis, timestamp, planning
sequence and planning-environment digest, physical and solver model digests,
projection/input/context digests, reference link, carrier-joint IDs, captured
carrier position, world frame, and captured native root. The public
`validate_physical_trajectory_provenance` validates this immutable value's
shape, identities, bases, digests, and native-root pose. It does not prove that
the basis is still current.

For a trajectory with physical provenance, Task calls
`ProjectedMotionAdmissionPort.submit_projected_motion` instead of ordinary
`submit_motion`. That one operation must atomically compare the observation,
generation, world/simulation/model/controller basis and planning-environment
digest with current authority; acquire and retain the frozen carrier hold until
terminal result or cancellation; and submit the motion. The port returns typed
`ProjectedMotionAdmissionError` values for stale or changed basis, unavailable
hold, or revoked authority. Normal preparation rejects a missing port before
solving; the Engine's defensive submission guard reports
`PROJECTED_MOTION_ADMISSION_REQUIRED` if provenance nevertheless reaches it
without the port. It must never replace the provenance with a newer base
observation. The current Scenario intent codec has no atomic gate and returns
`PHYSICAL_PROVENANCE_UNSUPPORTED`.

Positions and all supplied derivatives are transformed consistently. Solver
yaw points are unwrapped sequentially against the preceding lifted point and
are not independently wrapped near `-pi` and `+pi`. When planned goal admission
is added, normal goals must use the shortest signed turn with a deterministic
half-turn tie-break. Complete turns require explicit winding intent; ambiguous
wrapped input fails closed.

The current pure core validates the projected start and returned trajectory; it
does not rewrite Task joint or pose targets. The first slice leaves world-frame
pose goals and the collision world unchanged. A joint goal that targets a
carrier coordinate is rejected. Projecting a moving carrier goal through the
same anchor remains part of the gated `planned` integration.

The executable policy is currently `frozen`: the complete carrier group is
locked or excluded for solving and restored to its captured physical value with
zero derivatives. Every carrier velocity and acceleration must be explicitly
observed at zero or projection returns `CARRIER_NOT_SETTLED`; a missing
derivative is not treated as zero. The atomic admission port, rather than
configuration, acquires and owns the carrier resource at submission. The pure
core can calculate and validate `planned` restoration, but the current Task
integration always rejects it before solving because coordinated base/arm
acquisition, submission, and cancellation are not implemented. Do not encode
base joints into an `arm` command as a workaround.

#### 中文契约

projection path 是与旧 `TaskPlanningSnapshotProvider` 并存的 Task-owned 迁移
路径，避免 Simulator adapter 必须构造第 10.8 节所述的 solver-ready
`ArmPlanningContext`。尚未选择 projection 的 profile 可以继续使用旧 provider；
profile 一旦具有 projection binding，就必须使用精确 raw physical snapshot，绝不
允许回退第 10.8 节。

纯中间层 API 与 UniSolver 明确分离：

```python
compile_projection(
    definition,
    physical_model,
    solver_joint_layout,
    solver_root_to_reference_neutral=None,
)
project_robot_state(
    request_id,
    snapshot,
    robot_instance_id,
    spec,
    capabilities=ProjectionCapabilities(),
    periodic_lifts=(),
)
restore_trajectory(
    spec,
    trajectory,
    context,
    capabilities=ProjectionCapabilities(),
    periodic_turns=(),
)
```

每个 operation 都返回强类型 `Result`。`ProjectionCapabilities` 的所有 flag 默认
均为 `False`；这个底层 value 不属于 `TaskProjectionBinding`，不能由 author 编写为
安全证据。Task 为非 identity projection 从完全匹配的中间层 attestation 推导
prefix preservation，并从必需的 `ProjectedMotionAdmissionPort` 推导 frozen-hold
availability；包括 identity 在内的每个 projected binding 都要求这项 runtime
admission authority。Task 同时在求解前拒绝 `planned`。纯 project/restore 函数也会
拒绝 `planned`，除非直接调用方显式传入由协调控制边界建立的 capability。

如果未来为 wrapped continuous yaw 打开 planned execution，则 `periodic_lifts`
必须包含 joint、state revision 与 controller epoch 全部匹配的 `PeriodicJointLift`，
否则 projection 返回 `PERIODIC_LIFT_REQUIRED`/`PERIODIC_LIFT_MISMATCH`。
`periodic_turns=()` 表示零个完整转圈；solver result 出现不同 winding 时，恢复返回
`IMPLICIT_FULL_TURN`，只有显式 `PeriodicTurnIntent` 才能授权。frozen mode 保持
捕获的 yaw，不需要 lift。
中间层只有在 sampling/timing 与物理 velocity bound 能唯一确定分支时才能产生该
lift；若两次 wrapped sample 之间的运动可能超过半个 period，则必须失败，不能猜测
最近分支。

Simulator 侧提供两类不可变物理事实：

- `PhysicalRobotModel` 锁定 model identity/revision/digest、原生 root link、links
  与标量 joint topology。每个 joint 提供稳定 ID、parent/child link、kind、axis、
  origin、物理 limit、neutral value，以及 bounded/continuous 与
  wrapped/unbounded 发布语义。
- `PhysicalRobotSnapshot` 锁定 Observation ID、reset generation、world/simulation
  revision 与 timestamp。每个 robot state 提供 robot instance/model identity、
  state revision、controller epoch、原生根 world pose、全部可动 joint 观测及按需
  请求的物理 link pose。

它不能提供 virtual root、归一化 carrier coordinate、yaw lift、solver joint order
或 solver-specific model。最少规划语义只有稳定的 `reference_link`；
`carrier_mode` 作为独立的规划与执行 policy 选择。中间层推导从原生根到该 link 的
唯一路径，并与 solver layout 交叉校验。规划定义不会重复 joint name、index、axis、
coordinate order 或 live value，也不允许 robot-name heuristic 或 identity fallback。

普通 solver binding 另行携带预期 `TaskSolverModelDescriptor` 锁：solver model
ID/digest、兼容的 physical-model digest、solver root、joint layout，以及 neutral
root-to-reference transform。已加载 backend 具有最终权威，必须实现
`ArmSolverModelDescriptorProvider`；Task 通过 session 查询其
`ArmSolverModelDescriptor`，并要求预期锁匹配实际 identity、digest、root、layout、
reference link 与 neutral transform。descriptor 缺失或畸形分别返回
`arm_model_descriptor_required` 或 `arm_model_descriptor_invalid`。

物理 native root 与 solver root 可以不同；所选实际
`ArmSolverReferenceLink` 上的 neutral transform 定义二者关系，并传给
`compile_projection`。solver `joint_names` 每一项仍必须使用相同的稳定物理 joint
ID，因为当前不支持 joint-name remapping。仅当实际 descriptor 声明
`multi_robot_isolation=True` 时，一个有状态 solver key 才能服务多个 robot
instance。`planned` carrier binding 仍会被拒绝。

多机器人场景按 robot instance、physical-model token/digest、solver-model digest 与
solver profile 显式选择 compiled spec。不可变 model-level spec 可以 cache，但
`ProjectionContext` 绝不能在 request 或 instance 间共享；有状态 solver session
仍绑定单一 robot/model combination。

纯 compiler 校验物理 topology、model token、axis、neutral value 与
physical/solver layout。对于非 identity binding，中间层必须向
`TaskExecution.create` 显式传入 `TaskProjectionSafetyEvidenceProvider`。request 绑定
profile、robot instance、arm、physical-model SHA、solver model ID/SHA、reference
link、carrier-joint ID 与 compiled projection digest。prepare 只接受完全匹配且
严格满足 `carrier_prefix_preserved=True` 与
`collision_geometry_preserved=True` 的 `TaskProjectionSafetyAttestation`。证据缺失、
provider 返回强类型错误（`not_available`、`invalid_request` 或
`evidence_generation_failed`）、result 畸形、任一字段不匹配或任一 preservation
flag 为 false 都会默认拒绝。identity 跳过静态 attestation，但仍要求
`ProjectedMotionAdmissionPort`。

author 不能在 `TaskProjectionBinding` 中提供静态证明；topology compile 成功或
configuration boolean 都不构成证据。cuRobo 只在
`CuroboConfig.publish_model_descriptor=True` 时暴露实际 descriptor。opt-in
constructor 加载一次 native `RobotConfig`/`CudaRobotModel`，后续 MotionGen/IK/MPC
构造复用同一 native configuration。`model_id` 为
`curobo:<actual-base-link>:<sha-prefix>`；SHA 绑定 resolved config 及 native
kinematic map/transform、limit/cspace/locked state 与 link-sphere fact，root/joint
layout 来自 native model。首版只发布 actual root 及 identity transform，并设置
`multi_robot_isolation=False`；所选 reference link 不等于该 root 时默认拒绝。默认
`False` 保持 lazy 且不暴露 provider。Lula 没有 descriptor provider。

cuRobo bridge 不提供静态 safety evidence 或 runtime admission。产品目前也未接入
evidence/admission 实现，因此 projected 产品路径仍保持关闭。只有提供相应
descriptor、evidence 与 admission 契约的 integration 才能执行 identity/frozen
projection。

固定机器人选择原生根时编译为 identity。当前支持的移动形式是经过校验的 SE(2)
chain：两个平面平移和一个 continuous yaw rotation。设参考 link 为 `L`、solver
root 为 `S`、观测 world pose 为 `T_WL`，solver 在 neutral `qn` 下的 root-to-link
transform 为 `T_SL(qn)`，projection 提供：

```text
T_WS* = T_WL * inverse(T_SL(qn))
```

非 identity spec 要求同一个 `PhysicalRobotState` 中存在选定 reference link 的 world
pose；缺失或重复都返回 `REFERENCE_POSE_MISSING`，绝不能从后续 Geometry response
补入。

carrier start coordinate 变为 `qn`，其他 joint coordinate 保留物理值；goal 与
collision object 保持 world frame。生成的普通 `JointState`、`RobotRootState`、
`CollisionWorld`、goal 和 constraint 构成完整 solver 输入。cuRobo、Lula 与其他
backend 对 projection 完全无感。

projection 与 restoration 构成一次请求级事务。不可变 context 绑定 request/robot/
model/spec identity、Observation/generation/world/controller basis、physical/solver
layout、捕获与 neutral carrier coordinate、virtual root、continuous-yaw branch 和
projected-input digest。恢复会拒绝不匹配的 result 或过期 basis。对于规范的零中性
SE(2)，每个输出点通过群复合恢复：

```text
x = x0 + cos(yaw0) * x' - sin(yaw0) * y'
y = y0 + sin(yaw0) * x' + cos(yaw0) * y'
yaw_lift = yaw0_lift + yaw'_lift
```

恢复完成后，`TimedTrajectory.provenance` 保留 request、Observation/generation/
world/simulation/controller basis、timestamp、planning sequence 与 planning
environment digest、physical/solver model digest、projection/input/context digest
与 reference link、carrier-joint ID、捕获的 carrier position、world frame 及 native
root。公共 `validate_physical_trajectory_provenance` 校验该不可变 value 的 shape、
identity、basis、digest、carrier basis 和 native-root pose，但不证明 basis 仍是
当前值。

trajectory 携带物理 provenance 时，Task 调用
`ProjectedMotionAdmissionPort.submit_projected_motion`，而不是普通
`submit_motion`。该单次 operation 必须原子比较 observation、generation、
world/simulation/model/controller basis 与 planning-environment digest 和当前
authority；获取并持有 frozen carrier hold 直至 terminal result 或 cancel；然后提交
motion。port 对 basis 过期或改变、hold 不可用或 authority 被撤销返回强类型
`ProjectedMotionAdmissionError`。正常 prepare 会在求解前拒绝缺失 port；若
provenance 仍在没有 port 时到达 Engine，防御性 submission guard 会报告
`PROJECTED_MOTION_ADMISSION_REQUIRED`。绝不能用较新的 base observation 替换
provenance。当前 Scenario intent codec 没有原子 gate，会返回
`PHYSICAL_PROVENANCE_UNSUPPORTED`。

position 与所有已提供 derivative 必须一致转换。solver yaw point 逐点相对前一个
lifted point unwrap，不能在 `-pi` 与 `+pi` 附近分别 wrap。未来加入 planned goal
admission 时，普通 goal 必须采用最短有符号转角，并对半圈使用确定性 tie-break；
完整转圈必须显式提供 winding intent，wrapped 输入有歧义时默认拒绝。

当前纯 core 校验 projected start 与返回 trajectory，不会改写 Task joint/pose
target。第一版保持 world-frame pose goal 与 collision world 不变，并拒绝指向
carrier coordinate 的 joint goal。通过同一 anchor 投影移动 carrier goal，仍属于
受 gate 限制的 `planned` 接入工作。

当前可执行 policy 是 `frozen`：完整 carrier group 在求解时被锁定或排除，恢复到
捕获的物理值且 derivative 为零。每个 carrier velocity 与 acceleration 都必须显式
观测为零，否则 projection 返回 `CARRIER_NOT_SETTLED`；缺失 derivative 不会被当成
零。carrier resource 在提交时由原子 admission port 获取并持有，而不是由
configuration 声明。纯 core 可以计算和校验 `planned` 恢复，但当前 Task 集成总会
在求解前拒绝，因为协调的 base/arm 获取、提交与取消尚未实现；不得把 base joint
塞进 `arm` command 作为变通方案。

## 11. Task 聚合根、Engine 状态机与恢复时序

### 11.1 推荐聚合入口

```text
TaskExecution.create(
    task: TaskConfig | AdmittedTask,
    simulator: SimulatorPort,
    solver_configuration: TaskSolverConfiguration,
    *,
    projection_safety_evidence_provider:
        TaskProjectionSafetyEvidenceProvider | None = None,
) -> Result[TaskExecution, TaskExecutionError]
```

`projection_safety_evidence_provider` 是显式 middle-composition 参数，绝不从
`simulator` 自动检测；只有 non-identity projection 需要它。创建顺序固定为：创建
UniSolver session、准备 backend、绑定 Task profile 与 planning snapshot provider、
最后创建私有 Engine。任一步失败都会关闭已创建的
backend。`run()` 结束也总会关闭 session；如果执行结果已经产生但清理失败，
返回 `Err(CLEANUP_FAILED)` 并在 error 中保留该 `TaskExecutionResult`。

arm 求解的 revision 闭环如下：

```mermaid
sequenceDiagram
    participant E as Task Engine
    participant T as Task planner bridge
    participant S as SimulatorPort
    participant U as UniSolverSession
    participant B as Arm backend
    E->>S: read_state()
    S-->>E: SimulatorState(revision=R)
    E->>T: solve(request, state=R)
    T->>S: planning_snapshot(R)
    S-->>T: TaskPlanningSnapshot(source_revision=R, sequence=P)
    T->>U: apply_arm_context(revision=P)
    U->>B: apply context atomically
    T->>U: plan_to_pose / plan_to_joints
    U->>B: typed planning request
    B-->>T: JointTrajectory
    T-->>E: TimedTrajectory
    E->>S: submit_motion(command, state_revision=R)
```

`R` 是 Simulator 的并发控制 revision，`P` 是规划上下文的单调整数 revision；
两者用途不同。Task 只接受 `source_revision == R` 的 snapshot，并要求 snapshot
内所有 arm context 的 revision 等于 `P`。

### 11.2 低层 Engine 构造签名

构造签名：

```text
TaskExecutionEngine(
    task: TaskConfig | AdmittedTask,
    solver: SolverPort | None,
    simulator: SimulatorPort,
    *,
    wait_poll_seconds: float = 0.05,
) -> None
```

`wait_poll_seconds` 必须大于 0。EngineState 为 `idle`、`validating`、`running`、`succeeded`、`failed`、`cancelled`。
当所有 Motion 都省略 `solver_profile` 时可传 `solver=None`；只要任一待执行 Motion
选择了 profile，就必须提供可按 profile 路由的 SolverPort，否则以
`SOLVER_PORT_REQUIRED` 失败且不会提交该 Motion。

低层执行流程：

```mermaid
flowchart TD
    A["read_state + capability preflight"] --> B["next Action"]
    B --> C["create pre-Action snapshot"]
    C --> D["next Motion from fixed recipe order"]
    D --> E["read current SimulatorState"]
    E --> F{"Motion kind"}
    F -->|pose| G["resolve candidate frame"]
    G --> Q{"solver_profile?"}
    F -->|joints/navigation| Q
    Q -->|present| H["route through Task-owned planner<br/>legacy: SolverPort"]
    Q -->|absent| I["direct command; no trajectory"]
    H --> J
    I --> J
    J -->|succeeded| K{"more Motions?"}
    K -->|yes| D
    K -->|no| L["Action succeeded"]
    J -->|failed + retry hint + budget| M["restore same snapshot"]
    M --> D
    J -->|fatal/cancelled| N["Task stops"]
```

重要语义：

- Action 按 Task 数组顺序执行，Motion 按 ActionDefinition 顺序执行。
- 当前 Motion 未成功时，不执行后续 Motion。
- `pose` 的 `NO_SOLUTION` 且 Simulator 未改变时，尝试下一个 candidate，不 restore snapshot。
- 只有 `MotionStatus.FAILED + RetryHint.RETRY + 剩余预算` 才 restart Action。
- Solver、配置、端口异常和取消不会自动 restart Action。
- Retry 的 attempt 从 `1` 开始；Action result 的 `motions` 累积保留所有 attempts 的记录。
- 原始 `TaskConfig` 只有在所有 Pose 都是 inline 时才可直接执行；存在 local/remote Pose 而未 admission 时返回 `TASK_NOT_ADMITTED`。集成代码应统一传 `AdmittedTask`。

## 12. TaskExecutionHost 与取消

推荐聚合路径直接调用 `TaskExecution.cancel()`：它先设置 Task cancellation token，
再调用所持有 session 的 `cancel_active()`。规划 backend 若没有中断能力，Task 会
在同步规划返回后再次检查 token，并保证不提交已经取消的轨迹。`close()` 会请求
取消并等待 session lock 后释放 backend，因此不会与正在进行的 backend 调用并发
销毁资源。

以下 Host API 仅属于低层 Engine 迁移路径：

构造和生命周期：

```python
host = TaskExecutionHost(engine, thread_name="pick-cup-worker")
started = host.start()     # 只能成功一次，返回 Ok(host) 或 Err(HostError)
host.cancel()              # 可在 start 前或执行中调用
completed = host.wait(30.0) # 超时返回 Err(HOST_WAIT_TIMEOUT)，worker 继续运行
```

HostState 为 `created`、`running`、`succeeded`、`failed`、`cancelled`。

取消规则：

- 规划前检查 cancellation token。
- SolverPort 是同步接口，不能中途强制打断；Solver 返回后会再次检查，已取消时不会提交 Motion。
- Motion 已提交时，Engine 调用 `cancel_motion`，并继续 `wait_motion` 直到终态。
- `host.wait()` 的 timeout 只限制调用方等待时间，不等于取消；需要取消时显式调用 `host.cancel()`。

## 13. 结果与 trace

### 13.1 TaskExecutionResult

`ExecutionStatus` 为 `succeeded`、`failed`、`cancelled`。

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `task_name` | string | Task 名称 |
| `status` | ExecutionStatus | Task 终态 |
| `actions` | tuple[ActionExecutionResult, ...] | 已开始过的 Action 结果 |
| `trace` | tuple[TraceEvent, ...] | sequence 从 1 连续递增的确定性事件流 |
| `error_code` | string 或 `None` | Task 失败/取消原因 |
| `message` | string 或 `None` | 人类可读说明 |
| `succeeded` | property bool | 等价于 `status is succeeded` |

`ActionExecutionResult` 包含 `action_name`、`status`、`attempts`、跨 attempt 累积的 `motions`、`error_code`、`message`。

`MotionExecutionRecord` 包含 `action_name`、`motion_name`、`attempt`、`status`、`candidate_name`、`state_revision`、`failure_origin`、`retry_hint`、`error_code`、`message`。

`FailureOrigin` 为 `configuration`、`solver`、`simulator`、`port`、`cancellation`。

### 13.2 TraceEventKind

完整事件集合：

- Task：`task_started`、`task_succeeded`、`task_failed`、`task_cancelled`
- Action：`action_started`、`action_succeeded`、`action_failed`、`action_cancelled`
- Motion：`motion_planning`、`solver_candidate_rejected`、`motion_submitted`、`motion_succeeded`、`motion_failed`、`motion_cancel_requested`、`motion_cancelled`
- Recovery：`snapshot_created`、`snapshot_restored`、`retry_started`

每个 TraceEvent 都有 `sequence`，其余字段按事件填写：`action_name`、`motion_name`、`attempt`、`candidate_name`、`state_revision`、`error_code`、`message`。

JSON-ready 输出：

稳定的结果序列化函数名是 `execution_result_to_dict`。

```python
import json
from ruletask import execution_result_to_dict

payload = execution_result_to_dict(result)
text = json.dumps(payload, ensure_ascii=False)
```

### 13.3 Engine 自有错误码

| error_code | 含义 | 是否自动 retry |
| --- | --- | --- |
| `CONFIGURATION_ERROR` | capability-aware 配置校验失败 | 否 |
| `PORT_ERROR` | Solver/Simulator adapter 调用抛出异常 | 否 |
| `PORT_CONTRACT_ERROR` | adapter 返回违反契约的数据，例如修改 candidate name | 否 |
| `TASK_NOT_ADMITTED` | local/remote Pose 未 admission | 否 |
| `SOLVER_PORT_REQUIRED` | Motion 选择了 profile，但 Engine 未提供 SolverPort | 否 |
| `POSE_BINDING_CANDIDATE_MISSING` | 绑定选择在某 Motion 中缺失 | 否 |
| `SNAPSHOT_CREATE_FAILED` | Action 前 snapshot 创建失败 | 否 |
| `SNAPSHOT_RESTORE_FAILED` | retry restore 失败 | 否 |
| `SNAPSHOT_REQUIRED` | 可 retry 失败却无 snapshot；正常 policy 校验下不应出现 | 否 |
| `CANCELLED` | Task/Motion 被取消 | 否 |

Solver 的非成功 `error_code` 和 Simulator 的 `error_code` 会原样进入 Motion/Action/Task result。业务 adapter 应使用稳定、可观测的非空错误码；只有 Simulator failed result 的 `retry_hint` 决定是否允许 snapshot retry。

## 14. 推荐接入顺序

### 14.1 配置生产模块

1. 固定输出 `format_version: 1` 且放在第一字段。
2. Action `name` 放第一字段；只输出 `name/type/robot/motions/special`。
3. 从第 8 节选择 Action 配方，输出所有固定槽位；未使用的可选槽位写 `null`。
4. Motion body 不写 `name`。
5. 使用米、弧度和 WXYZ 单位四元数。
6. 本地先调用 `loads_task`/`load_task`，再调用 `admit_task`。
7. 把 `ConfigurationError.path/detail` 返回给配置作者。

### 14.2 Solver 模块

1. 实现且只需实现 `solve_joint`、`solve_ee_pose`。
2. 保留 request 中的 state revision 语义，不读取未配套的外部状态。
3. `NO_SOLUTION` 用 status 表示，不抛异常。
4. 返回时间严格递增、joint 集一致的 TimedTrajectory。
5. 对 Navigate 检查 `base_x/base_y/base_yaw`；不支持时返回 `unsupported`。

### 14.3 Simulator/IPC 模块

1. `read_state` 返回原子 state/capability snapshot。
2. `resolve_pose` 使用 request revision 对应的实时 frame，并保留 candidate name。
3. 校验 command revision；执行 trajectory 或 `joints` absolute targets。
4. 在同一 Motion 生命周期末尾执行 attachment，并合并结果。
5. 有限 wait 超时抛 `TimeoutError`，不能伪造 failed result。
6. cancel 后最终提供终态。
7. snapshot/restore 覆盖 attachment 和物理状态，并提供完成屏障。

### 14.4 Task 调用模块

1. 使用 `load_and_admit_task`，不要跳过 admission。
2. 每次执行创建新 Engine/Host。
3. 同步任务直接 `engine.run()`；需要取消/并发管理时使用 Host。
4. 只把 `result.succeeded` 当作成功。
5. 持久化 `execution_result_to_dict(result)` 用于审计和故障定位。

## 15. 常见接入错误

| 现象 | 原因 | 修复 |
| --- | --- | --- |
| `unknown field(s): 'motion_list'` | 使用了旧列表结构 | 改为 `motions: {slot_name: body}` |
| Motion body 报 `name` unknown | 名称被重复写进 body | 删除 body 的 `name`，使用映射 key |
| optional slot missing | 可选固定槽位被省略 | 显式写 `slot: null` |
| `expected ..._002` | 编号 Motion series 有缺号或未三位补零 | 从 `_001` 连续生成 |
| quaternion unit length error | WXYZ 未归一化或顺序误用 XYZW | 在配置生成端归一化并按 WXYZ 输出 |
| relative local path requires base | 对内存 Task 调用 `admit_task` 未给 base | 传 `base_path` 或使用 `load_and_admit_task` |
| complete arm joint set error | move_to_joint_state 少 joint/多 joint | 根据 `SimulatorState.arm_joint_names[(robot, arm)]` 输出完整集合 |
| `TASK_NOT_ADMITTED` | local/remote Pose 直接交给 Engine | 先 admission |
| `PORT_CONTRACT_ERROR` | `resolve_pose` 修改了 candidate name | 返回同名 PoseEntry |
| Engine 一直等待 | `wait_motion` 没在 timeout 时抛 `TimeoutError`，或 cancel 后无终态 | 修复 Simulator adapter wait/cancel 合约 |
| 失败没有 retry | 失败来自 Solver/port，或 Simulator hint 为 do_not_retry | 仅对可恢复 Simulator failed 设置 `retry` |

## 16. 接入验收

仓库中以下测试可作为 adapter 和配置生成器的参考：

- [`../../tests/config/test_document.py`](../../tests/config/test_document.py)：根级/Action strict schema
- [`../../tests/motions/test_models_and_codec.py`](../../tests/motions/test_models_and_codec.py)：三种 Motion、Pose、solver profile、removed fields
- [`../../tests/actions/test_definitions.py`](../../tests/actions/test_definitions.py)：21 个命名槽位配方
- [`../../tests/ports/test_contracts.py`](../../tests/ports/test_contracts.py)：端口 DTO 合约
- [`../../tests/runtime/test_engine_and_host.py`](../../tests/runtime/test_engine_and_host.py)：执行、candidate fallback、取消
- [`../../tests/recovery/test_retry_snapshot.py`](../../tests/recovery/test_retry_snapshot.py)：snapshot/retry 时序
- [`../../tests/config/test_admission.py`](../../tests/config/test_admission.py)：local/remote、动态 frame、binding
- [`../../tests/examples/test_pick_example.py`](../../tests/examples/test_pick_example.py)：完整 Pick 执行 trace

本仓库验证命令：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
python -m mypy
python -m compileall -q scenario ruletask
python -m build --sdist --wheel
```

一个接入可视为完成，当配置能通过 load/admission、Solver/Simulator 返回的 DTO 构造不触发校验错误、完整示例能成功执行，并且 retry、cancel、snapshot restore、candidate fallback 四条故障路径都有集成测试。
