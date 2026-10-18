# FastSim Plugins

[English](README.md) | [简体中文](README.zh-CN.md)

FastSim Plugins 是 FastSim 官方运行时插件及其版本化扩展接口的源码工作区。
`packages/` 下每个目录都是独立的 Python 发行包。仓库根目录用于开发和发布管理，
应用只需安装实际使用的发行包。

## 在上游任务 YAML 中启用 Mission 动作评测

模型动作评测由 `fastsim-plugin-mission` 提供。模型通过 `plugins.model` 控制机器人，
评测器通过只读 `plugins.mission_evaluation` 读取仿真物理状态，依据任务 YAML 中的
Action 图判定动作是否完成并记录分数。评测器不发送控制命令，也不执行参考任务。

本教程使用 FastSim Core `0.1.0a45`、Mission `0.1.24` 和 Model Host `0.2.11`
对应的配置契约。模型推理服务和仿真可以在不同进程或不同机器运行；
评测插件部署在仿真端，不需要在模型服务中添加评分代码。

## 模型动作评测接入教程

### 1. 准备任务和运行环境

需要准备：

- 可加载的场景、机器人、物体和相机资源，以及能够解析这些资源的项目配置。
- 任务 YAML：包含 `scenario.scene` 和完整 `scenario.behavior.task`。
  任务图必须使用 `mission-blueprint/3`，保留 Action 类型、机器人、操作对象、目标和依赖。
- 已接通的模型服务，以及与其请求/响应协议匹配的 Model Adapter 和 Transport。
- 仿真后端提供的公开 `scene.query` 物理状态，供评测器读取位姿、关节及附件关系。

在已安装匹配版本 Core 和后端的环境中，从仓库安装评测包：

```bash
python -m pip install ./packages/fastsim-plugin-mission
```

模型插件及依赖的安装方法见本文的[安装 Model 或 Teleop](#安装-model-或-teleop)。
Adapter、Transport 及资源索引须与所用机器人和模型匹配。
只包含场景、没有任务 Action 图的 YAML，不能直接进行逐动作评测；
需要先按 [Blueprint 作者契约](packages/fastsim-plugin-mission/docs/design/blueprint.zh-CN.md)
定义任务及可观察目标。

如果数据集同时提供 `run.yaml`、`replay.yaml` 和 `episode.fsr`：
使用 `run.yaml` 作为新模型评测的起点，复制为 `run-model-evaluation.yaml` 后修改。
`replay.yaml` 和 `episode.fsr` 用于回放已有轨迹，回放结果不代表新模型的表现。

### 2. 配置模型控制，移除参考任务执行

先检查原 YAML 的控制源。若启用了执行任务的 `plugins.mission`，
移除此实例，并从控制优先级中移除 `mission`。启用 `plugins.model`，
让模型提交控制；`plugins.record` 可以保留，用于记录本轮运行。
不要将 `action_evaluation` 配置到控制型 `plugins.mission` 下。

模型接入至少需要核对以下内容：

| 模型配置 | 要求 |
| --- | --- |
| `plugins.model.bindings` | 绑定当前场景中的机器人 |
| `plugins.model.config.policy` | 选择与模型协议匹配的 Adapter，并配置所需观测及动作语义 |
| `plugins.model.config.transport` | 配置 Transport、可达的模型服务地址及连接参数 |
| `plugins.model.config.observations` | 选择模型所需的相机、关节等观测通道 |
| `plugins.model.config.policy.config` | 按所选 Adapter 的契约配置动作映射；SDK Adapter 使用其中的 `targets` 绑定控制轨道 |
| `plugins.model.config.scheduling` | 配置推理、观测和执行超时，以及串行或滚动时域调度 |
| `plugins.model.session` | 按推理延迟配置观测新鲜度、心跳和控制租约 |
| `runtime.sensor_hz` | 为所选观测配置与推理周期匹配的采样频率 |
| `control.precedence` | 只由模型控制时设置为 `[model]` |

模型在另一台机器时，服务地址应填写从仿真机器可达的地址。
模型输出的关节顺序、单位、坐标系、绝对值/增量语义和动作时间必须与 Adapter 匹配。
评测字段不会自动完成模型协议转换。G2 SDK Adapter 的通道与动作协议见
[Adapter 说明](packages/fastsim-plugin-model/docs/g2-sdk-adapter.md)；其他机器人应使用匹配的 Adapter。

### 在推理期间冻结物理仿真

串行模型评测可将观测、推理与动作执行对齐到同一物理时钟。将以下字段合并到
已经配置的模型实例中；保留 Adapter、Transport、bindings、session 和控制目标：

```yaml
plugins:
  model:
    use: plugin://fastsim/model@0.2.11
    config:
      scheduling:
        mode: sequential
        pause_simulation_during_inference: true
```

需要 FastSim Core `>=0.1.0a45,<0.2` 提供公开 `physics.hold@1` 服务。
Core 配套源码变更及安装说明见
[Core 集成说明](integrations/core-physics-hold/README.md)。使用 G2 SDK 时选择
`model-adapter://fastsim/g2-sdk@0.1.1`，与 Model Host `0.2.11` 的运行时描述匹配。
其他 Adapter 按其自身版本契约选择。

执行顺序为：等待完整观测 → 在物理 tick 边界冻结 → 获取该边界的观测 →
编码与远程推理 → 校验、解码与 IK → 控制准入 → 执行该动作段 →
在动作段终止 tick 再次冻结。冻结期间后端不调用下一次物理 `step`，
机器人、动态物体、重力和接触都不推进。网络、控制准入、只读评测及停止仍能处理。
动作段之间没有为等待下一次推理而插入的空闲物理 tick。

必须将**所有模型所选观测通道**的 `runtime.sensor_hz` 配为
`runtime.physics_hz`：例如物理频率为 60 Hz，模型使用的关节和相机通道也配置为
60 Hz。沿用项目已经可校验的 `sensor_hz` 通道映射，修改对应频率；不要增加
不存在的通道。否则某段终止 tick 可能没有新鲜图像，Host 会明确报错，不能通过
继续推进物理来偷偷补齐本轮观测。场景加载和首次观测就绪前允许必要的初始化 tick。

该字段默认 `false`，关闭时沿用原调度行为。开启仅支持 `mode: sequential`；
与 `receding_horizon` 同用会在配置阶段拒绝。滚动时域继续执行旧段与整段冻结的
时间语义不同，应先完成当前段再开启下一轮串行推理。正常冻结不改变 Run 的
生命周期状态；状态显示 `running` 时物理也可能处于 hold 中，应检查实际 tick。

网络和推理超时、连接、心跳与控制租约使用墙钟；动作时间、观测年龄和物理任务判定
使用仿真时钟。相同配置比较模型时需固定物理频率、动作时长和评测阈值，并按实际
推理/IK 耗时设置墙钟预算。CLI `--duration` 也是墙钟，长推理会减少该窗口内执行的
物理 tick，不能将相同墙钟时长解释为相同仿真任务预算。

推理失败、超时、无效响应、取消或动作段非成功终止时，Host 取消自己的控制，
撤销 hold 并让当前 Run 保持暂停，避免旧动作继续推进。停止和关闭仍能结束运行。
重置会切换 generation 并清除旧 hold；旧响应被丢弃，旧 hold 不能暂停或恢复新
generation。人工暂停和其他持有者的 hold 不会被模型恢复执行的请求覆盖。
若设置有限 `max_requests`，最后一段完成后保持冻结直到停止；未设置时继续下一轮。

原有 `plugins.mission_evaluation` 和 `scenario.evaluation` 配置仍需保留。
冻结字段不启用评分，也不替代任务图。评测器可继续墙钟轮询，但重复的冻结物理
状态不会成为新的物理进展；同一仿真状态的 Action 判定不因网络推理时间变长而变化。

启用 `plugins.record` 并允许记录插件事件后，可以检查
`model.inference_freeze.begin/admitted/execute/terminal/failed`：

- `begin` 记录 Run、generation、请求 ID、物理 tick、仿真时间及通道采样时间。
- `admitted` 记录 chunk ID、观测 ID、墙钟等待、`tick_delta` 和
  `sim_time_delta_s`；冻结的两个增量必须均为 0。
- `terminal.physics_tick` 必须等于同事件的 `finished_tick`；下一轮 `begin`
  必须等于上一段终止 tick。`applied_frames` 证明动作被应用。
- 最终仍检查同 Run 的 `action-evaluation.json`；成功推理或冻结并不表示任务完成。

### 3. 合入评测字段

将以下配置**合并到现有完整任务 YAML**。这是评测接入片段，不是独立可运行的场景。
保留已有 `plugins.model`、`scenario.scene` 和完整 `scenario.behavior.task`；
同名映射合并，不要在文件中重复定义 `plugins`、`scenario` 或 `control` 顶层键。
示例机器人别名为 `g2`，使用其他别名时同步修改。

```yaml
control:
  default_robot: g2
  precedence: [model]
plugins:
  # 保留已配置的 model，以及需要的 record 等插件。
  mission_evaluation:
    use: plugin://fastsim/mission-evaluation@0.1.24
    bindings:
      g2: g2
    config:
      blueprint:
        control_enabled: false
        artifact_directory: /absolute/persistent/path/evaluation-runs
      action_evaluation:
        poll_s: 0.02
        navigation_tolerance_m: 0.15
        position_tolerance_m: 0.05
        angle_tolerance_rad: 0.2
        joint_tolerance: 0.005
        button_threshold_m: 0.0002
        button_rebound_m: 0.00005
scenario:
  # 保留完整 scene 和 behavior.task。
  evaluation:
    schema: mission-evaluation/2
    metrics: {}
```

| 字段 | 是否必需 | 作用 |
| --- | --- | --- |
| `scenario.behavior.task` | 必需 | 提供原始 Action 图和各动作目标 |
| `scenario.evaluation.schema` | 必需，值为 `mission-evaluation/2` | 创建评测程序入口 |
| `scenario.evaluation.metrics` | 必需，可为 `{}` | 声明额外指标；空表仍可进行 Action 图评测 |
| `plugins.mission_evaluation.use` | 必需 | 选择只读 Mission 评测组件 |
| `config.action_evaluation` | 必需配置对象 | 启用逐 Action 状态评测；可以使用 `{}` 采用默认设置 |
| `config.blueprint.control_enabled` | 显式设为 `false` | 表明此实例不执行任务控制 |
| `config.blueprint.artifact_directory` | 建议设置 | 每轮结果写入该目录的 `<run_id>/` 子目录；未指定时使用临时目录 |
| `bindings` | 可选 | 默认按场景别名绑定机器人；显式绑定须对应场景实体 |

表中的 `config` 字段均位于 `plugins.mission_evaluation.config` 下。
`artifact_directory` 使用持久化绝对路径，并在项目配置的 `trusted_roots` 中允许该路径。
若已有 `scenario.evaluation.metrics`，保留并合并，避免覆盖已有指标。
无需为每个物体添加独立评测绑定表：评测器解析 Action 已有的对象和目标引用。

示例展示默认判定阈值。`poll_s` 是评测循环的墙钟轮询间隔（允许 `0.005..1` 秒），
`navigation_tolerance_m` 是底盘 XY 距离容差，`position_tolerance_m` 是位姿位置容差，
`angle_tolerance_rad` 是角度容差，`joint_tolerance` 按关节物理单位比较。
按钮阈值分别表示按入位移和回弹位移。
更改阈值会更改判定规则，比较模型时应固定同一套配置。
完整配置与动作评分规则见 [Mission 动作评测说明](packages/fastsim-plugin-mission/docs/action-evaluation.zh-CN.md)。

### 4. 校验配置并启动

先解析完整任务和资源，检查插件、机器人绑定及项目路径：

```bash
fastsim config validate /path/to/run-model-evaluation.yaml \
  --project /path/to/project.yaml --offline
```

`--offline` 要求资源已经可在本机解析；需要下载远端资源时，先完成资源准备，
或根据项目的网络访问配置使用在线解析。
离线配置校验不证明模型服务已连接或动作已被应用。

启动独立模型推理服务并确认就绪，然后启动仿真端：

```bash
fastsim run /path/to/run-model-evaluation.yaml \
  --project /path/to/project.yaml --offline \
  --duration 120 --timeout 180 --output-root /path/to/recordings
```

路径替换为部署环境的实际配置和输出目录。`--duration` 是墙钟运行秒数，
`--timeout` 是生命周期操作超时秒数，均不是任务的仿真时间；按任务需要设置。
限时退出可能使任务尚未完成。需要查看仿真窗口时，为运行命令增加
`--launch-profile visible`，并确保后端和运行环境支持显示。
如需先启动仿真再连接模型，应明确配置当前 Model Host 支持的等待/重连行为，
否则建议先让模型服务就绪。

运行后检查三项：模型收到所选观测并返回动作、Model Host 的控制被实际应用、
Mission 生成同一次运行的评测报告。仿真进程正常退出本身不代表任务成功。

### 5. 读取报告和复算

每次运行的结果位于 `<artifact_directory>/<run_id>/`：

| 文件 | 内容 |
| --- | --- |
| `action-evaluation.json` | 节点状态、分数、目标绑定、物理证据、覆盖率和总分 |
| `action-evaluation-report.md` | 可阅读的结果摘要 |
| `action-evaluation-live.json` | 运行中的评测进展，在进展变化时更新 |
| `action-state-snapshots.jsonl` | 在线读取的物理状态快照 |
| `action-scene-catalog.json` | 同轮场景实体、关节和链接信息 |

先看节点 `status`、`score` 和 `evidence`，再看覆盖率与总分。
`completed` 表示该节点满足物理判定条件；`blocked` 表示依赖尚未满足；
`interrupted` 表示运行结束时该节点尚未完成；缺少判定证据时为 `unknown/UNKNOWN`。
未评完整或中断的任务，总分可能为 `null`。`observed_average` 只表示已评分部分的均分，
不能作为完整任务成绩，也不能将未评节点一律改成 0。

保存实际运行 YAML 和同轮产物，可使用相同规则离线复算：

```bash
python -m fastsim_plugin_mission.evaluation.offline_actions \
  /path/to/evaluation-runs/<run-id> \
  --format snapshots --yaml /path/to/run-model-evaluation.yaml \
  --output /path/to/offline-evaluation.json
```

评分采用公开物理状态，不采用模型命令、规划成功、控制器完成或视频画面作为成功证据。
正式评测保留测试集规定的初始位置、目标和物体布局，不启用 `physical_grasp_assist`。
如单独修改初始状态进行评测器对照，应与模型成绩分开报告。

### 6. 常见问题

| 现象 | 检查项 |
| --- | --- |
| 没有 `action-evaluation.json` | 是否启用了 `mission_evaluation` 和 `config.action_evaluation`；是否有 `scenario.evaluation`；插件是否正常准备/结束；输出目录是否可写 |
| 模型连接成功但机器人不动 | Model Host 观测是否齐全且新鲜；Adapter/Transport 是否匹配；控制目标、动作单位和控制优先级是否正确；控制是否被拒绝 |
| 任务由参考规划器执行 | 是否仍保留控制型 `plugins.mission` 或 `[mission]` 控制优先级 |
| 只有场景可加载，评测准备失败 | 是否保留完整 `mission-blueprint/3` Action 图及正确的实体引用 |
| 状态为 UNKNOWN 或总分为 null | 查看具体节点原因、物理证据及覆盖率；确认后端支持所需状态，运行窗口足够长 |
| 视频有动作但评分不符合预期 | 按 Action 的 `type`、目标和 `evidence` 核对规则；节点名称不定义动作语义，闭爪不等于已抓住物体 |

`action_evaluation` 与 `stage_recognition` 不能在同一评测实例中并用。
不支持的任务控制节点、嵌套子图或 checkpoint 恢复等边界见
[完整评测说明](packages/fastsim-plugin-mission/docs/action-evaluation.zh-CN.md)。

## 设计边界

FastSim 负责配置编译、Execution Plan Lock、仿真与插件生命周期、观测访问、控制权限、
控制源仲裁和后端无关命令执行。控制源插件可以解释模型、设备或任务的私有语义，但
不能绕过 FastSim 控制链路：

```text
模型服务 / 遥操作设备 / Rule-based Planner
                         |
                         v
             不含执行权限的 ControlIntentBatch
                         |
                         v
        Host + FastSim Control Producer Kit 0.2.8
                         |
                         v
               标准 FastSim ControlChunk
                         |
                         v
       ControlChunkExecutor -> UniRoboSim 后端
```

模型 Adapter、模型 Transport、设备 Driver 和遥操作 Mapping 均可独立安装。它们不会
获得 FastSim 控制 Session、generation token、仿真器 native handle 或
`ControlChunk` 构造器。只有选中的 Host 能把已校验 intent 转换为标准控制，并通过
受限 FastSim Session 提交。

## 包清单

| 发行包 | 版本 | 用途 |
| --- | ---: | --- |
| `fastsim-control-producer-kit` | `0.2.8` | 生命周期、generation fence、心跳、有限执行所有权、`ControlChunk` 构造和滚动时域替换 |
| `fastsim-control-source-spi` | `0.1.0` | 轻依赖的观测、intent 和推理信封契约 |
| `fastsim-model-adapter-spi` | `0.1.0` | 语义 Adapter 契约：观测/请求编码和响应/intent 解码 |
| `fastsim-model-transport-spi` | `0.1.0` | 本地或远端模型 Transport 契约 |
| `fastsim-model-reference-remote` | `0.1.9` | 确定性参考 Adapter、TCP Transport、配置 preset 和独立假远端模型服务 |
| `fastsim-plugin-model` | `0.2.11` | 支持串行与滚动时域调度的 Model Host |
| `fastsim-teleop-driver-spi` | `0.1.0` | 不可变设备帧和 Driver 契约 |
| `fastsim-teleop-mapping-spi` | `0.1.0` | 设备帧到控制 intent 的 Mapping 契约 |
| `fastsim-teleop-virtual-reference` | `0.1.8` | 可安装虚拟 Driver、Mapping 和确定性安全序列 preset |
| `fastsim-teleop-capture-glove` | `0.1.0` | 只读 POSIX 串口手套 Driver 与显式 28→29 关节 Mapping；需要实物标定 |
| `fastsim-plugin-teleop` | `0.2.8` | 带 deadman、watchdog、断连、重连、中位和序列回退门禁的 Teleop Host |
| `fastsim-control-source-conformance` | `0.1.8` | 面向当前 Core 契约的安装态一致性工具 |
| `fastsim-plugin-mission` | `0.1.24` | 有序 Mission 执行、带 profile 的导航/手臂运动、attachment tail 与 Core 声明的纯视觉粒子打水 effect |
| `fastsim-recording-format` | `0.3.3` | 结构完整性、类型化媒体读取与 checkpoint 分支投影的后端无关 `.fsr` 容器 |
| `fastsim-plugin-record` | `0.3.13` | 有序数值、相机、液体、生命周期和 checkpoint 事件采集及异步 `.fsr` 持久化 |
| `fastsim-plugin-replay` | `0.2.17` | 无 SDK 数据读取，以及 checkpoint 重试后的连续最终分支回放 |
| `fastsim-plugin-server` | `0.8.4` | 异步 HTTP、WebSocket、可选 WebRTC、公开 Kinematics、柔性体状态与可视化接口 |
| `fastsim-plugin-interactive-debug` | `0.1.3` | 按需启用的 Watch、断点、实体检查、生命周期控制和场景相机截图 |
| `fastsim-plugin-visualizer` | `0.1.0` | 仿真器原生叠加、规划几何检查、实时指标与任务事件可视化 |
| `fastsim-plugin-mcp` | `0.2.3` | 可选 MCP stdio 网关，提供配置、启动、调试包、IK、可视化、截图与控制 |
| `fastsim-plugin-tui` | `0.1.2` | 独立响应式终端工作台，覆盖 Server 生命周期、场景、相机、控制、插件、日志、操作与性能指标 |
| `fastsim-kinematics-solver-spi` | `0.1.0` | 后端无关 FK/IK Provider 契约、取消、失败语义与能力发现 |
| `fastsim-kinematics-solver-portable` | `0.1.0` | 确定性 URDF 串联链 FK 与局部阻尼最小二乘 IK |

运行时插件通过 `fastsim.components` 发布静态组件索引，通过 `fastsim.plugins` 发布
运行时工厂。Adapter、Transport、Driver 和 Mapping 使用各自的 SPI entry-point
group。接入新实现无需修改 FastSim 源码或中心注册表。

## 兼容版本

| 版本线 | Python | FastSim Core | Producer Kit |
| --- | --- | --- | --- |
| Model Host `0.2.9` 与 Teleop Host `0.2.8` | `>=3.11,<3.13` | `>=0.1.0a15,<0.2` | `>=0.2.7,<0.3` |
| Record `0.3.11` 与托管 Replay `0.2.17` | `>=3.11,<3.13` | Record `>=0.1.0a23`；Replay `>=0.1.0a21` | 不需要 |
| Mission `0.1.17` | `>=3.11,<3.13` | `>=0.1.0a27,<0.2` | `>=0.2.8,<0.3` |
| 安装态一致性检查 `0.1.8` | `>=3.11,<3.13` | `>=0.1.0a15,<0.2` | 不需要 |
| Server `0.8.4` | `>=3.11,<3.13` | `>=0.1.0a19,<0.2` | 可选 `kinematics` Extra |
| Interactive Debug `0.1.3` | `>=3.11,<3.13` | `>=0.1.0a15,<0.2` | 不需要 |
| Visualizer `0.1.0` | `>=3.11,<3.13` | `>=0.1.0a19,<0.2` | 不需要 |
| MCP Gateway `0.2.3` | `>=3.11,<3.13` | 可选 Kinematics Extra 对接 Server `>=0.8.3,<0.9` | 不需要 |
| TUI Workstation `0.1.2` | `>=3.11,<3.13` | Server `0.8.x` 公开 HTTP/WebSocket 契约 | 不需要 |
| Kinematics SPI / Portable `0.1.0` | `>=3.11,<3.13` | 不需要 | 不需要 |

兼容范围不会跨越下一个破坏性次版本。多数版本线仍以 FastSim Core `0.1.0a20` 验证；
Record/Replay 至少要求 `0.1.0a21`，Mission 至少要求 `0.1.0a27`。Mission 使用公共 planning geometry batch、sealed planning submission 与
`scene.command` grant 契约。MCP 与 TUI 是
轻量 Server 客户端，Kinematics 两个包不导入 FastSim Core 或仿真器 SDK。Record 使用
Core 分配的采集顺序和终止围栏，保证相机与数值流的确定性。

## 安装 Model 或 Teleop

实物采集手套协议与标定后的实时显示配置见
[Capture Glove 遥操](packages/fastsim-teleop-capture-glove/README.zh-CN.md)。其串口与
控制链路已通过 PTY、Core 公共执行器和原生 Isaac Lab 烟测；实物标定及实时性能仍需
实机验收。

当前文档采用源码安装，不代表已经发布到 Python 包索引。先创建 Python 3.11 或
3.12 环境，并安装匹配的 Core wheel：

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install /path/to/fastsim-0.1.0a20-py3-none-any.whl

git clone https://github.com/FastSim-Benchmark/FastSim-Plugins.git
cd FastSim-Plugins
```

安装 Model Host 和确定性远端参考实现：

```bash
python -m pip install \
  ./packages/fastsim-control-source-spi \
  ./packages/fastsim-model-transport-spi \
  ./packages/fastsim-model-adapter-spi \
  ./packages/fastsim-control-producer-kit \
  ./packages/fastsim-model-reference-remote \
  ./packages/fastsim-plugin-model
```

安装 Teleop Host 和虚拟参考输入：

```bash
python -m pip install \
  ./packages/fastsim-control-source-spi \
  ./packages/fastsim-teleop-driver-spi \
  ./packages/fastsim-teleop-mapping-spi \
  ./packages/fastsim-control-producer-kit \
  ./packages/fastsim-teleop-virtual-reference \
  ./packages/fastsim-plugin-teleop
```

在当前 Core 版本线安装 Interactive Debug：

```bash
python -m pip install ./packages/fastsim-plugin-interactive-debug
```

托管插件默认禁用，不注册逐 tick 钩子。应用持有者可以通过
`InteractiveDebugSession` 暂停、恢复、单步、带确认地重置/停止、设置条件断点、
检查实体，并读取已配置场景相机的 RGB 图像。

将 MCP 网关安装并注册到独立的轻量环境：

```bash
./packages/fastsim-plugin-mcp/install.sh
```

安装器优先使用独立的系统 Python 3.11/3.12；若没有，则由 Conda 创建 MCP 专用环境。
它不会复用 Isaac 环境，并在可用时自动注册 Codex。以后正常执行
`fastsim-server run.yaml`；只有连接异常时才需要运行 `fastsim-mcp doctor`。

在任意能够访问 FastSim Server 的轻量 Python 3.11 或 3.12 环境中安装独立终端
工作台：

```bash
python -m pip install ./packages/fastsim-plugin-tui
fastsim-tui --url http://127.0.0.1:8000 --connect
```

TUI 是独立 Server 客户端，不导入 FastSim Core 或仿真器 SDK。未启动时不会给仿真
增加 callback、轮询、序列化或逐 tick 开销。

编译 Run 前确认当前安装：

```bash
fastsim --version
fastsim doctor --json
```

根据所用插件选择满足其兼容范围与公开契约的 Core 版本；上述模型动作评测教程采用 Core `0.1.0a45`。
`doctor` 只用于安装诊断，不能证明某仿真器、物理设备或真实学习模型已经通过验收。

需要与仿真器无关的 URDF FK 或局部 IK 时，安装 Portable Kinematics Provider：

```bash
python -m pip install \
  ./packages/fastsim-kinematics-solver-spi \
  ./packages/fastsim-kinematics-solver-portable
```

Portable Provider 是确定性的局部阻尼最小二乘解算器，不做碰撞检查或全局多初值搜索。
不支持的请求会明确返回，不会静默退化为更弱的求解。

## 使用 preset 快速开始

推荐配置方式是选择可安装 preset。preset 提供参考 Adapter/Transport、观测选择、
关节映射、调度和可锁定默认值；用户只填写与本次应用有关的参数：

```yaml
schema: fastsim/2
name: plugin-readme-quickstart
backend: pybullet

scenario:
  scene:
    robots:
      robot:
        use: robot://example/readme-arm

control:
  precedence: [policy]

plugins:
  policy:
    use: plugin://fastsim/model
    config:
      preset: model-preset://fastsim/reference-droid
      params:
        endpoint: tcp://127.0.0.1:9000
```

仓库中对应文件为：

- [`examples/quickstart/run.yaml`](examples/quickstart/run.yaml)
- [`examples/quickstart/robot-index.yaml`](examples/quickstart/robot-index.yaml)
- [`examples/quickstart/source-project.yaml`](examples/quickstart/source-project.yaml)

示例机器人只有元数据。该示例用于配置、发现和 Lock 冒烟验证，不是物理仿真资产。
真实 Run 还需要后端可加载资产及对应 UniRoboSim Provider。

运行 Model 参考链路前，在独立进程启动假远端模型服务：

```bash
fastsim-reference-model-service --host 127.0.0.1 --port 9000
```

该服务接收推理信封并返回确定性的 40 帧响应。它不导入 FastSim Core，也不能提交
控制。Host 在前一段轨迹恰好应用 20 帧后请求下一段，并让 Core 替换活动时域。
这个 fixture 验证集成契约，不代表真实学习模型。

对应的最简 Teleop 配置为：

```yaml
plugins:
  operator:
    use: plugin://fastsim/teleop
    config:
      preset: teleop-preset://fastsim/reference-droid
```

该 preset 提供确定性的假设备输入序列，用于安全门禁和 DROID 控制链路验证；它不
代表物理遥操作设备已经通过验收。

高级用户可以展开或 materialize preset，再替换为其他已安装 Adapter、Transport、
Driver 或 Mapping。FastSim 会锁定精确实现及其校验后的私有 `config`。

## FastSim CLI 工作流

FastSim Core `0.1.0a20` 提供四组顶层命令：

```text
fastsim doctor
fastsim config ...
fastsim plugins ...
fastsim run ...
```

不存在 `fastsim config compile`。`config validate` 编译并校验 Run，
`config expand` 输出规范有效配置。

### 校验和查看配置

已安装 Model 及其参考发行包时：

```bash
fastsim config validate examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json

fastsim config expand examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json
```

直接从源码仓库做确定性检查时，关闭已安装发现并显式提供三个索引：

```bash
fastsim config validate examples/quickstart/run.yaml \
  --project examples/quickstart/source-project.yaml \
  --registry examples/quickstart/robot-index.yaml \
  --registry packages/fastsim-plugin-model/src/fastsim_plugin_model/catalog/index.yaml \
  --registry packages/fastsim-model-reference-remote/src/fastsim_model_reference_remote/catalog/index.yaml \
  --offline --json
```

其他配置检查和转换命令：

```bash
fastsim config explain examples/quickstart/run.yaml plugins.policy.config.scheduling \
  --registry examples/quickstart/robot-index.yaml --offline --json
fastsim config diff before.yaml after.yaml --registry registry-index.yaml --offline --json
fastsim config materialize examples/quickstart/run.yaml --output materialized.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json
fastsim config convert examples/quickstart/run.yaml --to json --output run.json
```

`materialize` 把 preset 简写转换为可编辑的 `use` 与 `config` 块，不会丢失组件身份；
编译时仍会解析并锁定所选实现。

### 检查已安装插件选择

```bash
fastsim plugins list examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json
fastsim plugins inspect examples/quickstart/run.yaml policy \
  --registry examples/quickstart/robot-index.yaml --offline --json
fastsim plugins diagnose examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json
```

`list` 和 `inspect` 读取编译元数据，不导入未选择的运行时代码。`diagnose` 只加载
本次选择的工厂，并校验发行包、版本、entry point、API、Manifest 与 capability
来源。

### 生成并校验 Lock

```bash
fastsim config lock examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml \
  --output run.lock.yaml --offline --json
fastsim config verify-lock run.lock.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json
```

嵌套 Adapter/Transport 和 Driver/Mapping 使用以下字段记录精确实现：

```yaml
schema: fastsim-config-component-lock/1
identity: model-adapter://fastsim/reference-joint
version: 0.1.8
variant: "*"
manifest_sha256: <64 位小写十六进制>
api_version: fastsim-model-adapter/1
capability_digest: sha256:<64 位小写十六进制>
distribution: fastsim-model-reference-remote
distribution_version: 0.1.8
entry_point_group: fastsim.model_adapters
entry_point_name: model-adapter://fastsim/reference-joint
entry_point_value: fastsim_model_reference_remote.adapter:adapter_factory
config:
  binding_role: robot
  resource_group: arm
  controller_id: joint.passthrough@1
  command_space_id: joint.position@1
  horizon_frames: 40
  frame_dt_s: 0.016666666666666666
  joint_indices: [0, 1, 2, 3, 4, 5, 6]
```

Lock 是生成产物。配置作者应使用 preset 或可编辑 `use` 形式，不应手工复制摘要值和
安装来源字段。

### 运行物理应用

```bash
fastsim run path/to/physical-run.yaml \
  --lock path/to/physical-run.lock.yaml \
  --duration 10 --timeout 30 --offline --json
```

`fastsim run` 校验 Lock，只加载选中的工厂，构造应用、启动仿真并执行有界清理。
只有编译未锁定 Run 时才能覆盖 backend。

## 插件配置契约

普通插件实例包含五个 authoring 配置块：

| 配置块 | 含义 |
| --- | --- |
| `use` | 选择 Host 组件 |
| `bindings` | 把插件局部角色映射到 Scenario 实体别名 |
| `access` | 可选地收窄服务、观测通道和控制组 |
| `session` | 可选地覆盖 FastSim 管理的新鲜度、心跳和租约策略 |
| `config` | 保存插件私有选项或配置 preset |

省略 `bindings` 时，Model 与 Teleop Manifest 会发现符合条件的机器人和铰接物体
别名。省略 `access` 等价于在 Manifest 契约和选中 bindings 范围内授予
`access: all`。显式限制用于部署隔离，不是日常样板。多个活动控制源必须在
`control.precedence` 中给出完整顺序。

## 仓库结构与开发

```text
FastSim-Plugins/
├── packages/                     独立发布的官方包
├── templates/minimal-control-plugin/
├── examples/quickstart/          基于 preset 的编译与 Lock 示例
├── docs/                         中英文贡献指南
├── tests/                        仓库契约测试
├── tools/test_non_mission.py     隔离运行非 Mission 包测试
└── acceptance/                   隔离构建、安装与一致性门禁
```

针对匹配的 Core 版本线，以 editable 模式安装开发包：

```bash
python -m pip install -e packages/fastsim-control-producer-kit
python -m pip install -e packages/fastsim-plugin-model
python -m pip install -e packages/fastsim-plugin-teleop
python tools/test_non_mission.py
python -m ruff check .
python -m ruff format --check .
```

`python tools/test_non_mission.py` 会自动发现除外部维护的 Mission 之外的每个包，进入各自目录并在
独立子进程中执行该包自己的 pytest 配置。这样同名 fixture 不会互相污染，缺少依赖会作为对应包的
明确失败显示，最后还会给出统一汇总。运行器不会安装依赖，也不会访问网络；请先准备好当前开发环境。

常用的定向命令：

```bash
python tools/test_non_mission.py --list
python tools/test_non_mission.py --package fastsim-plugin-server
python tools/test_non_mission.py --package 'fastsim-plugin-*' -- -k camera
```

根目录的 `python -m pytest` 现在只表示运行 `tests/` 中的仓库级契约测试，不再表示聚合所有包。
根契约测试要求当前环境安装匹配的 FastSim Core，并可能检查外部维护包的仓库元数据。完整运行受支持的
非 Mission 包时，请使用上面的隔离运行器。

使用 `python -m build packages/<name>` 独立构建每个发行包。发布门禁还必须在不使用
`--no-deps` 的情况下完成依赖解析，在干净环境安装 wheel，执行 `pip check`，校验
精确 entry point 和源码隔离，并验证异常清理。

添加官方插件时使用：

- [添加插件 — 简体中文](docs/adding-a-plugin.zh-CN.md)
- [Add a plugin — English](docs/adding-a-plugin.md)
- [最小控制源模板](templates/minimal-control-plugin)

当前提交的模板与已验证发布工作区保持一致，同时锁定 FastSim Core
`0.1.0a20` 与 Control Producer Kit `0.2.8`。

项目专用和社区插件可以使用独立仓库；它们与官方包使用相同的安装发现和运行时契约。

## 验证范围与限制

- 确定性参考 Model 作为独立 TCP 进程运行，用于验证 Model Host 契约；它不是学习模型；
- 虚拟 Teleop Driver/Mapping 用于验证输入、映射、安全门禁和标准控制链路；不宣称已
  验证物理遥操作硬件；
- Model 与 Teleop 的源码态 DROID 门禁使用标准 FastSim 控制链路。正式发布声明仍
  取决于发布流程记录的 resolver 安装 Wheel 和后端证据；
- Record `0.3.11`、Replay `0.2.17` 与 Recording Format `0.3.3` 已通过完整 CPU 套件；checkpoint 重试分支提取已使用 Core `0.1.0a34` 验证，可见 Isaac 液体回放仍属于独立验收门禁；
- Interactive Debug `0.1.3` 已通过 Core `0.1.0a20` 验证；真实可见 Isaac 验收使用
  已配置的 1280x720 场景相机，不是桌面截屏；
- Model/Teleop `0.2.8` 与 conformance `0.1.8` 已通过 Core `0.1.0a20` 验证；
- Mission `0.1.17` 要求 Core `>=0.1.0a27,<0.2` 与 Producer Kit `>=0.2.8,<0.3`；particle fill 引用 `scenario.scene.fluids` 下由 Core 持有的 emitter；
- Portable IK `0.1.0` 是无碰撞的局部 DLS，不是生产级全局或碰撞感知 Planner；
- 快速示例机器人是编译期元数据，不是物理资产；
- 仿真器、模型运行时、物理设备、Planner 或资产只有通过独立集成门禁后才声明支持。

## 许可证

仓库当前使用 `LicenseRef-Pending`。复制或再分发源码前请阅读 [LICENSE](LICENSE)。
