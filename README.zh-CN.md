# FastSim Plugins

[English](README.md) | [简体中文](README.zh-CN.md)

FastSim Plugins 是 FastSim 官方运行时插件及其版本化扩展接口的源码工作区。
`packages/` 下每个目录都是独立的 Python 发行包。仓库根目录用于开发和发布管理，
应用只需安装实际使用的发行包。

## 在上游任务 YAML 中启用 Mission 动作评测

这条分支以 PDF 指定的 FastSim-Plugins 提交 `049d0f711f4cec57808a4098039598cbb50b8cfa` 为父基线，评测实现在 `fastsim-plugin-mission` 包内。模型控制与评测是两个插件实例：模型继续使用 `plugins.model`，只读评测使用 `plugins.mission_evaluation`。**不要把 `action_evaluation` 放到控制型 `plugins.mission` 下**，否则会与模型争夺控制权。`mission_evaluation` 虽是独立实例名，代码仍属于 Mission 包。 分支中还保留了 PDF 本地 G2 模型链路所需的 Model Host 适配器；评分与状态判定不在 Model Host 中。

在上游已经生成的 `scenario.behavior.task`（`mission-blueprint/3` Action 图）和场景对象定义上，补充以下字段；其他场景、对象、动作和模型配置原样保留：

```yaml
scenario:
  evaluation:
    schema: mission-evaluation/2
    metrics: {}
  behavior:
    task:  # 保留上游生成的完整 mission-blueprint/3 图
      schema: mission-blueprint/3
      # ...原有 entry、Action、对象和目标字段...
plugins:
  model:  # 保留原有模型推理配置
    use: plugin://fastsim/model@0.2.10
    # ...原有配置...
  mission_evaluation:
    use: plugin://fastsim/mission-evaluation@0.1.24
    config:
      blueprint:
        control_enabled: false
        artifact_directory: /absolute/persistent/path/evaluation-runs
      action_evaluation:
        poll_s: 0.02
```

`scenario.evaluation` 是 PDF 版本的评测程序入口；若上游已有 `metrics`，保留原值，若没有额外手工指标可使用 `metrics: {}`（已通过 PDF Core 的离线配置校验）。每个任务 Action 的 `type`、机器人、操作对象、目标位姿/关节和依赖关系来自上游原有 YAML；评测器不按 `mug`、`apple` 等名字硬编码。上游若把 `objects.mug` 换成另一个对象，只需保持 Action 自己引用该对象，评测器会读取对应实体的实际状态。Mission 默认按场景别名绑定机器人，无需为每个新物体添加 `bindings`；如果上游显式设置机器人 `bindings`，其别名须与场景一致。

每轮结果写到 `<artifact_directory>/<run_id>/`，包括 `action-evaluation.json`、`action-evaluation-report.md` 和同轮状态快照。缺少可读证据时为 `UNKNOWN`，不把规划或控制器完成当作物理成功。正式模型评测不要启用本地参考策略验证用的 `physical_grasp_assist`。`action_evaluation` 与旧的 `stage_recognition` 不能在同一 Mission 评测实例中并用。完整动作边界、评分规则、配置选项和复算命令见 [Mission 动作评测说明](packages/fastsim-plugin-mission/docs/action-evaluation.zh-CN.md)，1e 已验证 YAML 见交付包 `run-model-action-evaluation-click.yaml`。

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
| `fastsim-plugin-model` | `0.2.10` | 支持串行与滚动时域调度的 Model Host |
| `fastsim-teleop-driver-spi` | `0.1.0` | 不可变设备帧和 Driver 契约 |
| `fastsim-teleop-mapping-spi` | `0.1.0` | 设备帧到控制 intent 的 Mapping 契约 |
| `fastsim-teleop-virtual-reference` | `0.1.8` | 可安装虚拟 Driver、Mapping 和确定性安全序列 preset |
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

本次验证工作区要求 `fastsim --version` 输出 `fastsim 0.1.0a20`。声明的兼容范围也接受具备所需公开契约的较早 alpha 版本。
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
